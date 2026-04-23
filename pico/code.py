# code.py — Raspberry Pi Pico W · MAX30102 Health Monitor
# Broadcasts compact CSV packets over UDP to the entire LAN subnet.
#
# Packet format (once per second, when finger is detected):
#   "PICOHEALTH,{spo2:.1f},{bpm:.1f},{pi:.2f},{rr_ms:.0f},{finger}\n"
#   e.g. "PICOHEALTH,97.8,72.3,3.41,823,1\n"
#
# The "PICOHEALTH" prefix lets the Pi ignore unrelated UDP traffic on port 4441.
# No IP address configuration needed on either side — Pico broadcasts to
# 255.255.255.255 and any Pi listening on port 4441 receives it automatically.

import busio, displayio, terminalio, digitalio, time, math
from adafruit_display_text import label
from fourwire import FourWire
from adafruit_st7789 import ST7789
from max30102 import MAX30102
import wifi
import socketpool
import config

# ══════════════════════════════════════════════════════════════════════════════
# WiFi + UDP broadcast socket
# ══════════════════════════════════════════════════════════════════════════════
def connect_wifi():
    """Connect to WiFi, retrying forever until successful."""
    print(f"Connecting to '{config.wifi_ssid}'…")
    while True:
        try:
            wifi.radio.connect(config.wifi_ssid, config.wifi_password)
            print(f"Connected — IP: {wifi.radio.ipv4_address}")
            return
        except Exception as e:
            print(f"WiFi error: {e} — retrying in 5 s")
            time.sleep(5)

connect_wifi()

_pool = socketpool.SocketPool(wifi.radio)
# SO_BROADCAST is enabled by default in CircuitPython's UDP implementation
_sock = _pool.socket(_pool.AF_INET, _pool.SOCK_DGRAM)

def udp_broadcast(packet: str):
    """Shout a packet to everyone on the LAN. Fire and forget."""
    if not wifi.radio.connected:
        connect_wifi()
    try:
        _sock.sendto(
            packet.encode("utf-8"),
            (config.udp_broadcast, config.udp_port)
        )
    except Exception as e:
        print("UDP broadcast error:", e)

# ══════════════════════════════════════════════════════════════════════════════
# Display
# ══════════════════════════════════════════════════════════════════════════════
displayio.release_displays()
spi = busio.SPI(clock=config.dis_scl, MOSI=config.dis_sda)
display_bus = FourWire(spi, command=config.dis_dc,
                       chip_select=config.dis_cs, reset=config.dis_rst)
display = ST7789(display_bus, rotation=270, width=240, height=135,
                 rowstart=40, colstart=53)

splash = displayio.Group()
_bmp = displayio.Bitmap(display.width, display.height, 1)
_pal = displayio.Palette(1); _pal[0] = 0x001122
splash.append(displayio.TileGrid(_bmp, pixel_shader=_pal))

def _lbl(text, x, y, color=0xFFFF00):
    l = label.Label(terminalio.FONT, text=text, color=color)
    l.x, l.y = x, y
    splash.append(l)
    return l

lbl_title  = _lbl("PicoHealth Monitor", 0,   8, 0x00CCFF)
lbl_wifi   = _lbl("",                   0,  22, 0x888888)  # shows IP once connected
lbl_status = _lbl("Press A to Start",   8,  38, 0xFFFF00)
lbl_bpm    = _lbl("BPM:  ---",          0,  56, 0xFF6060)
lbl_spo2   = _lbl("SpO2: ---%",         0,  72, 0x60FF60)
lbl_extra  = _lbl("PI:--- RR:---ms",    0,  88, 0xFFAA00)
lbl_raw    = _lbl("",                   0, 112, 0x444444)
display.root_group = splash

# Show the Pico's IP — this is the only "address" the user ever needs to see,
# and even that is just for info; the Pi doesn't need it.
lbl_wifi.text = f"IP:{wifi.radio.ipv4_address}"

# ══════════════════════════════════════════════════════════════════════════════
# I2C + MAX30102
# ══════════════════════════════════════════════════════════════════════════════
i2c = busio.I2C(scl=config.max_scl, sda=config.max_sda, frequency=config.max_frq)
while not i2c.try_lock():
    pass
print("I2C:", [hex(x) for x in i2c.scan()])
i2c.unlock()
sensor = MAX30102(i2c=i2c)

# ══════════════════════════════════════════════════════════════════════════════
# Buttons
# ══════════════════════════════════════════════════════════════════════════════
btn_objects = {}
for name, pin in [("A", config.btn_a), ("B", config.btn_b),
                  ("UP", config.btn_up), ("DOWN", config.btn_down),
                  ("LEFT", config.btn_left), ("RIGHT", config.btn_right)]:
    b = digitalio.DigitalInOut(pin)
    b.direction = digitalio.Direction.INPUT
    b.pull = digitalio.Pull.UP
    btn_objects[name] = b

# ══════════════════════════════════════════════════════════════════════════════
# Buffers + state
# ══════════════════════════════════════════════════════════════════════════════
# Effective sensor output: 100 Hz / 4 (FIFO avg) = 25 Hz
# 200 samples ≈ 8 seconds — enough for 6–12 beats at rest
BUFFER_SIZE = 200
red_buf = []; ir_buf = []; ts_buf = []
MAX_RR = 40
rr_intervals = []; peak_ts_list = []

filtered_ir = filtered_red = 0.0
sensor_active = False

# ══════════════════════════════════════════════════════════════════════════════
# Math helpers
# ══════════════════════════════════════════════════════════════════════════════
def _mean(v): return sum(v) / len(v) if v else 0.0
def _rms(v):  return math.sqrt(_mean([x*x for x in v])) if v else 0.0
def _lpf(p, n, a): return p + a * (n - p)
def finger_on(ir): return ir > (config.pulse_baseline + config.pulse_margin)

# ══════════════════════════════════════════════════════════════════════════════
# Peak detection — real timestamps + refractory period
# ══════════════════════════════════════════════════════════════════════════════
REFRACT_S = 0.33    # enforces 180 BPM maximum
RR_MAX_S  = 2.0     # enforces  30 BPM minimum
_last_pk  = 0.0

def _try_peak(ir_b, ts_b, ir_dc, ir_ac):
    global _last_pk
    if len(ir_b) < 3: return None
    i = len(ir_b) - 2
    if (ir_b[i] > ir_dc + 0.40 * ir_ac
            and ir_b[i] > ir_b[i-1]
            and ir_b[i] > ir_b[i+1]):
        t = ts_b[i]
        if t - _last_pk >= REFRACT_S:
            _last_pk = t; return t
    return None

# ══════════════════════════════════════════════════════════════════════════════
# Metrics
# ══════════════════════════════════════════════════════════════════════════════
def calc_metrics(red_b, ir_b, rr_ivs):
    out = dict(spo2=None, bpm=None, pi=None)
    if len(red_b) < 50: return out
    red_dc = _mean(red_b); ir_dc = _mean(ir_b)
    red_ac = _rms([x - red_dc for x in red_b])
    ir_ac  = _rms([x - ir_dc  for x in ir_b])
    if ir_ac < 1 or ir_dc < 1 or red_dc < 1: return out
    R = (red_ac / red_dc) / (ir_ac / ir_dc)
    s = config.spo2_a*R*R + config.spo2_b*R + config.spo2_c + config.spo2_offset
    out["spo2"] = max(70.0, min(100.0, s))
    out["pi"]   = (ir_ac / ir_dc) * 100.0
    if len(rr_ivs) >= 2:
        avg = _mean(rr_ivs[-8:])
        if avg > 0: out["bpm"] = 60.0 / avg
    return out

# ══════════════════════════════════════════════════════════════════════════════
# Sensor init / reset
# ══════════════════════════════════════════════════════════════════════════════
def init_sensor():
    sensor.setup_sensor()
    sensor.set_fifo_average(4)        # 25 Hz effective output
    sensor.set_adc_range(16384)
    sensor.set_sample_rate(100)
    sensor.set_pulse_width(411)       # longest pulse → best SNR
    sensor.set_led_mode(2)            # Red + IR
    p = config.max_pow
    sensor.set_pulse_amplitude_red(p)
    sensor.set_pulse_amplitude_it(p)
    sensor.set_active_leds_amplitude(p)

def reset_all():
    global filtered_ir, filtered_red, _last_pk
    red_buf.clear(); ir_buf.clear(); ts_buf.clear()
    peak_ts_list.clear(); rr_intervals.clear()
    filtered_ir = filtered_red = _last_pk = 0.0

# ══════════════════════════════════════════════════════════════════════════════
# Main loop
# ══════════════════════════════════════════════════════════════════════════════
_sample_ivl = 0.04
_last_smp_t = time.monotonic()
_last_tx_t  = 0.0
TX_INTERVAL = config.udp_interval

lbl_status.text = "Press A to Start"

while True:

    # ── Button scan ────────────────────────────────────────────────────────
    for name, btn in btn_objects.items():
        if not btn.value:                                  # active-low
            if name == "A" and not sensor_active:
                lbl_status.text = "Initialising…"
                if i2c.try_lock():
                    try:
                        init_sensor()
                        sensor_active = True
                        lbl_status.text = "Place Finger…"
                    except Exception as e:
                        lbl_status.text = f"ERR:{e}"
                    finally:
                        i2c.unlock()
            elif name == "B" and sensor_active:
                sensor_active = False
                reset_all()
                lbl_bpm.text    = "BPM:  ---"
                lbl_spo2.text   = "SpO2: ---%"
                lbl_extra.text  = "PI:--- RR:---ms"
                lbl_raw.text    = ""
                lbl_status.text = "Press A to Start"

    if not sensor_active:
        time.sleep(0.05)
        continue

    # ── Sample acquisition ─────────────────────────────────────────────────
    if i2c.try_lock():
        try:
            sensor.check()
            if sensor.available():
                now = time.monotonic()
                _sample_ivl = _lpf(_sample_ivl, now - _last_smp_t, 0.03)
                _last_smp_t = now

                red = sensor.pop_red_from_storage()
                ir  = sensor.pop_ir_from_storage()
                lbl_raw.text = f"R:{red} IR:{ir}"

                if not finger_on(ir):
                    lbl_status.text = "Place Finger…"
                else:
                    lbl_status.text = "Broadcasting…"

                    filtered_ir  = _lpf(filtered_ir,  ir,  0.25)
                    filtered_red = _lpf(filtered_red, red, 0.25)

                    red_buf.append(filtered_red)
                    ir_buf.append(filtered_ir)
                    ts_buf.append(now)
                    if len(ir_buf) > BUFFER_SIZE:
                        red_buf.pop(0); ir_buf.pop(0); ts_buf.pop(0)

                    # Peak detection → RR intervals
                    if len(ir_buf) >= 3:
                        ir_dc = _mean(ir_buf)
                        ir_ac = _rms([x - ir_dc for x in ir_buf])
                        pt = _try_peak(ir_buf, ts_buf, ir_dc, ir_ac)
                        if pt is not None:
                            if peak_ts_list:
                                rri = pt - peak_ts_list[-1]
                                if REFRACT_S < rri < RR_MAX_S:
                                    rr_intervals.append(rri)
                                    if len(rr_intervals) > MAX_RR:
                                        rr_intervals.pop(0)
                            peak_ts_list.append(pt)
                            if len(peak_ts_list) > MAX_RR + 1:
                                peak_ts_list.pop(0)

                    # ── Broadcast once per TX_INTERVAL ────────────────────
                    if (now - _last_tx_t) >= TX_INTERVAL:
                        m = calc_metrics(red_buf, ir_buf, rr_intervals)

                        # Update display
                        if m["bpm"]:  lbl_bpm.text  = f"BPM:  {m['bpm']:.0f}"
                        if m["spo2"]: lbl_spo2.text = f"SpO2: {m['spo2']:.1f}%"
                        rr_ms  = rr_intervals[-1] * 1000.0 if rr_intervals else 0.0
                        pi_str = f"{m['pi']:.1f}" if m["pi"] else "---"
                        lbl_extra.text = f"PI:{pi_str}% RR:{rr_ms:.0f}ms"

                        # Broadcast packet — prefix "PICOHEALTH" tags it as ours
                        # so the Pi ignores any other UDP traffic on port 4441.
                        pkt = (
                            f"PICOHEALTH,"
                            f"{m['spo2'] or 0:.1f},"
                            f"{m['bpm']  or 0:.1f},"
                            f"{m['pi']   or 0:.2f},"
                            f"{rr_ms:.0f},"
                            f"{'1' if finger_on(ir) else '0'}\n"
                        )
                        udp_broadcast(pkt)
                        _last_tx_t = now

        finally:
            i2c.unlock()

    time.sleep(0.02)
