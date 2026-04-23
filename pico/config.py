import board

# ── Display (SPI) ──────────────────────────────────────────────────────────────
dis_scl = board.GP10
dis_sda = board.GP11
dis_cs  = board.GP13
dis_dc  = board.GP9
dis_rst = board.GP8

# ── Buttons ────────────────────────────────────────────────────────────────────
btn_a     = board.GP14
btn_b     = board.GP15
btn_up    = board.GP1
btn_down  = board.GP2
btn_left  = board.GP0
btn_right = board.GP3

# ── MAX30102 (I2C) ─────────────────────────────────────────────────────────────
max_scl = board.GP17
max_sda = board.GP16
max_frq = 400000
max_pow = 0x32       # LED amplitude — raise toward 0xFF if IR signal is weak

# ── Finger detection ───────────────────────────────────────────────────────────
pulse_baseline = 50000
pulse_margin   = 10000

# ── SpO2 calibration (Maxim AN6142 empirical quadratic) ───────────────────────
spo2_a      = -45.060
spo2_b      =  30.354
spo2_c      =  94.845
spo2_offset =   0.0   # ± tweak to match a reference oximeter

# ── WiFi ───────────────────────────────────────────────────────────────────────
wifi_ssid     = "YOUR_SSID"
wifi_password = "YOUR_PASSWORD"

# ── UDP broadcast — no IP needed, shouts to everyone on the LAN ───────────────
# 255.255.255.255 is the global broadcast address.
# Every device on the same subnet receives the packet automatically.
udp_broadcast = "255.255.255.255"
udp_port      = 4441
udp_interval  = 1.0   # seconds between packets
