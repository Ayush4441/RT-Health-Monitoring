#!/usr/bin/env python3
"""
pi_receiver.py — Raspberry Pi · PicoHealth UDP Broadcast Receiver
==================================================================
• Listens on UDP port 4441 for broadcast packets from the Pico W
• No IP address configuration — just run it and it finds the Pico automatically
• Advanced HRV analysis (time-domain + Lomb-Scargle frequency-domain)
• Publishes metrics to Adafruit IO cloud
• Live rolling charts on the Pi's local display

Install once:
    pip3 install adafruit-io numpy scipy matplotlib

Run:
    python3 pi_receiver.py
"""

import socket
import threading
import time
import collections
import math

import numpy as np
from scipy.signal import lombscargle
import matplotlib
matplotlib.use("TkAgg")        # swap to "Agg" if running headless/SSH
import matplotlib.pyplot as plt
import matplotlib.animation as animation
import matplotlib.gridspec as gridspec
from Adafruit_IO import Client as AIOClient

import pi_config as cfg

# ══════════════════════════════════════════════════════════════════════════════
# UDP listener  — binds to 0.0.0.0 so it catches broadcast packets without
#                 knowing the Pico's IP.  Port must match config.udp_port.
# ══════════════════════════════════════════════════════════════════════════════
MAGIC   = "PICOHEALTH"    # packet prefix — filters out unrelated UDP traffic
UDP_PORT = cfg.UDP_PORT

def make_udp_socket() -> socket.socket:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.settimeout(2.0)            # non-blocking-ish; allows clean shutdown
    s.bind(("", UDP_PORT))       # "" = 0.0.0.0 — receive from anyone
    return s

# ══════════════════════════════════════════════════════════════════════════════
# Shared state  (listener thread writes; matplotlib main thread reads)
# ══════════════════════════════════════════════════════════════════════════════
W = cfg.PLOT_WINDOW
ts_q   = collections.deque(maxlen=W)
bpm_q  = collections.deque(maxlen=W)
spo2_q = collections.deque(maxlen=W)
pi_q   = collections.deque(maxlen=W)

rr_accum = collections.deque(maxlen=600)   # ~8 min at 70 BPM

hrv    = {}
status = {
    "pico_ip":   "Waiting…",
    "finger":    False,
    "last_rx":   0.0,
    "pkt_count": 0,
}

# ══════════════════════════════════════════════════════════════════════════════
# Advanced HRV analysis
# ══════════════════════════════════════════════════════════════════════════════
def run_hrv(rr_list: list) -> dict:
    """
    Time domain  (needs ≥ 10 beats):
        SDNN    overall autonomic variability
        RMSSD   parasympathetic (vagal) tone — best short-term HRV index
        pNN50   % of successive diffs > 50 ms — robust vagal marker

    Baevsky Stress Index (needs ≥ 10 beats):
        SI      histogram mode method; > 150 → sympathetic stress likely

    Frequency domain via Lomb-Scargle (needs ≥ 120 beats, ~2 minutes):
        LF/HF   autonomic balance; > 2.0 → sympathetic dominance
        LF nu   normalised LF power
        HF nu   normalised HF power (tracks parasympathetic)
    """
    if len(rr_list) < 10:
        return {}

    rr = np.array(rr_list, dtype=float)

    # Time domain
    sdnn  = float(np.std(rr, ddof=1))
    diffs = np.abs(np.diff(rr))
    rmssd = float(np.sqrt(np.mean(diffs ** 2)))
    pnn50 = float(np.sum(diffs > 50) / len(diffs) * 100)

    # Baevsky Stress Index
    bins = np.arange(rr.min(), rr.max() + 50, 50)
    si = None
    if len(bins) >= 2:
        hist, edges = np.histogram(rr, bins=bins)
        idx   = int(np.argmax(hist))
        mo    = float((edges[idx] + edges[idx + 1]) / 2)   # modal RR, ms
        amo   = float(hist[idx] / len(rr) * 100)            # modal amplitude, %
        mxdmn = float(rr.max() - rr.min())                  # variation range, ms
        if mxdmn > 0 and mo > 0:
            si = amo / (2 * (mxdmn / 1000) * (mo / 1000))

    result = {"sdnn": sdnn, "rmssd": rmssd, "pnn50": pnn50,
              "stress_index": si, "n_beats": len(rr)}

    # Frequency domain — Lomb-Scargle handles uneven spacing natively
    if len(rr) >= 120:
        rr_s    = rr / 1000.0                                  # ms → s
        t_peaks = np.cumsum(np.concatenate([[0], rr_s[:-1]]))  # peak times
        rr_norm = rr_s - rr_s.mean()                           # zero-mean

        freqs  = np.linspace(0.01, 0.5, 2048)
        pgram  = lombscargle(t_peaks, rr_norm, 2 * np.pi * freqs, normalize=True)

        lf_mask = (freqs >= 0.04) & (freqs < 0.15)
        hf_mask = (freqs >= 0.15) & (freqs <= 0.40)
        lf = float(np.trapz(pgram[lf_mask], freqs[lf_mask]))
        hf = float(np.trapz(pgram[hf_mask], freqs[hf_mask]))
        tot = lf + hf

        result["lf_power"] = lf
        result["hf_power"] = hf
        result["lf_hf"]    = lf / hf    if hf  > 0 else None
        result["lf_nu"]    = lf / tot * 100 if tot > 0 else None
        result["hf_nu"]    = hf / tot * 100 if tot > 0 else None

    return result

# ══════════════════════════════════════════════════════════════════════════════
# Adafruit IO
# ══════════════════════════════════════════════════════════════════════════════
try:
    _aio    = AIOClient(cfg.AIO_USERNAME, cfg.AIO_KEY)
    _aio_ok = True
    print("[AIO] Connected to Adafruit IO ✓")
except Exception as e:
    print(f"[AIO] Init failed ({e}) — cloud publishing disabled")
    _aio_ok = False

_last_aio_t = 0.0

def publish_aio(bpm, spo2, pi_val):
    global _last_aio_t
    if not _aio_ok:
        return
    if time.time() - _last_aio_t < cfg.AIO_INTERVAL:
        return
    _last_aio_t = time.time()

    feeds = {
        cfg.FEED_BPM:    bpm,
        cfg.FEED_SPO2:   spo2,
        cfg.FEED_PI:     pi_val,
        cfg.FEED_RMSSD:  hrv.get("rmssd"),
        cfg.FEED_SDNN:   hrv.get("sdnn"),
        cfg.FEED_PNN50:  hrv.get("pnn50"),
        cfg.FEED_STRESS: hrv.get("stress_index"),
        cfg.FEED_LFHF:   hrv.get("lf_hf"),
    }
    for feed, val in feeds.items():
        if val is not None:
            try:
                _aio.send_data(feed, round(float(val), 2))
                print(f"[AIO] {feed} ← {val:.2f}")
            except Exception as e:
                print(f"[AIO] {feed}: {e}")

# ══════════════════════════════════════════════════════════════════════════════
# Packet parsing
# ══════════════════════════════════════════════════════════════════════════════
def parse_packet(raw: str):
    """
    Expects: "PICOHEALTH,{spo2},{bpm},{pi},{rr_ms},{finger}"
    Returns (spo2, bpm, pi, rr_ms, finger) or None on bad data.
    """
    try:
        parts = raw.strip().split(",")
        if len(parts) != 6 or parts[0] != MAGIC:
            return None
        return (float(parts[1]), float(parts[2]),
                float(parts[3]), float(parts[4]), int(parts[5]))
    except Exception:
        return None

# ══════════════════════════════════════════════════════════════════════════════
# UDP listener thread
# ══════════════════════════════════════════════════════════════════════════════
_hrv_timer = 0.0
HRV_INTERVAL = 30.0

def udp_listener():
    global _hrv_timer

    sock = make_udp_socket()
    print(f"[UDP] Listening on port {UDP_PORT} — waiting for Pico broadcast…")

    while True:
        try:
            data, addr = sock.recvfrom(256)
        except socket.timeout:
            continue
        except Exception as e:
            print(f"[UDP] Socket error: {e} — restarting")
            time.sleep(2)
            try:
                sock.close()
            except Exception:
                pass
            sock = make_udp_socket()
            continue

        parsed = parse_packet(data.decode("utf-8", errors="ignore"))
        if parsed is None:
            continue

        spo2, bpm, pi_val, rr_ms, finger = parsed
        pico_ip = addr[0]

        status["pico_ip"]   = pico_ip
        status["finger"]    = bool(finger)
        status["last_rx"]   = time.time()
        status["pkt_count"] += 1

        if status["pkt_count"] % 10 == 1:
            print(f"[UDP] Pico @ {pico_ip} — "
                  f"BPM={bpm:.1f}  SpO2={spo2:.1f}%  "
                  f"PI={pi_val:.2f}%  RR={rr_ms:.0f}ms  finger={finger}")

        if not finger or bpm < 20 or spo2 < 70:
            continue

        now = time.time()
        ts_q.append(now); bpm_q.append(bpm)
        spo2_q.append(spo2); pi_q.append(pi_val)

        if 300 < rr_ms < 2000:
            rr_accum.append(rr_ms)

        # Recompute HRV every HRV_INTERVAL seconds
        if now - _hrv_timer > HRV_INTERVAL and len(rr_accum) >= 10:
            hrv.clear()
            hrv.update(run_hrv(list(rr_accum)))
            _hrv_timer = now
            si  = hrv.get("stress_index")
            lhf = hrv.get("lf_hf")
            print(f"[HRV] SDNN={hrv.get('sdnn',0):.1f}ms  "
                  f"RMSSD={hrv.get('rmssd',0):.1f}ms  "
                  f"pNN50={hrv.get('pnn50',0):.1f}%  "
                  f"SI={si:.1f if si else '---'}  "
                  f"LF/HF={lhf:.2f if lhf else '---'}")

        publish_aio(bpm, spo2, pi_val)

# ══════════════════════════════════════════════════════════════════════════════
# Matplotlib live chart
# ══════════════════════════════════════════════════════════════════════════════
def build_figure():
    fig = plt.figure(figsize=(12, 6), facecolor="#0d1117")
    fig.canvas.manager.set_window_title("PicoHealth · Live Monitor")

    gs = gridspec.GridSpec(2, 3, figure=fig,
                           left=0.07, right=0.97,
                           top=0.93, bottom=0.08,
                           hspace=0.45, wspace=0.35)

    ax_bpm  = fig.add_subplot(gs[0, :2], facecolor="#161b22")
    ax_spo2 = fig.add_subplot(gs[1, :2], facecolor="#161b22")
    ax_now  = fig.add_subplot(gs[0, 2],  facecolor="#161b22")
    ax_hrv  = fig.add_subplot(gs[1, 2],  facecolor="#161b22")

    for ax in (ax_bpm, ax_spo2, ax_now, ax_hrv):
        for sp in ax.spines.values(): sp.set_edgecolor("#30363d")
        ax.tick_params(colors="#8b949e", labelsize=8)

    ax_bpm.set_title("Heart Rate (BPM)", color="#ff7b72", fontsize=9, pad=4)
    ax_bpm.set_ylabel("BPM", color="#8b949e", fontsize=8)
    ax_bpm.set_ylim(40, 160)
    ax_bpm.axhline(100, color="#ff7b72", lw=0.5, ls="--", alpha=0.4)
    ax_bpm.axhline(60,  color="#ff7b72", lw=0.5, ls="--", alpha=0.4)
    l_bpm, = ax_bpm.plot([], [], color="#ff7b72", lw=1.5)

    ax_spo2.set_title("Blood Oxygen (SpO₂ %)", color="#7ee787", fontsize=9, pad=4)
    ax_spo2.set_ylabel("SpO₂ %", color="#8b949e", fontsize=8)
    ax_spo2.set_ylim(88, 100)
    ax_spo2.axhline(95, color="#f0883e", lw=0.5, ls="--", alpha=0.5)
    l_spo2, = ax_spo2.plot([], [], color="#7ee787", lw=1.5)

    ax_now.set_title("Now", color="#e3b341", fontsize=9, pad=4)
    ax_now.axis("off")
    t_now = ax_now.text(0.05, 0.97, "", transform=ax_now.transAxes,
                        color="#e3b341", fontsize=11, va="top",
                        fontfamily="monospace", linespacing=1.7)

    ax_hrv.set_title("HRV & Autonomic", color="#79c0ff", fontsize=9, pad=4)
    ax_hrv.axis("off")
    t_hrv = ax_hrv.text(0.05, 0.97, "", transform=ax_hrv.transAxes,
                        color="#79c0ff", fontsize=9, va="top",
                        fontfamily="monospace", linespacing=1.7)

    return fig, l_bpm, l_spo2, t_now, t_hrv, ax_bpm, ax_spo2

def _update(frame, l_bpm, l_spo2, t_now, t_hrv, ax_bpm, ax_spo2):
    # ── Lines ──────────────────────────────────────────────────────────────
    if len(ts_q) >= 2:
        ts    = list(ts_q)
        xdata = [t - ts[0] for t in ts]

        l_bpm.set_data(xdata, list(bpm_q))
        ax_bpm.set_xlim(xdata[0], max(xdata[-1], xdata[0] + 10))

        l_spo2.set_data(xdata, list(spo2_q))
        ax_spo2.set_xlim(xdata[0], max(xdata[-1], xdata[0] + 10))

    # ── Current values panel ───────────────────────────────────────────────
    age   = time.time() - status["last_rx"] if status["last_rx"] else None
    age_s = f"{age:.0f}s ago" if age is not None else "—"
    fng_s = "● Finger ON" if status["finger"] else "○ No finger"
    src_s = status["pico_ip"]

    bpm_s  = f"{list(bpm_q)[-1]:.0f}"   if bpm_q  else "---"
    spo2_s = f"{list(spo2_q)[-1]:.1f}%" if spo2_q else "---%"
    pi_s   = f"{list(pi_q)[-1]:.2f}%"   if pi_q   else "---%"

    t_now.set_text(
        f"Pico: {src_s}\n"
        f"RX:   {age_s}\n"
        f"{fng_s}\n\n"
        f"BPM   {bpm_s}\n"
        f"SpO₂  {spo2_s}\n"
        f"PI    {pi_s}"
    )

    # ── HRV panel ─────────────────────────────────────────────────────────
    if hrv:
        si_s  = f"{hrv['stress_index']:.1f}" if hrv.get("stress_index") else "< 2 min"
        lhf_s = f"{hrv['lf_hf']:.2f}"        if hrv.get("lf_hf")       else "< 2 min"
        t_hrv.set_text(
            f"n = {hrv.get('n_beats', 0)} beats\n\n"
            f"SDNN    {hrv.get('sdnn', 0):.1f} ms\n"
            f"RMSSD   {hrv.get('rmssd', 0):.1f} ms\n"
            f"pNN50   {hrv.get('pnn50', 0):.1f} %\n\n"
            f"Stress  {si_s}\n"
            f"LF/HF   {lhf_s}"
        )
    else:
        t_hrv.set_text(
            f"Collecting…\n"
            f"{len(rr_accum)}/10 beats\n"
            f"for HRV\n\n"
            f"(2 min needed\nfor LF/HF)"
        )

    return l_bpm, l_spo2, t_now, t_hrv

# ══════════════════════════════════════════════════════════════════════════════
# Entry point
# ══════════════════════════════════════════════════════════════════════════════
def main():
    # Start UDP listener in background
    t = threading.Thread(target=udp_listener, daemon=True, name="UDP")
    t.start()

    if cfg.HEADLESS:
        print("[Display] Headless — printing to console only")
        try:
            while True:
                time.sleep(10)
                if bpm_q:
                    print(f"BPM={list(bpm_q)[-1]:.1f}  "
                          f"SpO2={list(spo2_q)[-1]:.1f}%  "
                          f"beats={len(rr_accum)}  "
                          f"HRV={hrv}")
        except KeyboardInterrupt:
            pass
    else:
        fig, l_bpm, l_spo2, t_now, t_hrv, ax_bpm, ax_spo2 = build_figure()
        ani = animation.FuncAnimation(
            fig, _update,
            fargs=(l_bpm, l_spo2, t_now, t_hrv, ax_bpm, ax_spo2),
            interval=2000,
            blit=False,
            cache_frame_data=False,
        )
        plt.show()

if __name__ == "__main__":
    main()
