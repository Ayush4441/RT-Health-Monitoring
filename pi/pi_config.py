# pi_config.py — Raspberry Pi receiver configuration

# ── UDP ────────────────────────────────────────────────────────────────────────
# Must match config.udp_port on the Pico. No IP to configure — just the port.
UDP_PORT = 4441

# ── Adafruit IO ────────────────────────────────────────────────────────────────
AIO_USERNAME = "your_aio_username"
AIO_KEY      = "your_aio_key"

# Feed names — create these under a "health" group in your Adafruit IO dashboard.
FEED_BPM    = "health.bpm"
FEED_SPO2   = "health.spo2"
FEED_PI     = "health.pi"
FEED_RMSSD  = "health.hrv-rmssd"
FEED_SDNN   = "health.hrv-sdnn"
FEED_PNN50  = "health.pnn50"
FEED_STRESS = "health.stress"
FEED_LFHF   = "health.lf-hf"

# Adafruit IO free tier: 30 data points/min.
# 30 s interval = 8 feeds × 2/min = 16 points/min — safely under the limit.
AIO_INTERVAL = 30    # seconds between cloud publishes

# ── Local display ──────────────────────────────────────────────────────────────
PLOT_WINDOW = 120    # seconds of rolling history shown on the charts
HEADLESS    = False  # set True when running over SSH without a screen
