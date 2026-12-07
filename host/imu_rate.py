"""Measure the IMU rate per controller from the dongle's uplink stream.

Every decrypted uplink is forwarded to the host as EV_LINK_DATA (0xA1); each carries the
controller's notification chunks, and a connected controller sends an IMU sample (id 1) in almost
every one. This counts id-1 chunks per slot to show how the link holds up with several controllers
streaming at once (e.g. three ~500 Hz IMU streams). It also reports link-level throughput from the
firmware's own counters (mic_ok = decrypted uplinks, frames = beacons), which are not subject to
USB/host drops, so comparing them to the host-side count shows whether the host keeps up.

The main link runs one 2000 us frame, so each controller transmits at most ~500 Hz.

Usage: python3 imu_rate.py [seconds]   (default 5)
"""
import sys
import time
from collections import defaultdict

from bridge import Bridge

SIDE = {}  # slot -> "left"/"right"/"stylus"


def count_imu(payload):
    """Number of id-1 IMU chunks in the uplink payload (from f[4:]); chunks start at byte 3. A
    controller samples the IMU faster than the 500 Hz frame and can batch several samples per uplink,
    so count every chunk, not just whether one is present."""
    buf = payload[3:]
    n = 0
    while len(buf) >= 2:
        cid = buf[0] & 0x1F
        ln = (buf[0] >> 5) | ((buf[1] & 0x0F) << 3)
        if cid == 0 and ln == 0:
            break
        if len(buf) < 2 + ln:
            break
        if cid == 1:
            n += 1
        buf = buf[2 + ln:]
    return n


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    b = Bridge()
    st = b.status()
    stylus = st.get("stylus", {})
    for slot, side, _ in st["controllers"]:
        SIDE[slot] = "stylus" if stylus.get(slot) else side
    n = len(st["controllers"])
    print(f"dongle: {b.ping()[1]}")
    print(f"connected: {n} device(s): " +
          ", ".join(f"slot {s} {SIDE[s]}" for s, _, _ in st["controllers"]) + "\n")
    if n == 0:
        print("no controllers connected."); return

    counts = defaultdict(int)
    # Uplinks are forwarded to the host only on request, and then only every 4th frame, so the
    # firmware's own counters (link_stats) are the authoritative rate; the host count is a 1/4 sample.
    b.raw_notify(True)
    THROTTLE = 4
    s0 = b.link_stats()
    t0 = time.time()
    try:
        while time.time() - t0 < secs:
            for f in b.frames(timeout=0.2):
                if f[0] == 0xA1 and len(f) >= 8 and f[3]:  # mic ok
                    counts[f[1]] += count_imu(bytes(f[4:]))
    finally:
        b.raw_notify(False)
    dt = time.time() - t0
    s1 = b.link_stats()
    d = {k: s1[k] - s0[k] for k in s1}

    print(f"--- link-level (firmware counters) over {dt:.1f}s ---")
    print(f"  beacons:          {d['frames'] / dt:7.1f} Hz")
    print(f"  late (skipped):   {d['late'] / dt:7.1f} Hz   <- beacon deadlines missed (desyncs/drops)")
    print(f"  IMU/uplinks:      {d['mic_ok'] / dt:7.1f} Hz total   (~{d['mic_ok'] / dt / n:.0f} Hz per device)")
    print(f"  CRC bad:          {d['rx_crc_bad'] / dt:7.1f} Hz")
    print(f"  MIC bad:          {d['mic_bad'] / dt:7.1f} Hz")
    print(f"  max CCM time:     {s1['ccm_max_us']} us  (of the 2000 us frame)\n")

    print(f"--- host-side per-device IMU (1/{THROTTLE} sample x{THROTTLE}) ---")
    for slot in sorted(SIDE):
        hz = counts.get(slot, 0) * THROTTLE / dt
        print(f"  slot {slot} {SIDE[slot]:>6}: ~{hz:6.1f} Hz")


if __name__ == "__main__":
    main()
