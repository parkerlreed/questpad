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
    frames = 0
    s0 = b.link_stats()
    t0 = time.time()
    while time.time() - t0 < secs:
        for f in b.frames(timeout=0.2):
            if f[0] == 0xA1 and len(f) >= 8 and f[3]:  # mic ok
                frames += 1
                counts[f[1]] += count_imu(bytes(f[4:]))
    dt = time.time() - t0
    s1 = b.link_stats()
    d = {k: s1[k] - s0[k] for k in s1}

    print(f"--- host-side IMU rate over {dt:.1f}s ---")
    total = 0
    for slot in sorted(SIDE):
        hz = counts.get(slot, 0) / dt
        total += counts.get(slot, 0)
        print(f"  slot {slot} {SIDE[slot]:>6}: {hz:6.1f} Hz  ({counts.get(slot, 0)} samples)")
    print(f"  {'TOTAL':>13}: {total / dt:6.1f} Hz  ({frames} uplink frames to host)\n")

    print(f"--- link-level (firmware counters) over {dt:.1f}s ---")
    print(f"  beacons:          {d['frames'] / dt:7.1f} Hz")
    print(f"  decrypted uplinks:{d['mic_ok'] / dt:7.1f} Hz   (all slots; ~{d['mic_ok'] / dt / n:.0f} Hz each)")
    print(f"  CRC bad:          {d['rx_crc_bad'] / dt:7.1f} Hz")
    print(f"  MIC bad:          {d['mic_bad'] / dt:7.1f} Hz")
    print(f"  max CCM time:     {s1['ccm_max_us']} us")
    drop = d['mic_ok'] - frames
    if d['mic_ok']:
        print(f"\n  host received {frames}/{d['mic_ok']} decrypted uplinks "
              f"({100 * frames / d['mic_ok']:.0f}%); {drop} dropped on the USB/host path")


if __name__ == "__main__":
    main()
