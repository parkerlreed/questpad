"""Live IMU readout for every connected controller / stylus at once.

Shows each device's gyro (deg/s) and accelerometer (g) updating in place, plus live link health
(beacon rate, total decrypted-uplink rate = the real per-device IMU rate, and late frames). Unlike
imu_rate.py this does not stop -- it refreshes until Ctrl-C.

Usage: python3 imu_live.py
"""
import struct
import sys
import time
from collections import defaultdict

from bridge import Bridge

GYRO_LSB_STYLUS = 12.288   # MX Ink reads 1.5x fast
GYRO_LSB_CTRL = 8.192      # LSB per deg/s
ACCEL_LSB_PER_G = 1000.0   # id-1 accel is in milli-g
THROTTLE = 4               # firmware forwards every 4th uplink, so x4 recovers the true rate


def walk(buf):
    """Yield (id, data) notification chunks (6-bit id, 6-bit length header)."""
    out = []
    while len(buf) >= 2:
        b0, b1 = buf[0], buf[1]
        cid = (b0 & 0x1F) | (((b1 >> 3) & 1) << 5)
        ln = (b0 >> 5) | ((b1 & 0x07) << 3)
        if cid == 0 and ln == 0:
            break
        if len(buf) < 2 + ln:
            break
        out.append((cid, buf[2:2 + ln]))
        buf = buf[2 + ln:]
    return out


def device_table(b):
    """{slot: dict(label, off, lsb, battery)} for the connected devices."""
    st = b.status()
    sty, leg = st.get("stylus", {}), st.get("legacy", {})
    devs = {}
    for slot, side, battery in st["controllers"]:
        if sty.get(slot):
            label, off, lsb = "Stylus", 3, GYRO_LSB_STYLUS
        else:
            kind = "Quest 1/2" if leg.get(slot) else "Quest 3"
            label, off, lsb = f"{kind} {side[0].upper()}", (7 if leg.get(slot) else 3), GYRO_LSB_CTRL
        devs[slot] = dict(label=label, off=off, lsb=lsb, battery=battery,
                          accel=(0, 0, 0), gyro=(0, 0, 0))
    return devs


def main():
    b = Bridge()
    print("dongle:", b.ping()[1])
    b.raw_notify(True)
    devs = device_table(b)
    count = defaultdict(int)  # id-1 samples per slot since the last draw
    rate = {}                 # smoothed per-device IMU rate (Hz)
    s_prev, t_prev = b.link_stats(), time.time()
    last_status = last_draw = time.time()
    sys.stdout.write("\033[2J\033[?25l")  # clear, hide cursor
    try:
        while True:
            for f in b.frames(timeout=0.05):
                if f[0] != 0xA1 or len(f) < 8 or not f[3]:
                    continue
                d = devs.get(f[1])
                if not d:
                    continue
                for cid, data in walk(bytes(f[4:])[d["off"]:]):
                    if cid == 1 and len(data) >= 18:
                        ax, ay, az, gx, gy, gz = struct.unpack_from("<6h", data, 6)
                        d["accel"], d["gyro"] = (ax, ay, az), (gx, gy, gz)
                        count[f[1]] += 1
            now = time.time()
            if now - last_status > 1.5:
                last_status = now
                devs = device_table(b)
            if now - last_draw > 0.12:
                last_draw = now
                s_now = b.link_stats()
                dt = now - t_prev
                dd = {k: (s_now[k] - s_prev[k]) / dt for k in s_now} if dt > 0 else {}
                s_prev, t_prev = s_now, now
                out = ["\033[H"]
                out.append(f"QuestPad IMU live  --  {len(devs)} device(s)   (Ctrl-C to quit)\033[K")
                out.append(f"{'device':<12}{'batt':>5}{'IMU':>7}   {'gyro deg/s  x':>8}{'y':>8}{'z':>8}   "
                           f"{'accel g  x':>9}{'y':>7}{'z':>7}\033[K")
                dt = max(dt, 1e-3)
                for slot in sorted(devs):
                    d = devs[slot]
                    gx, gy, gz = (v / d["lsb"] for v in d["gyro"])
                    ax, ay, az = (v / ACCEL_LSB_PER_G for v in d["accel"])
                    batt = " ?" if d["battery"] is None else f"{d['battery']:>2}%"
                    hz = count[slot] * THROTTLE / dt
                    rate[slot] = hz if slot not in rate else 0.5 * rate[slot] + 0.5 * hz
                    count[slot] = 0
                    out.append(f"{d['label']:<12}{batt:>5}{rate[slot]:5.0f}Hz   {gx:+8.1f}{gy:+8.1f}{gz:+8.1f}   "
                               f"{ax:+7.2f}{ay:+7.2f}{az:+7.2f}\033[K")
                out.append("\033[K")
                if dd:
                    out.append(f"link: beacons {dd.get('frames', 0):4.0f} Hz   "
                               f"total IMU {dd.get('mic_ok', 0):5.0f} Hz   "
                               f"late {dd.get('late', 0):3.0f} Hz   "
                               f"CRC-bad {dd.get('rx_crc_bad', 0):3.0f}  MIC-bad {dd.get('mic_bad', 0):3.0f}\033[K")
                out.append("\033[J")
                sys.stdout.write("\n".join(out))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        b.raw_notify(False)
        sys.stdout.write("\033[?25h\n")  # show cursor
        sys.stdout.flush()


if __name__ == "__main__":
    main()
