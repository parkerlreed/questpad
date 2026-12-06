"""MX Ink / Touch Plus air mouse: point/tilt the device to move the cursor; buttons click.

Gyro-rate mouse (like a Wii remote): yaw rate -> cursor X, pitch rate -> cursor Y. Reuses the
axis-fix matrix from calibrate_axes.py to know which axes are yaw/pitch. Injects a virtual mouse
via uinput (works under Wayland; you're in the `input` group so no root needed).

  python3 airmouse.py                      # MX Ink stylus (default)
  python3 airmouse.py --device controller  # Quest 3 Touch Plus controller

Motion is identical for both (IMU notification id 1). The devices differ only in gyro scale, which
axis-fix file they use, and how clicks are decoded. Calibrate each device once:
  python3 calibrate_axes.py --device stylus|controller

Clicks:
  stylus      tip / A -> left,  B -> right,  Meta -> middle   (side pressure unmapped)
  controller  trigger / A -> left,  grip / B -> right,  stick click -> middle,  stick Y -> scroll

Needs the link up (stored bond auto-hosts) and nothing else holding the serial port. Ctrl-C to stop.
"""
import argparse
import json
import os
import sys
import time

import numpy as np
from evdev import UInput, ecodes as e

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "vendor"))
from bridge import Bridge

HERE = os.path.dirname(os.path.abspath(__file__))

# per-device: gyro counts -> deg/s, and which axis-fix file to use
DEVICES = {
    "stylus":     {"gyro": 12.288, "fix": "axis_fix.json"},
    "controller": {"gyro": 8.192,  "fix": "axis_fix_controller.json"},
}

# --- tunables ---
SENS = 45.0                 # pixels per degree of rotation
DEADZONE_DPS = 1.5          # ignore slow gyro drift below this
INVERT_X = True             # flip if turning right moves the cursor left
INVERT_Y = True             # flip if tilting up moves the cursor down
TIP_PRESS, TIP_RELEASE = 250, 100         # stylus tip-pressure click (0..4095), hysteresis
TRIG_PRESS, TRIG_RELEASE = 0.35, 0.15     # controller trigger pull-depth click (0..1)
GRIP_PRESS, GRIP_RELEASE = 0.40, 0.20     # controller grip pull-depth click (0..1)
SCROLL_DEADZONE = 0.3       # thumbstick deflection below this doesn't scroll (0..1)
SCROLL_RATE = 12.0          # wheel notches/sec at full stick deflection


def chunks(buf):
    out, i = [], 0
    while i + 2 <= len(buf):
        b0, b1 = buf[i], buf[i + 1]
        if not b1 & 0x80:
            break
        length = (b0 >> 5) | ((b1 & 7) << 3)
        ident = (b0 & 0x1F) | (((b1 >> 3) & 1) << 5)
        i += 2
        out.append((ident, buf[i:i + length]))
        i += length
    return out


def pick_offset(payload):
    """MX Ink/Touch Plus chunks start at byte 3, older Quest 1/2 Touch at byte 7.
    Return whichever offset yields a plausible IMU chunk (id 1, >=18 bytes), else 3."""
    for off in (3, 7):
        for ident, d in chunks(payload[off:]):
            if ident == 1 and len(d) >= 18:
                return off
    return 3


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", choices=DEVICES, default="stylus", help="device type (default: stylus)")
    ap.add_argument("--sens", type=float, default=SENS, help="pixels per degree of rotation")
    ap.add_argument("--gyro", type=float, default=None, help="override gyro LSB/dps")
    args = ap.parse_args()
    cfg = DEVICES[args.device]
    gyro_lsb = args.gyro or cfg["gyro"]
    is_stylus = args.device == "stylus"

    b = Bridge()
    print("dongle:", b.ping())
    st = b.status()
    if not st["controllers"]:
        print("!! Nothing connected. Make sure the link is up (stored bond auto-hosts).")
        return
    print(f"device: {args.device} | gyro {gyro_lsb} LSB/dps | connected: {st['controllers']}")

    fixp = os.path.join(HERE, cfg["fix"])
    M = np.array(json.load(open(fixp))["M"]) if os.path.exists(fixp) else np.eye(3)
    print("axis fix:", cfg["fix"], "(loaded)" if os.path.exists(fixp)
          else f"(MISSING -- run: python3 calibrate_axes.py --device {args.device})")

    cap = {e.EV_REL: [e.REL_X, e.REL_Y, e.REL_WHEEL],
           e.EV_KEY: [e.BTN_LEFT, e.BTN_RIGHT, e.BTN_MIDDLE]}
    ui = UInput(cap, name=f"airmouse-{args.device}")
    print("virtual mouse ->", ui.device.path, "\n  move the device; Ctrl-C to stop.\n")

    b.raw_notify(True)
    off = None
    last_ts = None
    accx = accy = accw = 0.0
    out_left = out_right = out_middle = False
    # latched input sub-states (combined into buttons once per frame)
    s = {"tip": 0, "trig": False, "grip": False, "btn": 0, "yaw": 0.0, "pitch": 0.0}
    imu_n = pkt_n = 0
    t_rep = time.time()

    def hold(code, want, flag):
        if want != flag:
            ui.write(e.EV_KEY, code, int(want))
        return want

    try:
        while True:
            for f in b.frames(timeout=1.0):
                if f[0] != 0xA1 or len(f) < 12:
                    continue
                payload = bytes(f[4:])
                if off is None:
                    off = pick_offset(payload)
                    print(f"  notification offset: byte {off}\n")
                moved = False
                for ident, d in chunks(payload[off:]):
                    if ident == 1 and len(d) >= 18:
                        ts = int.from_bytes(d[0:4], "little")
                        g = np.array([int.from_bytes(d[o:o + 2], "little", signed=True) / gyro_lsb
                                      for o in (12, 14, 16)])
                        gm = M @ g  # model frame: [pitch, yaw, roll] deg/s
                        dt = 0.004 if last_ts is None else ((ts - last_ts) & 0xFFFFFFFF) / 1e6
                        if dt <= 0 or dt > 0.1:
                            dt = 0.004
                        last_ts = ts
                        yaw, pitch = gm[1], gm[0]
                        s["yaw"], s["pitch"] = yaw, pitch
                        imu_n += 1
                        if abs(yaw) < DEADZONE_DPS:
                            yaw = 0.0
                        if abs(pitch) < DEADZONE_DPS:
                            pitch = 0.0
                        accx += yaw * dt * args.sens * (-1 if INVERT_X else 1)
                        accy += pitch * dt * args.sens * (-1 if INVERT_Y else 1)
                        moved = True
                    elif is_stylus and ident == 20 and len(d) >= 5:
                        s["tip"] = d[1] | ((d[2] & 0x0F) << 8)
                        s["btn"] = d[4]
                    elif not is_stylus and ident == 4 and len(d) >= 1:
                        s["btn"] = d[0]  # bit0 A, bit1 B, bit2 stick click, bit3 system
                    elif not is_stylus and ident == 3 and len(d) >= 3:
                        traw = d[0] | (d[1] & 0xF) << 8
                        graw = d[1] >> 4 | d[2] << 4
                        td, gd = 1 - traw / 4095.0, 1 - graw / 4095.0
                        s["trig"] = td > (TRIG_RELEASE if s["trig"] else TRIG_PRESS)
                        s["grip"] = gd > (GRIP_RELEASE if s["grip"] else GRIP_PRESS)
                        s["tip"] = int(td * 100)  # reuse for the readout
                    elif not is_stylus and ident == 2 and len(d) >= 4:
                        sy = int.from_bytes(d[2:4], "little", signed=True) / 32767.0
                        if abs(sy) > SCROLL_DEADZONE:
                            accw += -sy * SCROLL_RATE * 0.004   # push up = scroll up

                # combine latched states into the three buttons, once per frame
                if is_stylus:
                    want_left = bool(s["btn"] & 0x01) or s["tip"] > (TIP_RELEASE if out_left else TIP_PRESS)
                    want_right = bool(s["btn"] & 0x02)
                    want_middle = bool(s["btn"] & 0x04)
                else:
                    want_left = s["trig"] or bool(s["btn"] & 0x01)
                    want_right = s["grip"] or bool(s["btn"] & 0x02)
                    want_middle = bool(s["btn"] & 0x04)
                out_left = hold(e.BTN_LEFT, want_left, out_left)
                out_right = hold(e.BTN_RIGHT, want_right, out_right)
                out_middle = hold(e.BTN_MIDDLE, want_middle, out_middle)

                if moved:
                    pkt_n += 1
                ix, iy, iw = int(accx), int(accy), int(accw)
                if ix:
                    ui.write(e.EV_REL, e.REL_X, ix); accx -= ix
                if iy:
                    ui.write(e.EV_REL, e.REL_Y, iy); accy -= iy
                if iw:
                    ui.write(e.EV_REL, e.REL_WHEEL, iw); accw -= iw
                ui.syn()

                now = time.time()
                if now - t_rep >= 0.5:
                    dt = now - t_rep
                    btns = f"L{'*' if out_left else '-'} R{'*' if out_right else '-'} M{'*' if out_middle else '-'}"
                    extra = f"tip {s['tip']:4d}" if is_stylus else f"trig {s['tip']:3d}%"
                    sys.stdout.write(
                        f"\rIMU {imu_n/dt:5.0f} Hz  cursor {pkt_n/dt:4.0f} Hz | "
                        f"yaw {s['yaw']:+7.1f}  pitch {s['pitch']:+7.1f} deg/s | {extra} | {btns}   ")
                    sys.stdout.flush()
                    imu_n = pkt_n = 0
                    t_rep = now
    except KeyboardInterrupt:
        pass
    finally:
        b.raw_notify(False)
        ui.close()
        print("\nstopped.")


if __name__ == "__main__":
    main()
