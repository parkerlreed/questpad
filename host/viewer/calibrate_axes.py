"""Guided IMU axis calibration for the MX Ink viewer.

You perform three slow, steady one-direction rotations; this reads the raw gyro during each to
find which sensor axis (and sign) each real-world rotation is on, then writes axis_fix.json (a 3x3
sensor->model rotation) that viewer_server.py applies. Deterministic -- no trial and error.

Run with the link up (stored bond auto-hosts) and nothing else holding the serial port:
  python3 calibrate_axes.py                      # MX Ink stylus (-> axis_fix.json)
  python3 calibrate_axes.py --device controller  # Touch Plus (-> axis_fix_controller.json)
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "vendor"))
from bridge import Bridge

HERE = os.path.dirname(os.path.abspath(__file__))
FIX_FILE = {"stylus": "axis_fix.json", "controller": "axis_fix_controller.json"}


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


def read_gyro(b, seconds):
    """Collect bias-free-ish raw gyro samples (deg/s) for `seconds`, return Nx3 array."""
    samples = []
    t_end = time.time() + seconds
    while time.time() < t_end:
        for f in b.frames(timeout=0.5):
            if f[0] != 0xA1 or len(f) < 12:
                continue
            for ident, d in chunks(bytes(f[4:])[3:]):
                if ident == 1 and len(d) >= 18:
                    g = [int.from_bytes(d[o:o + 2], "little", signed=True) / 8.192 for o in (12, 14, 16)]
                    samples.append(g)
            if time.time() >= t_end:
                break
    return np.array(samples) if samples else np.zeros((1, 3))


def capture(b, prompt, bias, seconds=2.5):
    input(f"\n{prompt}\n  Press Enter, then START the motion and keep it steady...")
    print("  capturing", end="", flush=True)
    g = read_gyro(b, seconds) - bias
    print(" done.")
    mean = g.mean(axis=0)
    axis = mean / (np.linalg.norm(mean) + 1e-9)
    dom = "XYZ"[int(np.argmax(np.abs(mean)))]
    print(f"  -> dominant sensor gyro axis: {dom}  (vector {np.round(mean,1).tolist()} deg/s)")
    return axis


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", choices=FIX_FILE, default="stylus", help="device type (default: stylus)")
    args = ap.parse_args()
    out = os.path.join(HERE, FIX_FILE[args.device])
    # the end you point with: the stylus tip, or the controller's ring/front
    nose = "TIP" if args.device == "stylus" else "FRONT (ring end)"

    b = Bridge()
    print("dongle:", b.ping())
    print("calibrating:", args.device, "->", FIX_FILE[args.device])
    st = b.status()
    if not st["controllers"]:
        print("!! Nothing connected. Make sure the link is up first.")
        return
    b.raw_notify(True)
    try:
        input(f"\nHold the {args.device} COMPLETELY STILL (rest it on the desk). Press Enter to measure bias...")
        bias = read_gyro(b, 1.5).mean(axis=0)
        print(f"  gyro bias: {np.round(bias,1).tolist()} deg/s")

        roll = capture(b, "1/3  ROLL about the long axis: spin it steadily in ONE direction "
                          "(like slowly unscrewing a cap), ~2.5 s.", bias)
        pitch = capture(b, f"2/3  PITCH: hold it pointing away from you and steadily raise the {nose} UP, ~2.5 s.", bias)
        yaw = capture(b, f"3/3  YAW: hold it level and steadily swing the {nose} to your LEFT, ~2.5 s.", bias)
    finally:
        b.raw_notify(False)

    # Columns = model axes expressed in sensor frame: X=pitch, Y=yaw, Z=roll(length).
    A = np.column_stack([pitch, yaw, roll])
    # Nearest proper rotation (orthonormalize), keep right-handed.
    U, _, Vt = np.linalg.svd(A)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    M = R.T  # sensor -> model
    json.dump({"M": M.tolist()}, open(out, "w"), indent=2)
    print(f"\nwrote {out}")
    print(f"Run: python3 airmouse.py --device {args.device}" if args.device == "controller"
          else "Restart the viewer (python3 viewer_server.py) and reload the page.")
    print("If one rotation is still mirrored, tell me which (roll / pitch / yaw) and I'll flip it.")


if __name__ == "__main__":
    main()
