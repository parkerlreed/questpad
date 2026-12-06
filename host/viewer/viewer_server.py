"""Live 3D viewer for the MX Ink: streams the stylus's fused orientation + inputs to a browser.

Reads the dongle over the QuestPad bridge (the link must be running -- it is, if a bond is stored,
or after `pair_ecdh.py`), enables the firmware's raw-notify forward, decodes the id-1 IMU and id-20
input report, runs a Madgwick orientation filter, and serves a Three.js page that shows the real
Logitech MX Ink model (pulled from the headset) rotating with the stylus, plus tip/side pressure
bars and the A / B / Meta buttons.

  python3 viewer_server.py            # then open http://localhost:8737
Close other programs using the dongle's serial port first (only one can hold it).

Orientation only: IMU gives reliable attitude; absolute position drifts in seconds without the
headset's optical tracking, so the model rotates in place.
"""
import http.server
import json
import math
import os
import socketserver
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "vendor"))
from bridge import Bridge

PORT = 8737
HERE = os.path.dirname(os.path.abspath(__file__))

# Gyro counts -> deg/s. Touch Plus is 8.192 LSB/(deg/s); the MX Ink reads 1.5x fast at that,
# so it's 12.288. Tweak if a physical 90-degree turn isn't exactly 90 on screen.
GYRO_LSB_PER_DPS = 12.288

# shared state, updated by the reader thread
state = {"q": [0.0, 0.0, 0.0, 1.0], "tip": 0, "side": 0, "buttons": 0, "fps": 0.0, "connected": False}
lock = threading.Lock()


def chunks(buf):
    """Pulsar TL notification chunks (6-bit id + 6-bit length)."""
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


class Madgwick:
    """IMU-only Madgwick filter (gyro + accel). Quaternion is [w, x, y, z]."""

    def __init__(self, beta=0.08):
        self.beta = beta
        self.q = [1.0, 0.0, 0.0, 0.0]

    def update(self, gx, gy, gz, ax, ay, az, dt):
        q0, q1, q2, q3 = self.q
        n = math.sqrt(ax * ax + ay * ay + az * az)
        if n > 1e-6:
            ax, ay, az = ax / n, ay / n, az / n
            # gradient-descent correction from the accelerometer
            f1 = 2 * (q1 * q3 - q0 * q2) - ax
            f2 = 2 * (q0 * q1 + q2 * q3) - ay
            f3 = 2 * (0.5 - q1 * q1 - q2 * q2) - az
            j11, j12, j13, j14 = -2 * q2, 2 * q3, -2 * q0, 2 * q1
            j21, j22, j23, j24 = 2 * q1, 2 * q0, 2 * q3, 2 * q2
            j31, j32, j33 = 0.0, -4 * q1, -4 * q2
            s0 = j11 * f1 + j21 * f2
            s1 = j12 * f1 + j22 * f2 + j32 * f3
            s2 = j13 * f1 + j23 * f2 + j33 * f3
            s3 = j14 * f1 + j24 * f2
            sn = math.sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3)
            if sn > 1e-9:
                s0, s1, s2, s3 = s0 / sn, s1 / sn, s2 / sn, s3 / sn
        else:
            s0 = s1 = s2 = s3 = 0.0
        # rate of change from gyro, minus the correction
        qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz) - self.beta * s0
        qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy) - self.beta * s1
        qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx) - self.beta * s2
        qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx) - self.beta * s3
        q0 += qd0 * dt
        q1 += qd1 * dt
        q2 += qd2 * dt
        q3 += qd3 * dt
        n = math.sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3) or 1.0
        self.q = [q0 / n, q1 / n, q2 / n, q3 / n]
        return self.q


def reader():
    b = Bridge()
    print("dongle:", b.ping())
    st = b.status()
    print("status:", st)
    if not st["controllers"]:
        print("\n!! No controller connected. Start the link first (stored bond auto-hosts, "
              "or run pair_ecdh.py). The viewer will show the model but it won't move.")
    b.raw_notify(True)
    fuse = Madgwick()
    # sensor->model axis fix from calibrate_axes.py (identity if absent)
    fixp = os.path.join(HERE, "axis_fix.json")
    M = np.array(json.load(open(fixp))["M"]) if os.path.exists(fixp) else np.eye(3)
    print("axis fix:", "loaded" if os.path.exists(fixp) else "none (run calibrate_axes.py)")
    last_ts = None
    cnt, t0 = 0, time.time()
    try:
        while True:
            for f in b.frames(timeout=1.0):
                if f[0] != 0xA1 or len(f) < 12:
                    continue
                payload = bytes(f[4:])
                for ident, d in chunks(payload[3:]):
                    if ident == 1 and len(d) >= 18:
                        ts = int.from_bytes(d[0:4], "little")
                        ax = int.from_bytes(d[6:8], "little", signed=True) / 1000.0     # g
                        ay = int.from_bytes(d[8:10], "little", signed=True) / 1000.0
                        az = int.from_bytes(d[10:12], "little", signed=True) / 1000.0
                        gx = int.from_bytes(d[12:14], "little", signed=True) / GYRO_LSB_PER_DPS * math.pi / 180.0  # rad/s
                        gy = int.from_bytes(d[14:16], "little", signed=True) / GYRO_LSB_PER_DPS * math.pi / 180.0
                        gz = int.from_bytes(d[16:18], "little", signed=True) / GYRO_LSB_PER_DPS * math.pi / 180.0
                        if last_ts is None:
                            dt = 0.004
                        else:
                            dt = ((ts - last_ts) & 0xFFFFFFFF) / 1e6
                            if dt <= 0 or dt > 0.1:
                                dt = 0.004
                        last_ts = ts
                        a = M @ np.array([ax, ay, az])
                        g = M @ np.array([gx, gy, gz])
                        q = fuse.update(g[0], g[1], g[2], a[0], a[1], a[2], dt)
                        cnt += 1
                        with lock:
                            # Madgwick q is [w,x,y,z]; Three.js wants [x,y,z,w].
                            # The stylus IMU is mirror-handed vs the model on the pitch/roll plane,
                            # so mirror across yaw: (w,x,y,z) -> (w,-x,y,-z)  [reverses pitch+roll].
                            state["q"] = [-q[1], q[2], -q[3], q[0]]
                            state["connected"] = True
                    elif ident == 20 and len(d) >= 5:
                        with lock:
                            state["tip"] = d[1] | ((d[2] & 0x0F) << 8)
                            state["side"] = (d[2] >> 4) | (d[3] << 4)
                            state["buttons"] = d[4]
            now = time.time()
            if now - t0 >= 1.0:
                with lock:
                    state["fps"] = round(cnt / (now - t0), 1)
                cnt, t0 = 0, now
    finally:
        b.raw_notify(False)


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)

    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            try:
                while True:
                    with lock:
                        data = json.dumps(state)
                    self.wfile.write(f"data: {data}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(1 / 60)
            except (BrokenPipeError, ConnectionResetError):
                return
        if self.path == "/":
            self.path = "/viewer.html"
        return super().do_GET()


class ThreadingServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True


def main():
    threading.Thread(target=reader, daemon=True).start()
    srv = ThreadingServer(("127.0.0.1", PORT), Handler)
    print(f"\n  open  http://localhost:{PORT}\n")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
