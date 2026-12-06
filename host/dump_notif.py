"""Live view of a connected controller's decrypted notification chunks, for input RE.

Needs the link already running (e.g. after `pair_ecdh.py --link`, or the dongle hosting a
stored pairing). Enables the firmware's raw-notify forward, decodes the Pulsar TL notification
chunks, and prints each notification ID's latest payload -- highlighting bytes that just changed.

Press the stylus's tip / side button / buttons / move it, and watch which ID + bytes react.

  python3 dump_notif.py            # live table, updates on change
  python3 dump_notif.py --raw      # also dump every raw payload line
"""
import argparse
import sys
import time

from bridge import Bridge

EV_LINK_DATA = 0xA1


def chunks(buf):
    """Decode Pulsar TL notification chunks (6-bit id + 6-bit len, per nice-touch)."""
    out = []
    i = 0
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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--raw", action="store_true", help="also print every raw payload")
    ap.add_argument("--imu", action="store_true", help="include the id-1 IMU chunk (noisy)")
    ap.add_argument("--slot", type=int, default=None, help="only this slot")
    args = ap.parse_args()

    b = Bridge()
    print("dongle:", b.ping())
    st = b.status()
    print("status:", st)
    if not st["controllers"]:
        print("\nNo controller connected. Start the link first (pair_ecdh.py --link, or a stored pairing).")
        return

    b.raw_notify(True)
    print("raw-notify ON. Manipulate the stylus; Ctrl-C to stop.\n")
    latest = {}   # id -> last bytes
    try:
        while True:
            for f in b.frames(timeout=1.0):
                if f[0] != EV_LINK_DATA:
                    continue
                slot, rssi, mic_ok = f[1], f[2], f[3]
                payload = f[4:]
                if args.slot is not None and slot != args.slot:
                    continue
                if len(payload) < 8:
                    continue
                if args.raw:
                    # Full plaintext from the slot byte, de-duplicated, so chunk boundaries are visible.
                    key = bytes(payload)
                    if key != latest.get("_raw"):
                        print(f"RAW slot{slot} len{len(payload)}: {bytes(payload).hex(' ')}")
                        latest["_raw"] = key
                    continue
                # MX Ink chunks start at byte 3 (slot + 2-byte TL header), not 7 like Touch.
                for ident, data in chunks(payload[3:]):
                    if ident == 1 and not args.imu:
                        continue  # IMU: constant noise, hidden unless --imu
                    prev = latest.get(ident)
                    if prev != data:
                        mark = "" if prev is None else "  <-- changed"
                        print(f"  id {ident:2d} ({ident:#04x}) len {len(data):2d}: {data.hex(' ')}{mark}")
                        latest[ident] = bytes(data)
    except KeyboardInterrupt:
        pass
    finally:
        b.raw_notify(False)
        print("\nraw-notify OFF")
        print("\nIDs seen:")
        for ident in sorted(latest):
            print(f"  id {ident:2d} ({ident:#04x}) len {len(latest[ident]):2d}: {latest[ident].hex(' ')}")


if __name__ == "__main__":
    main()
