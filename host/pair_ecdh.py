"""ECDH pairing for the Quest 3 Touch Plus / MX Ink, driven over the QuestPad DM bridge.

Crypto confirmed against Futuremappermydud/nice-touch (touch_plus_pairing.py), which paired a real
Touch Plus:
  - reg 0x12 (read): swap 32-byte X25519 public keys.
  - device_key = X25519_shared_secret[:16]        (KDF = truncate to 16 B; no HKDF).
  - reg 0x1d (write): 8-byte IV + AES-CCM(device_key, nonce = b'\\0'*5 + IV, aad = b'\\0', tag = 4 B)
                      of the 20-byte record  <u32 host_id LE><16-byte network_key>.
  - reg 0x15: reset into the main app.
The host_id and network_key are host-chosen random values -- no Quest UICR key is needed.

Put the MX Ink into pairing mode first, then run:
  python3 pair_ecdh.py              # pair only (validates the device accepts our bond)
  python3 pair_ecdh.py --link       # pair, then start the main link and watch for controller data
"""
import argparse
import json
import os
import secrets
import struct
import time

from bridge import Bridge
from dm import good_network_id
from cryptography.hazmat.primitives.asymmetric.x25519 import X25519PrivateKey, X25519PublicKey
from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
from cryptography.hazmat.primitives.ciphers.aead import AESCCM

ECDH_PUBKEY = 0x12   # read:  32B host pubkey -> 32B device pubkey
BOND_WRITE = 0x1D    # write: 8B IV + 24B AES-CCM(20B record)
RESET = 0x15         # reset into the main app

BOND_FILE = os.path.join(os.path.dirname(__file__), "pairing_ecdh.json")


def pair(b, *, host_id=None, network_key=None):
    """Run the ECDH exchange. Returns (host_id, network_key, device_key) on success."""
    host_id = host_id if host_id is not None else good_network_id()
    network_key = network_key if network_key is not None else secrets.token_bytes(16)

    priv = X25519PrivateKey.generate()
    host_pub = priv.public_key().public_bytes(Encoding.Raw, PublicFormat.Raw)
    print("host_pub:   ", host_pub.hex())

    err, dev_pub = b.dm_cmd(ECDH_PUBKEY, host_pub, read=True)
    dev_pub = bytes(dev_pub)
    print(f"reg 0x12 -> err={err} len={len(dev_pub)} dev_pub={dev_pub.hex()}")
    if err or len(dev_pub) < 32:
        raise SystemExit("public-key exchange failed")

    shared = priv.exchange(X25519PublicKey.from_public_bytes(dev_pub[:32]))
    device_key = shared[:16]
    print("shared secret:", shared.hex())
    print("device_key (shared[:16]):", device_key.hex())

    iv = secrets.token_bytes(8)
    nonce = bytes(5) + iv                    # CCM packet counter = 0, direction = 0
    record = struct.pack("<I16s", host_id, network_key)      # 20 bytes
    ciphertext = AESCCM(device_key, tag_length=4).encrypt(nonce, record, b"\x00")  # 24 bytes
    payload = iv + ciphertext                 # 32 bytes on the wire
    print(f"host_id={host_id:#010x} network_key={network_key.hex()}")
    print(f"reg 0x1d payload ({len(payload)} B): {payload.hex()}")

    err, resp = b.dm_cmd(BOND_WRITE, payload)
    print(f"reg 0x1d -> err={err} resp={bytes(resp).hex()}")
    if err:
        raise SystemExit("controller REJECTED the bond write (MIC/crypto wrong or not in pairing mode)")
    print("*** controller ACCEPTED the bond -- ECDH pairing crypto confirmed ***")

    try:
        b.dm_cmd(RESET)
    except (TimeoutError, RuntimeError):
        pass  # the controller resets around the time it acks; the reply may not arrive
    print("sent reset into main app")
    return host_id, network_key, device_key


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--link", action="store_true",
                    help="after pairing, start the main link and poll for controller data")
    ap.add_argument("--timeout", type=float, default=90.0, help="pairing-mode wait, seconds")
    args = ap.parse_args()

    b = Bridge()
    print("dongle:", b.ping())
    b.dm_start(any_device=True)
    print("waiting for the MX Ink / Touch Plus in pairing mode...")
    ok, id0, id1 = b.dm_wait_link(timeout=args.timeout)
    print(f"connected id0={id0:#010x} id1={id1:#010x}")
    time.sleep(0.05)

    host_id, network_key, device_key = pair(b)

    bond = {
        "controller": f"{id0:08x}{id1:08x}",
        "host_id": host_id,
        "network_key": network_key.hex(),
        "device_key": device_key.hex(),
        "paired_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    json.dump(bond, open(BOND_FILE, "w"), indent=2)
    print(f"bond saved to {BOND_FILE}")

    # Persist to dongle flash: it then re-hosts the stylus on its own at power-up (and the
    # pairing page survives reflashing), so you don't need to re-pair each time.
    stored = b.pair_store(host_id, network_key, device_key=device_key)
    print("bond saved to the dongle flash (auto-hosts on boot)" if stored
          else "WARNING: saving the bond to the dongle failed")

    if not args.link:
        return  # pair_store already started the link from flash

    # pair_store already started the link (net_key for the join, device_key for data).
    print("\nlink running from the stored bond...")
    # Wait for the controller to join, then stream its raw notifications in the same session.
    from dump_notif import chunks
    for _ in range(10):
        time.sleep(0.5)
        s = b.link_stats()
        print("  link: joins=%d mic_ok=%d mic_bad=%d" % (s["joins"], s["mic_ok"], s["mic_bad"]))
        if s["joins"]:
            break
    print("\n--- raw notifications (press tip / side / buttons, move it; Ctrl-C to stop) ---")
    b.raw_notify(True)
    latest = {}
    try:
        while True:
            for f in b.frames(timeout=1.0):
                if f[0] != 0xA1 or len(f) < 12:
                    continue
                for ident, data in chunks(bytes(f[4:])[7:]):
                    if latest.get(ident) != data:
                        mark = "" if ident not in latest else "  <-- changed"
                        print("  id %2d (%#04x) len %2d: %s%s" % (ident, ident, len(data), bytes(data).hex(" "), mark))
                        latest[ident] = bytes(data)
    except KeyboardInterrupt:
        pass
    finally:
        b.raw_notify(False)
        print("\nIDs seen:")
        for ident in sorted(latest):
            print("  id %2d (%#04x) len %2d: %s" % (ident, ident, len(latest[ident]), latest[ident].hex(" ")))


if __name__ == "__main__":
    main()
