# MX Ink / Quest 3 Touch Plus support

QuestPad originally spoke the Quest 1/2 Touch flavour of Pulsar. This adds the **Quest 3-era,
ECDH-paired** devices — verified end-to-end on the **Logitech MX Ink stylus** (pulsar type
`0x00022301`, UUID `35dacfd963b583c8`) — plus a live 3D viewer and an air-mouse that run off the
stylus IMU.

Crypto and link formats were cross-checked against **github.com/Futuremappermydud/nice-touch**
(a Steam Frame host for the same controllers), which independently confirmed every parameter.

## What's different from Quest 1/2 Touch

| | Quest 1/2 Touch | MX Ink / Touch Plus |
|---|---|---|
| Pairing | plaintext write to register `0x14` | **ECDH (X25519) + AES-CCM**, registers `0x12`/`0x1d`/`0x15` |
| Link keys | one link key | **two**: network key (join) + device key (data) |
| Notification offset | payload byte 7 | **payload byte 3** |
| Input report | Touch notifications (id 0–7) | stylus report **id 20** + IMU id 1 |

## Pairing (ECDH)

Host-driven over QuestPad's DM bridge — **no firmware change needed to pair**; the dongle just
forwards each DM register command. See [`host/pair_ecdh.py`](host/pair_ecdh.py).

1. `reg 0x12` (read): swap 32-byte X25519 public keys.
2. `device_key = X25519_shared_secret[:16]`  (KDF = truncate to 16 B; no HKDF/SHA).
3. `reg 0x1d` (write), 32 bytes = `IV(8) || AES-CCM(device_key, nonce, aad).encrypt(record)`:
   - nonce = `b"\x00"*5 + IV` (CCM packet counter 0, direction 0)
   - aad = `b"\x00"`,  tag length = **4 bytes**  (`PULSAR_CRYPTO_MIC_LENGTH`)
   - plaintext record (20 B) = `struct.pack("<I16s", host_id, network_key)`
4. `reg 0x15`: reset into the main app.

`host_id` (u32, radio base address) and `network_key` (16 B) are **host-chosen random values** —
no pre-shared / UICR key is needed. The record is persisted so the dongle re-hosts standalone.

## Main link (two keys)

Per Pulsar: **slot-0 join / connection requests use the network key; data uplinks use the device
key** (= `shared_secret[:16]`). Both CCM with a 4-byte MIC and `IV = beacon_timestamp_u48 | session<<48`.
`link.rs` now holds both keys and picks by slot in `ccm_start`.

## Stylus input report (notification id 20, 17 bytes)

```
d = chunk data (chunks start at payload byte 3 for this device)
d[0] = 0x04
tip pressure  = d[1] | ((d[2] & 0x0F) << 8)      # 12-bit, 0..4095
side pressure = (d[2] >> 4) | (d[3] << 4)         # 12-bit, 0..4095 (pure analog, not a button)
d[4] buttons:  0x01 A click   0x02 B click   0x04 Meta click
               0x08 A touch   0x20 B touch   0x10 side-pressure contact
```
IMU is notification **id 1** (same 18-byte layout as Touch: u32 µs ts, accel milli-g, gyro).
**Gyro scale = 12.288 LSB/(deg·s⁻¹)** for the MX Ink (1.5× the Touch Plus's 8.192).
Notification id 26 is ASCII debug-log text from the controller — ignore it.

Default gamepad mapping (`gamepad.rs`, fixed for the stylus regardless of single/combined mode):
**tip → R2, side → L2, A → A, B → B, Meta → Guide.** Capacitive touch bits go to `h.touch` (unused
for now; available for touch-to-aim).

## On-device air mouse (Mouse USB mode)

The air mouse also runs **entirely on the dongle** — no host Python. It's a 4th USB mode
(`settings::Mode::Mouse`, after HID/DS4/XInput) that presents a standard HID mouse and drives the
cursor from the connected device's IMU.

- **Switching:** the existing mode gesture — hold **Oculus/Menu + full trigger ~5 s** — now cycles
  **HID → DS4 → XInput → Mouse → HID** (LED cyan / 4 blinks for Mouse). The host `settings_set
  mode=Mouse` also works (Mouse keeps the serial port; XInput does not).
- **Motion:** per IMU sample, `gamepad::emit_mouse` maps the gyro through the same `imu_map` the DS4
  gyro uses (yaw → cursor X, pitch → cursor Y), scales by the device's gyro rate (stylus 12.288,
  controller 8.192 LSB/°·s⁻¹, auto-selected via `is_stylus`), applies a deadzone and `MOUSE_SENS`,
  and accumulates sub-count remainders. Reports stream at the IMU rate (~500 Hz) via the `MOUSE`
  signal to `mouse_task`.
- **Clicks:** stylus — tip/A → left, B → right, Meta → middle. Controller — trigger/A → left,
  grip/B → right, stick-click → middle, thumbstick Y → scroll wheel.
- **Tunables** (consts at the top of the air-mouse block in `gamepad.rs`): `MOUSE_SENS`,
  `MOUSE_INVERT_X/Y`, `MOUSE_DEADZONE_DPS`, and the click/scroll thresholds. Axis signs come out of
  `imu_map` + the invert flags; flip an invert flag if an axis is mirrored.
- **Files:** `mouse.rs` (HID mouse report descriptor + 4-byte report `[buttons][dx][dy][wheel]`),
  the `emit_mouse`/`MOUSE` additions in `gamepad.rs`, the `Mode::Mouse` arm in `main.rs`
  (`mouse_task`) and `settings.rs`, and the cyan LED color in `ui.rs`.

The host-side `airmouse.py` still exists (same mapping, plus live readout); the on-device mode is the
standalone version for use without a PC.

## Firmware changes (all in `firmware/src/`)

- **`link.rs`** — `NET_KEY`/`DEV_KEY`; `ccm_start` selects the key by slot (0 = network, else device);
  `start(id, net_key, dev_key, session)`. Plus a debug `RAW_NOTIFY` that forwards decrypted uplink
  payloads as `EV_LINK_DATA` for input RE.
- **`gamepad.rs`** — `Hand.stylus` (set from `dev_type == 0x22301`); `is_stylus`; notification offset
  3 vs 7; id-20 decode; fixed stylus → gamepad mapping in `build()`.
- **`pairing.rs`** — flash record now stores **both** keys (magic `QPR2`, 11 words). Survives reflashing,
  so the dongle auto-hosts the stylus on boot.
- **`main.rs`** — `CMD_LINK_START` (0x20) and `CMD_PAIR_STORE` (0x22) take an optional device key;
  new `CMD_RAW_NOTIFY` (0x2F).

Backward compatible: Quest 1/2 pass the same key for both roles.

## Host tools (`host/`)

- **`pair_ecdh.py`** — ECDH-pair the stylus, save the bond to the dongle flash, optionally stream
  raw notifications. `--link` also starts the link and dumps the decoded input stream.
- **`dump_notif.py`** — live notification-chunk inspector (`--raw` for full payloads). Used to RE the
  stylus report; flags which id/bytes change as you press things.

## 3D viewer + air mouse (`host/viewer/`)

Model: pulled from the headset's Logitech app, but the clean one is the official FBX from
`https://logitech.github.io/mxink/` → converted to `mx_ink.glb`.

- **`viewer_server.py`** + **`viewer.html`** — Three.js viewer; reads the stylus over the bridge, runs
  a Madgwick filter, streams fused orientation + tip/side pressure + buttons over SSE. Open
  `http://localhost:8737`. (IMU gives orientation only — position drifts without the headset's optical
  tracking.) Needs IBL + low metalness so the trimesh-exported material renders.
- **`calibrate_axes.py`** — guided IMU axis calibration: three steady rotations (roll/pitch/yaw) → a
  sensor→model matrix. `--device {stylus,controller}` writes the matching axis-fix file. The server also applies a yaw-plane mirror (the stylus IMU is
  mirror-handed vs the model on pitch/roll).
- **`airmouse.py`** — gyro-rate air mouse via uinput (works under Wayland; needs the `input` group,
  no root). yaw rate → cursor X, pitch rate → cursor Y. Live readout of IMU/cursor rate (~650 Hz, one
  sample per uplink), gyro rates, and inputs. Tunables at the top (`SENS`, `INVERT_X/Y`, deadzone,
  click thresholds). Works for **both devices** via `--device {stylus,controller}`:
  - **stylus** (default): tip/A → left, B → right, Meta → middle; side pressure unmapped.
  - **controller** (Quest 3 Touch Plus): trigger/A → left, grip/B → right, stick click → middle,
    thumbstick Y → scroll wheel.

  Motion is the same IMU path for both; only the **gyro scale** differs (stylus 12.288, Touch Plus
  **8.192** LSB/°·s⁻¹) and the click decode (stylus id 20 vs controller id 3 trigger/grip + id 4
  buttons + id 2 stick). The notification offset (byte 3 vs 7) is auto-detected by locating the id-1
  IMU chunk, so it doesn't matter which the device uses. Each device keeps its own axis-fix file
  (`axis_fix.json` / `axis_fix_controller.json`) — calibrate each with
  `calibrate_axes.py --device <type>`. Only one device can be bonded/hosted at a time, so pair the
  one you want to test first (`pair_ecdh.py`, controller in pairing mode).

## Quickstart

```bash
cd host
python3 pair_ecdh.py            # MX Ink in pairing mode; pairs + saves the bond (then auto-hosts)

cd viewer
python3 calibrate_axes.py       # once: guided roll/pitch/yaw calibration
python3 viewer_server.py        # live 3D viewer at http://localhost:8737
python3 airmouse.py             # or: use it as an air mouse
```
Only one program can hold `/dev/ttyACM0` at a time.
