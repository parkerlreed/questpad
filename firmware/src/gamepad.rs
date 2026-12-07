//! Touch controllers -> one combined pad state, encoded per USB mode (HID here, DS4 in `ds4.rs`,
//! XInput in `xinput.rs`), plus the power policy (the controllers have no off switch) and the
//! mode gesture.
//!
//! Notification ids (verified on air, see PROTOCOL.md): 0 battery %; 1 IMU [ts u48][accel xyz i16
//! 1024/g][gyro xyz i16 8.192/dps]; 2 stick x,y i16 (+y up, 0,0 at rest: the controllers apply
//! their own calibration); 3 trigger, grip 12-bit packed, inverted (4095 released); 4 buttons
//! (bit0 A/X, bit1 B/Y, bit2 stick click, bit3 Oculus/menu); 5 capacitive touch (bits 0..3 on A/X,
//! B/Y, stick, trigger; bits 4..7 near the same; the thumb rest has no sensor of its own); 6 status
//! flags (bit0 dead battery, bit4 standby); 7 raw touch levels of the same four sensors, u8 each.

use core::sync::atomic::{AtomicBool, Ordering};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;

use crate::settings;

// ---- combined pad state ----

pub const BTN_A: u16 = 1 << 0;
pub const BTN_B: u16 = 1 << 1;
pub const BTN_X: u16 = 1 << 2;
pub const BTN_Y: u16 = 1 << 3;
pub const BTN_LB: u16 = 1 << 4;
pub const BTN_RB: u16 = 1 << 5;
pub const BTN_BACK: u16 = 1 << 6;
pub const BTN_START: u16 = 1 << 7;
pub const BTN_LS: u16 = 1 << 8;
pub const BTN_RS: u16 = 1 << 9;
pub const BTN_GUIDE: u16 = 1 << 10;

#[derive(Clone, Copy, Default)]
pub struct Imu {
    /// Controller IMU units: accel 1024 LSB/g, gyro 8.192 LSB/(deg/s), its resting offset removed (`Rest`).
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
    /// Controller timestamp, µs (low 32 bits).
    pub ts: u32,
}

/// Everything a USB encoder needs. Sticks use HID convention (+y = down).
#[derive(Clone, Copy, Default)]
pub struct Pad {
    pub buttons: u16,
    pub lt: u8,
    pub rt: u8,
    pub lx: i16,
    pub ly: i16,
    pub rx: i16,
    pub ry: i16,
    /// Lowest battery % among connected controllers (None if none connected).
    pub battery: Option<u8>,
    pub imu: Imu,
    pub connected: u8,
    /// Thumb down on the sensors chosen in settings (`touch_left` / `touch_right`): bit 0 left, bit 1 right.
    pub thumbs: u8,
}

/// Latest pad state for the active USB mode's encoder.
pub static PAD: Signal<CriticalSectionRawMutex, Pad> = Signal::new();

/// Latest air-mouse report (Mouse mode): [buttons][dx i8][dy i8][wheel i8]. Signalled per IMU sample.
pub static MOUSE: Signal<CriticalSectionRawMutex, [u8; 4]> = Signal::new();

/// Whether the link drives the gamepad; a host CMD_PAD_SET takes over (HID mode) until the link restarts.
pub static AUTO: AtomicBool = AtomicBool::new(true);

// ---- HID mode report ----
//
// Input report (14 bytes):
//   [0..2]  buttons u16: A B X Y LB RB Back Start LS RS Guide (bits 0..10)
//   [2]     hat (low nibble, 0..7 clockwise from up, 8 = released)
//   [3]     left trigger u8, [4] right trigger u8
//   [5..13] left X, left Y, right X, right Y as i16 LE (Y down is positive, like HID)
//   [13]    battery % (lowest controller; 0 = none connected)
// Output report (2 bytes): rumble amplitude for the left, right controller (0 = off).

pub const REPORT_LEN: usize = 14;
pub const OUT_REPORT_LEN: usize = 2;

#[rustfmt::skip]
pub const REPORT_DESCRIPTOR: &[u8] = &[
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x05,       // Usage (Gamepad)
    0xA1, 0x01,       // Collection (Application)
    0x05, 0x09,       //   Usage Page (Button)
    0x19, 0x01,       //   Usage Minimum (1)
    0x29, 0x10,       //   Usage Maximum (16)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x01,       //   Logical Maximum (1)
    0x75, 0x01,       //   Report Size (1)
    0x95, 0x10,       //   Report Count (16)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    0x05, 0x01,       //   Usage Page (Generic Desktop)
    0x09, 0x39,       //   Usage (Hat Switch)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x07,       //   Logical Maximum (7)
    0x35, 0x00,       //   Physical Minimum (0)
    0x46, 0x3B, 0x01, //   Physical Maximum (315)
    0x65, 0x14,       //   Unit (Degrees)
    0x75, 0x04,       //   Report Size (4)
    0x95, 0x01,       //   Report Count (1)
    0x81, 0x42,       //   Input (Data, Var, Abs, Null State)
    0x65, 0x00,       //   Unit (None)
    0x75, 0x04,       //   Report Size (4)
    0x95, 0x01,       //   Report Count (1)
    0x81, 0x03,       //   Input (Const) padding
    0x09, 0x32,       //   Usage (Z)  left trigger
    0x09, 0x35,       //   Usage (Rz) right trigger
    0x15, 0x00,       //   Logical Minimum (0)
    0x26, 0xFF, 0x00, //   Logical Maximum (255)
    0x75, 0x08,       //   Report Size (8)
    0x95, 0x02,       //   Report Count (2)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    0x09, 0x30,       //   Usage (X)  left stick
    0x09, 0x31,       //   Usage (Y)
    0x09, 0x33,       //   Usage (Rx) right stick
    0x09, 0x34,       //   Usage (Ry)
    0x16, 0x00, 0x80, //   Logical Minimum (-32768)
    0x26, 0xFF, 0x7F, //   Logical Maximum (32767)
    0x75, 0x10,       //   Report Size (16)
    0x95, 0x04,       //   Report Count (4)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    0x05, 0x06,       //   Usage Page (Generic Device Controls)
    0x09, 0x20,       //   Usage (Battery Strength)
    0x15, 0x00,       //   Logical Minimum (0)
    0x25, 0x64,       //   Logical Maximum (100)
    0x75, 0x08,       //   Report Size (8)
    0x95, 0x01,       //   Report Count (1)
    0x81, 0x02,       //   Input (Data, Var, Abs)
    0x06, 0x00, 0xFF, //   Usage Page (Vendor 0xFF00)
    0x09, 0x01,       //   Usage (rumble: left, right amplitude)
    0x15, 0x00,       //   Logical Minimum (0)
    0x26, 0xFF, 0x00, //   Logical Maximum (255)
    0x75, 0x08,       //   Report Size (8)
    0x95, 0x02,       //   Report Count (2)
    0x91, 0x02,       //   Output (Data, Var, Abs)
    0xC0,             // End Collection
];

/// Neutral report: nothing pressed, hat released, sticks centred.
pub const NEUTRAL: [u8; REPORT_LEN] = [0, 0, 0x08, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];

pub fn hid_report(p: &Pad) -> [u8; REPORT_LEN] {
    let mut r = NEUTRAL;
    r[0..2].copy_from_slice(&p.buttons.to_le_bytes());
    r[3] = p.lt;
    r[4] = p.rt;
    for (i, v) in [p.lx, p.ly, p.rx, p.ry].iter().enumerate() {
        r[5 + 2 * i..7 + 2 * i].copy_from_slice(&v.to_le_bytes());
    }
    r[13] = p.battery.unwrap_or(0);
    r
}

/// Host-provided HID report (bridge CMD_PAD_SET); disables the link feed until the link restarts.
pub static OVERRIDE: Signal<CriticalSectionRawMutex, [u8; REPORT_LEN]> = Signal::new();

pub fn set(report: &[u8]) -> bool {
    if report.len() < REPORT_LEN - 1 {
        return false;
    }
    AUTO.store(false, Ordering::Relaxed);
    let mut r = NEUTRAL;
    let n = report.len().min(REPORT_LEN);
    r[..n].copy_from_slice(&report[..n]);
    OVERRIDE.signal(r);
    true
}

/// Rumble output reports (interrupt OUT or SET_REPORT) -> controller haptics.
pub struct Rumble;

impl embassy_usb::class::hid::RequestHandler for Rumble {
    fn set_report(&mut self, _id: embassy_usb::class::hid::ReportId, data: &[u8]) -> embassy_usb::control::OutResponse {
        if data.len() < OUT_REPORT_LEN {
            return embassy_usb::control::OutResponse::Rejected;
        }
        crate::link::rumble(data[0], data[1]);
        embassy_usb::control::OutResponse::Accepted
    }
}

// ---- per-controller state, fed from the radio link ----

const ANALOG_MAX: u16 = 4095;
const STICK_FULL: i32 = 32000;

#[derive(Clone, Copy, PartialEq)]
pub enum Side {
    Left,
    Right,
}

#[derive(Clone, Copy)]
struct Hand {
    side: Option<Side>,
    /// MX Ink stylus: decode id-20 (tip/side pressure + buttons) instead of Touch notifications.
    stylus: bool,
    buttons: u8,
    touch: u8,
    stick: (i16, i16),
    trigger: u16,
    grip: u16,
    battery: Option<u8>,
    imu: Imu,
    /// Raw touch levels (ntf 7): X / A, Y / B, stick, trigger.
    levels: [u8; 4],
    /// Thumb down on the touchpad sensors chosen in settings (from `levels`, with hysteresis).
    thumb: bool,
    /// When the thumb last left the touchpad sensors (ms since boot), for `touch_hold_10ms`.
    thumb_off_ms: Option<u64>,
    /// Controller status flags (ntf 6): `STATUS_DEAD_BATTERY`, 0x10 standby.
    status: u8,
}

const STATUS_DEAD_BATTERY: u8 = 0x01;

const IDLE: Hand = Hand {
    side: None,
    stylus: false,
    buttons: 0,
    touch: 0,
    stick: (0, 0),
    trigger: 0,
    grip: 0,
    battery: None,
    imu: Imu { accel: [0; 3], gyro: [0; 3], ts: 0 },
    levels: [0; 4],
    thumb: false,
    thumb_off_ms: None,
    status: 0,
};

/// The controller's own touch thresholds (ntf 5 bits 0..3) for X / A, Y / B, stick, trigger, in
/// raw level units. `touch_pct` scales them; the default (60 %) is about the controller's own "near"
/// level, which catches a thumb on the rest between the face buttons.
const TOUCH_LEVEL: [u16; 4] = [25, 20, 45, 100];

/// Whether `side`'s thumb is on the touchpad sensors chosen in settings. Once on, it stays on
/// until the level falls below 3/4 of the threshold, so a thumb at the edge doesn't flicker.
fn thumb_on(levels: [u8; 4], side: Side, was_on: bool) -> bool {
    let s = settings::get();
    let mask = if side == Side::Left { s.touch_left } else { s.touch_right };
    (0..4).any(|i| {
        let on = TOUCH_LEVEL[i] * s.touch_pct as u16 / 100;
        let threshold = if was_on { on * 3 / 4 } else { on };
        mask & 1 << i != 0 && levels[i] as u16 > threshold
    })
}

/// Per link slot (only touched from the radio-side interrupts, which share one priority).
static mut HANDS: [Hand; 5] = [IDLE; 5];

fn hands() -> &'static mut [Hand; 5] {
    unsafe { &mut *core::ptr::addr_of_mut!(HANDS) }
}

/// Detected notification-chunk offset per slot (0 = not yet detected). Quest-3-era devices
/// (MX Ink, Touch Plus) pack chunks right after the 3-byte transport header; legacy Quest 1/2
/// Touch insert a 4-byte log item first (byte 7).
static mut NOTIF_OFF: [u8; 5] = [0; 5];

fn notif_off() -> &'static mut [u8; 5] {
    unsafe { &mut *core::ptr::addr_of_mut!(NOTIF_OFF) }
}

/// True if `buf` parses cleanly as notification chunks and contains an id-1 IMU chunk (>=18 B).
/// Used to tell the two chunk offsets apart: at the wrong offset a length overruns the buffer.
fn chunks_have_imu(mut buf: &[u8]) -> bool {
    let mut found = false;
    while buf.len() >= 2 {
        let id = buf[0] & 0x1F;
        let len = ((buf[0] >> 5) | ((buf[1] & 0x0F) << 3)) as usize;
        if id == 0 && len == 0 {
            break;
        }
        if buf.len() < 2 + len {
            return false; // overrun -> this offset is wrong
        }
        if id == 1 && len >= 18 {
            found = true;
        }
        buf = &buf[2 + len..];
    }
    found
}

/// Notification-chunk offset for `slot`'s uplink payload `p`. Detected once (by finding the id-1
/// IMU chunk) and cached; falls back to the legacy byte 7 until an IMU chunk is seen.
pub fn notif_offset(slot: u8, p: &[u8]) -> usize {
    let i = slot as usize;
    let cached = notif_off()[i];
    if cached != 0 {
        return cached as usize;
    }
    if is_stylus(slot) {
        notif_off()[i] = 3;
        return 3;
    }
    for cand in [3usize, 7] {
        if cand <= p.len() && chunks_have_imu(&p[cand..]) {
            notif_off()[i] = cand as u8;
            return cand;
        }
    }
    7
}

/// Controller type from its join request: bit 16 set = right hand (0x13001101 / 0x13011101).
pub fn link_join(slot: u8, dev_type: u32) {
    let side = if dev_type & 0x1_0000 != 0 { Side::Right } else { Side::Left };
    let stylus = dev_type == 0x2_2301; // MX Ink pulsar type
    hands()[slot as usize] = Hand { side: Some(side), stylus, ..IDLE };
    notif_off()[slot as usize] = 0; // re-detect the chunk offset for the new device
    publish();
}

/// Whether `slot` is an MX Ink stylus (chunks start at payload byte 3, id-20 report).
pub fn is_stylus(slot: u8) -> bool {
    hands()[slot as usize].stylus
}

/// A legacy Quest 1/2 Touch controller (notification offset 7), vs a Quest 3 Touch Plus (offset 3).
/// Settles once the first IMU frame is decoded.
pub fn is_legacy(slot: u8) -> bool {
    notif_off()[slot as usize] == 7
}

pub fn link_drop(slot: u8) {
    hands()[slot as usize] = IDLE;
    notif_off()[slot as usize] = 0;
    if *mouse_slot() == slot {
        *mouse_slot() = 0; // the mouse-driving device left; wait for the next active one
    }
    publish();
}

/// Battery % of the controller in `slot` (for low-battery warnings).
pub fn battery(slot: u8) -> Option<u8> {
    hands()[slot as usize].battery
}

/// Status flags (ntf 6) of the controller in `slot`.
pub fn status(slot: u8) -> u8 {
    hands()[slot as usize].status
}

/// Whether `slot` is the controller whose IMU feeds the DS4 gyro.
fn is_gyro_source(slot: usize) -> bool {
    let want = if settings::get().gyro_left { Side::Left } else { Side::Right };
    match hands()[slot].side {
        Some(s) if s == want => true,
        // Only one controller connected: use it whichever hand it is.
        Some(_) => !hands().iter().any(|h| h.side == Some(want)),
        None => false,
    }
}

// ---- air-mouse (Mouse USB mode) ----

/// Cursor speed: pixels per degree of rotation.
const MOUSE_SENS: f32 = 45.0;
/// Ignore gyro drift below this (deg/s).
const MOUSE_DEADZONE_DPS: f32 = 1.5;
/// Flip if turning right moves the cursor the wrong way / tilting up moves it down.
const MOUSE_INVERT_X: bool = true;
const MOUSE_INVERT_Y: bool = true;
/// Stylus tip pressure (0..4095) that counts as a left click.
const MOUSE_TIP_PRESS: u16 = 250;
/// Controller trigger / grip PULL depth (0..4095, 0 at rest) that counts as a click.
const MOUSE_TRIG_PRESS: u16 = (ANALOG_MAX as u32 * 35 / 100) as u16;
const MOUSE_GRIP_PRESS: u16 = (ANALOG_MAX as u32 * 40 / 100) as u16;
/// Thumbstick deflection (of 32000) past which the controller scrolls, and the wheel rate.
const MOUSE_SCROLL_DEADZONE: i32 = STICK_FULL * 30 / 100;
const MOUSE_SCROLL_RATE: f32 = 12.0; // wheel notches/sec at full deflection
/// Sensor-gyro -> model-frame rows for pitch (row 0) and yaw (row 1), from host calibration
/// (viewer/axis_fix.json = stylus, viewer/axis_fix_controller.json = controller). Only these two
/// rows matter for the cursor.
const STYLUS_FIX: [[f32; 3]; 2] = [
    [0.934452, 0.353183, 0.045403],
    [0.008114, 0.106352, -0.994295],
];
const CONTROLLER_FIX: [[f32; 3]; 2] = [
    [0.849672, 0.520379, 0.085222],
    [0.268009, -0.286988, -0.919679],
];

/// Sub-count cursor / wheel accumulators (dx, dy, wheel) and the last IMU timestamp.
static mut MOUSE_ACC: [f32; 3] = [0.0; 3];
static mut MOUSE_LAST_TS: u32 = 0;
static mut MOUSE_HAS_TS: bool = false;
/// Slot currently driving the mouse: the last controller/stylus that moved or was pressed (0 = none
/// yet). Lets whichever device you pick up take over the cursor and clicks.
static mut MOUSE_SLOT: u8 = 0;

fn mouse_slot() -> &'static mut u8 {
    unsafe { &mut *core::ptr::addr_of_mut!(MOUSE_SLOT) }
}

fn mouse_state() -> (&'static mut [f32; 3], &'static mut u32, &'static mut bool) {
    unsafe {
        (
            &mut *core::ptr::addr_of_mut!(MOUSE_ACC),
            &mut *core::ptr::addr_of_mut!(MOUSE_LAST_TS),
            &mut *core::ptr::addr_of_mut!(MOUSE_HAS_TS),
        )
    }
}

/// Compute and signal a mouse report from `h`'s latest IMU sample and inputs. Called per id-1 sample
/// of the last-active device (`MOUSE_SLOT`) while in Mouse USB mode.
fn emit_mouse(h: &Hand) {
    let (acc, last_ts, has_ts) = mouse_state();

    // dt from the controller timestamp (µs), clamped like the host air mouse.
    let dt = if *has_ts {
        let d = h.imu.ts.wrapping_sub(*last_ts) as f32 / 1_000_000.0;
        if d <= 0.0 || d > 0.1 { 0.004 } else { d }
    } else {
        0.004
    };
    *last_ts = h.imu.ts;
    *has_ts = true;

    // Per-device gyro orientation: model frame = M * sensor gyro (deg/s), row 0 = pitch, row 1 = yaw.
    // The stylus and controllers mount the IMU differently, so a single axis map can't fit all three;
    // these matrices come from the host's calibrate_axes.py (viewer/axis_fix*.json). The left
    // controller's gyro was already rotated into the right frame above, so CONTROLLER_FIX fits both.
    let (lsb, m) = if h.stylus { (12.288f32, &STYLUS_FIX) } else { (8.192f32, &CONTROLLER_FIX) };
    let g = [h.imu.gyro[0] as f32 / lsb, h.imu.gyro[1] as f32 / lsb, h.imu.gyro[2] as f32 / lsb];
    let mut pitch = m[0][0] * g[0] + m[0][1] * g[1] + m[0][2] * g[2];
    let mut yaw = m[1][0] * g[0] + m[1][1] * g[1] + m[1][2] * g[2];
    if yaw.abs() < MOUSE_DEADZONE_DPS { yaw = 0.0; }
    if pitch.abs() < MOUSE_DEADZONE_DPS { pitch = 0.0; }
    acc[0] += yaw * dt * MOUSE_SENS * if MOUSE_INVERT_X { -1.0 } else { 1.0 };
    acc[1] += pitch * dt * MOUSE_SENS * if MOUSE_INVERT_Y { -1.0 } else { 1.0 };

    // Clicks + scroll.
    let b = h.buttons;
    let mut btn = 0u8;
    if h.stylus {
        // id-20 remap: A=0x01, B=0x02, Meta=0x08; h.trigger = tip, h.grip = side pressure.
        if b & 0x01 != 0 || h.trigger > MOUSE_TIP_PRESS { btn |= 0x01; } // left
        if b & 0x02 != 0 { btn |= 0x02; } // right (B)
        if b & 0x08 != 0 { btn |= 0x04; } // middle (Meta)
    } else {
        // controller: h.trigger / h.grip are pull depth (0 at rest); id-4 bits 0 A, 1 B, 2 stick.
        if b & 0x01 != 0 || h.trigger > MOUSE_TRIG_PRESS { btn |= 0x01; } // left
        if b & 0x02 != 0 || h.grip > MOUSE_GRIP_PRESS { btn |= 0x02; } // right
        if b & 0x04 != 0 { btn |= 0x04; } // middle (stick click)
        // thumbstick Y -> wheel (push up = scroll up)
        let sy = h.stick.1 as i32;
        if sy.abs() > MOUSE_SCROLL_DEADZONE {
            acc[2] += (sy as f32 / STICK_FULL as f32) * MOUSE_SCROLL_RATE * dt;
        }
    }

    let take = |v: &mut f32| -> i8 {
        let n = if *v > 127.0 { 127 } else if *v < -127.0 { -127 } else { *v as i32 };
        *v -= n as f32;
        n as i8
    };
    let report = [btn, take(&mut acc[0]) as u8, take(&mut acc[1]) as u8, take(&mut acc[2]) as u8];
    MOUSE.signal(report);
}

/// One notification payload (the entries after the 4-byte log item).
pub fn link_notifications(slot: u8, mut buf: &[u8]) {
    let slot = slot as usize;
    let gyro_source = is_gyro_source(slot);
    let h = &mut hands()[slot];
    let mut changed = false;
    while buf.len() >= 2 {
        let id = buf[0] & 0x1F;
        let len = ((buf[0] >> 5) | ((buf[1] & 0x0F) << 3)) as usize;
        if id == 0 && len == 0 || buf.len() < 2 + len {
            break;
        }
        let d = &buf[2..2 + len];
        let i16_at = |i: usize| i16::from_le_bytes([d[i], d[i + 1]]);
        match id {
            0 if len >= 1 => {
                changed |= h.battery != Some(d[0]);
                h.battery = Some(d[0].min(100));
            }
            // NOTE: the MX Ink stylus has no id-0 battery chunk. Its id-11 chunk is static
            // (e.g. 35 82 00 00 13 ..; unchanged while charging), so it is device info, not battery.
            // The real charge is likely a TL register read (as the Logitech app does) -- TODO.
            1 if len >= 18 => {
                let mut accel = [i16_at(6), i16_at(8), i16_at(10)];
                let mut gyro = [i16_at(12), i16_at(14), i16_at(16)];
                // The left *controller* IMU is a right one rotated; bring it into the right frame.
                // The stylus has side=left too but its own orientation, so don't frame it.
                if h.side == Some(Side::Left) && !h.stylus {
                    accel = left_to_right_frame(accel);
                    gyro = left_to_right_frame(gyro);
                }
                if let Some(side) = h.side {
                    let r = rest(side);
                    r.add(accel, gyro);
                    gyro = [0, 1, 2].map(|i| gyro[i].saturating_sub(r.offset[i]));
                }
                h.imu = Imu { ts: u32::from_le_bytes([d[0], d[1], d[2], d[3]]), accel, gyro };
                let moving = h.imu.gyro.iter().any(|g| (*g as i32).abs() > STILL_GYRO);
                if moving {
                    activity()[slot].moving = true;
                }
                if settings::get().mode == settings::Mode::Mouse {
                    // Whichever device was last moved or pressed drives the cursor and clicks.
                    if moving || active(h) {
                        *mouse_slot() = slot as u8;
                    }
                    if *mouse_slot() == slot as u8 {
                        emit_mouse(h);
                    }
                }
                changed |= gyro_source;
            }
            2 if len >= 4 => {
                h.stick = (i16_at(0), i16_at(2));
                changed = true;
            }
            3 if len >= 3 => {
                let t = d[0] as u16 | ((d[1] as u16 & 0x0F) << 8);
                let g = (d[1] as u16 >> 4) | ((d[2] as u16) << 4);
                h.trigger = ANALOG_MAX - t.min(ANALOG_MAX);
                h.grip = ANALOG_MAX - g.min(ANALOG_MAX);
                changed = true;
            }
            4 if len >= 1 => {
                h.buttons = d[0];
                changed = true;
            }
            20 if len >= 5 => {
                // MX Ink stylus: [0x04][tip 12-bit + side 12-bit packed in 3 B][buttons].
                h.trigger = (d[1] as u16) | (((d[2] & 0x0F) as u16) << 8); // tip pressure -> RT
                h.grip = ((d[2] >> 4) as u16) | ((d[3] as u16) << 4); // side pressure -> LT
                // d[4] bits: 0x01 A click, 0x02 B click, 0x04 Meta, 0x08 A touch, 0x20 B touch,
                // 0x10 side-pressure contact. Map the CLICK bits (touch alone must not fire).
                let raw = d[4];
                let mut b = 0u8;
                if raw & 0x01 != 0 {
                    b |= 0x01; // A click
                }
                if raw & 0x02 != 0 {
                    b |= 0x02; // B click
                }
                if raw & 0x04 != 0 {
                    b |= 0x08; // Meta click
                }
                h.buttons = b;
                // Capacitive touch of A / B (for later touch-to-aim), in h.touch bits 0..1.
                h.touch = (raw & 0x08) >> 3 | (raw & 0x20) >> 4;
                changed = true;
            }
            5 if len >= 1 => h.touch = d[0],
            6 if len >= 1 => h.status = d[0],
            7 if len >= 4 => {
                h.levels = [d[0], d[1], d[2], d[3]];
                if let Some(side) = h.side {
                    let on = thumb_on(h.levels, side, h.thumb);
                    if on != h.thumb {
                        if !on {
                            h.thumb_off_ms = Some(Instant::now().as_millis());
                        }
                        h.thumb = on;
                        changed = true;
                    }
                }
            }
            _ => {}
        }
        buf = &buf[2 + len..];
    }
    if changed {
        publish();
    }
}

// ---- gyro drift ----
//
// The controllers don't remove their gyro's resting offset (0.3–1.7 °/s per axis, different per controller).
// It is measured whenever a controller lies still: two 0.5 s blocks in a row in which no gyro axis spreads more
// than ~2 °/s (a held controller wobbles 1–3 °/s, so holding it never counts), the accelerometer only by its
// noise, and gravity's average doesn't shift between the blocks. Kept per hand in RAM, across rejoins; relearnt
// after power-up (it shifts with temperature anyway). host/dsu.py does the same on the raw serial stream.

const REST_SAMPLES: i32 = 250; // 0.5 s at 500 Hz
const REST_GYRO: i32 = 16; // spread, counts (~2 °/s)
const REST_ACCEL: i32 = 48; // spread, counts (~0.05 g)
const REST_SHIFT: i32 = 10 * REST_SAMPLES; // block sums: gravity moved ~0.01 g
const MAX_OFFSET: i32 = 41 * REST_SAMPLES; // block sums: 5 °/s, anything steadier and larger is a slow turn

#[derive(Clone, Copy)]
struct Rest {
    /// Gyro offset, counts, in the right controller's axes (after `left_to_right_frame`).
    offset: [i16; 3],
    n: i32,
    lo: [i16; 6],
    hi: [i16; 6],
    sum: [i32; 6],
    /// Sums of the last block, if it was still.
    prev: Option<[i32; 6]>,
}

const REST: Rest = Rest { offset: [0; 3], n: 0, lo: [i16::MAX; 6], hi: [i16::MIN; 6], sum: [0; 6], prev: None };

/// Per hand (only touched from the radio-side interrupts, like `HANDS`).
static mut RESTS: [Rest; 2] = [REST; 2];

fn rest(side: Side) -> &'static mut Rest {
    unsafe { &mut (*core::ptr::addr_of_mut!(RESTS))[side as usize] }
}

impl Rest {
    /// One IMU sample; re-measures `offset` when this block and the last were both still.
    fn add(&mut self, accel: [i16; 3], gyro: [i16; 3]) {
        for (i, &v) in accel.iter().chain(gyro.iter()).enumerate() {
            self.lo[i] = self.lo[i].min(v);
            self.hi[i] = self.hi[i].max(v);
            self.sum[i] += v as i32;
        }
        self.n += 1;
        if self.n < REST_SAMPLES {
            return;
        }
        let spread = |i: usize| self.hi[i] as i32 - self.lo[i] as i32;
        let still = (0..3).all(|i| spread(i) < REST_ACCEL)
            && (3..6).all(|i| spread(i) < REST_GYRO && self.sum[i].abs() < MAX_OFFSET);
        if let (true, Some(prev)) = (still, self.prev) {
            if (0..3).all(|i| (self.sum[i] - prev[i]).abs() < REST_SHIFT) {
                for i in 0..3 {
                    // Mean of the two blocks, rounded to the nearest count.
                    let s = self.sum[3 + i] + prev[3 + i];
                    self.offset[i] = ((s + s.signum() * REST_SAMPLES) / (2 * REST_SAMPLES)) as i16;
                }
            }
        }
        *self = Rest { offset: self.offset, prev: if still { Some(self.sum) } else { None }, ..REST };
    }
}

/// The left controller's IMU sits rotated 90° about Z from the right's (measured at rest on a table:
/// left X = right Y, left Y = -right X). Turn its samples into the right controller's axes so one
/// `imu_map` (measured on the right) fits both.
fn left_to_right_frame(v: [i16; 3]) -> [i16; 3] {
    [v[1].saturating_neg(), v[0], v[2]]
}

/// Radial deadzone, rescaled so output starts at 0 at its edge. Flips y to HID (+y down).
fn stick((x, y): (i16, i16), deadzone: i32) -> (i16, i16) {
    let (x, y, dz, full) = (x as i64, -(y as i64), deadzone as i64, STICK_FULL as i64);
    let r = (x * x + y * y).isqrt();
    if r <= dz {
        return (0, 0);
    }
    let scale = |v: i64| (v * 32767 * (r.min(full) - dz) / ((full - dz) * r)) as i16;
    (scale(x), scale(y))
}

fn trigger(raw: u16) -> u8 {
    (raw as u32 * 255 / ANALOG_MAX as u32) as u8
}

/// Combine all hands: left Touch = left half of an Xbox pad, right Touch = right half; or, with
/// only one controller connected and single mode on, that controller as a whole mini pad.
fn build() -> Pad {
    let s = settings::get();
    let deadzone = STICK_FULL * s.deadzone_pct as i32 / 100;
    let grip_on = (ANALOG_MAX as u32 * s.grip_pct as u32 / 100) as u16;
    let mut p = Pad::default();
    let connected = hands().iter().filter(|h| h.side.is_some()).count();
    p.connected = connected as u8;
    for (slot, h) in hands().iter().enumerate() {
        let Some(side) = h.side else { continue };
        let b = h.buttons;
        let (x, y) = stick(h.stick, deadzone);
        if h.stylus {
            // MX Ink: fixed mapping, independent of single/combined mode. Merge triggers with max()
            // so a controller sharing the pad (its trigger resting at 0) can't wipe the pressures,
            // whatever slot order the stylus and controllers rejoin in.
            p.rt = p.rt.max(trigger(h.trigger)); // tip pressure
            p.lt = p.lt.max(trigger(h.grip)); // side pressure
            if b & 0x01 != 0 {
                p.buttons |= BTN_A;
            }
            if b & 0x02 != 0 {
                p.buttons |= BTN_B;
            }
            if b & 0x08 != 0 {
                p.buttons |= BTN_GUIDE;
            }
            continue;
        }
        if connected == 1 && s.single_mode {
            // Mini pad: stick = left stick, face = A / B, trigger = RT, grip = LT, menu = Start.
            for (bit, out) in [(0x01, BTN_A), (0x02, BTN_B), (0x04, BTN_LS), (0x08, BTN_START)] {
                if b & bit != 0 {
                    p.buttons |= out;
                }
            }
            p.rt = p.rt.max(trigger(h.trigger));
            p.lt = p.lt.max(trigger(h.grip));
            p.lx = x;
            p.ly = y;
        } else {
            let (face0, face1, click, menu, bumper) = match side {
                Side::Left => (BTN_X, BTN_Y, BTN_LS, BTN_START, BTN_LB),
                Side::Right => (BTN_A, BTN_B, BTN_RS, BTN_GUIDE, BTN_RB),
            };
            for (bit, out) in [(0x01, face0), (0x02, face1), (0x04, click), (0x08, menu)] {
                if b & bit != 0 {
                    p.buttons |= out;
                }
            }
            if h.grip > grip_on {
                p.buttons |= bumper;
            }
            // One gamepad has one stick per side, but two controllers can share a side. Take the more
            // deflected one so a resting (centered) controller can't zero out the one being used.
            let defl = (x as i32).abs() + (y as i32).abs();
            if side == Side::Left {
                p.lt = p.lt.max(trigger(h.trigger));
                if defl > (p.lx as i32).abs() + (p.ly as i32).abs() {
                    p.lx = x;
                    p.ly = y;
                }
            } else {
                p.rt = p.rt.max(trigger(h.trigger));
                if defl > (p.rx as i32).abs() + (p.ry as i32).abs() {
                    p.rx = x;
                    p.ry = y;
                }
            }
        }
        let hold_ms = s.touch_hold_10ms as u64 * 10;
        let held = h.thumb_off_ms.is_some_and(|t| Instant::now().as_millis() - t < hold_ms);
        if h.thumb || held {
            p.thumbs |= if side == Side::Left { 1 } else { 2 };
        }
        if let Some(bat) = h.battery {
            p.battery = Some(p.battery.map_or(bat, |m| m.min(bat)));
        }
        if is_gyro_source(slot) {
            p.imu = h.imu;
        }
    }
    p
}

fn publish() {
    if AUTO.load(Ordering::Relaxed) {
        PAD.signal(build());
    }
}

// ---- power policy ----

/// Gyro magnitude (per axis, ~0.122 dps/LSB) below which a controller counts as at rest (~5 dps).
const STILL_GYRO: i32 = 40;
/// Frames (2 ms) a controller must be at rest (buttons released) before an armed power-off fires,
/// so the motion of putting it down doesn't wake it straight back up.
const STILL_FRAMES: u32 = 500;
/// An armed power-off fires anyway after this long (30 s).
const ARMED_MAX_FRAMES: u32 = 30 * 500;
const FRAMES_PER_S: u32 = 500;
/// Mode gesture: Oculus / Menu held with the trigger pulled all the way, for this long. It works in
/// every mode, so XInput mode (no serial port for the control panel) can be left without a button.
const MODE_HOLD_S: u32 = 5;
const MODE_TRIGGER: u16 = ANALOG_MAX * 9 / 10;

#[derive(Clone, Copy)]
struct Activity {
    last_buttons: u8,
    hold_since: Option<u32>,
    mode_hold_since: Option<u32>,
    last_active: u32,
    /// Set by any IMU sample above STILL_GYRO since the last policy check.
    moving: bool,
    still_since: u32,
    armed_at: Option<u32>,
    low_batt_warned: bool,
    dead_batt_warned: bool,
}

const NO_ACTIVITY: Activity = Activity {
    last_buttons: 0,
    hold_since: None,
    mode_hold_since: None,
    last_active: 0,
    moving: false,
    still_since: 0,
    armed_at: None,
    low_batt_warned: false,
    dead_batt_warned: false,
};
static mut ACTIVITY: [Activity; 5] = [NO_ACTIVITY; 5];

fn activity() -> &'static mut [Activity; 5] {
    unsafe { &mut *core::ptr::addr_of_mut!(ACTIVITY) }
}

#[derive(PartialEq)]
pub enum PowerAction {
    None,
    /// Power this controller off now.
    OffThis,
    /// Off gesture held: arm every controller (and buzz to confirm).
    ArmAll,
    /// Battery just dropped to the warning level: buzz this controller.
    LowBattery,
    /// This controller reports a dead battery and is shutting down: buzz the others.
    DeadBattery,
    /// Mode gesture held: switch to the next USB mode (and buzz this controller to confirm).
    NextMode,
}

/// Arm a power-off for `slot`: it fires once the controller is put down and still.
pub fn arm_power_off(slot: u8, frame: u32) {
    let a = &mut activity()[slot as usize];
    a.armed_at = Some(frame);
    a.still_since = frame;
}

fn active(h: &Hand) -> bool {
    h.buttons & 0x0F != 0
        || h.touch & 0x0F != 0 // thumb / finger resting on X Y stick trigger
        || h.stick != (0, 0)
        || h.trigger > ANALOG_MAX / 10
        || h.grip > ANALOG_MAX / 10
}

/// Called after each notification batch from `slot` at link frame `frame`.
pub fn power_policy(slot: u8, frame: u32) -> PowerAction {
    let s = settings::get();
    let h = hands()[slot as usize];
    let a = &mut activity()[slot as usize];
    if h.buttons != a.last_buttons || active(&h) {
        a.last_active = frame;
    }
    a.last_buttons = h.buttons;
    if a.moving || h.buttons & 0x0F != 0 {
        a.still_since = frame;
    }
    a.moving = false;
    let menu = h.buttons & 0x08 != 0;
    let mode_gesture = menu && h.trigger >= MODE_TRIGGER;
    if mode_gesture {
        let since = *a.mode_hold_since.get_or_insert(frame);
        if frame.wrapping_sub(since) >= MODE_HOLD_S * FRAMES_PER_S {
            a.mode_hold_since = None;
            return PowerAction::NextMode;
        }
    } else {
        a.mode_hold_since = None;
    }
    if let Some(armed) = a.armed_at {
        let still = frame.wrapping_sub(a.still_since) >= STILL_FRAMES;
        if still || frame.wrapping_sub(armed) >= ARMED_MAX_FRAMES {
            a.armed_at = None;
            return PowerAction::OffThis;
        }
        return PowerAction::None;
    }
    // Power-off gesture: Oculus / Menu held ALONE. Oculus + a face button (bits 0..2: A/X, B/Y,
    // stick) is a pairing-mode entry (Oculus + Y / Oculus + B) -- if that counted, putting one
    // controller into pairing mode would ArmAll and power the idle others off.
    if menu && h.buttons & 0x07 == 0 && !mode_gesture && s.off_hold_s > 0 {
        let since = *a.hold_since.get_or_insert(frame);
        if frame.wrapping_sub(since) >= s.off_hold_s as u32 * FRAMES_PER_S {
            a.hold_since = None;
            return PowerAction::ArmAll;
        }
    } else {
        a.hold_since = None;
    }
    if s.idle_min > 0 && frame.wrapping_sub(a.last_active) >= s.idle_min as u32 * 60 * FRAMES_PER_S {
        a.last_active = frame;
        return PowerAction::OffThis;
    }
    if h.status & STATUS_DEAD_BATTERY != 0 && !a.dead_batt_warned {
        a.dead_batt_warned = true;
        return PowerAction::DeadBattery;
    }
    if let Some(bat) = h.battery {
        if !a.low_batt_warned && s.low_batt_pct > 0 && bat <= s.low_batt_pct {
            a.low_batt_warned = true;
            return PowerAction::LowBattery;
        }
    }
    PowerAction::None
}

/// Reset activity tracking for a newly joined controller.
pub fn power_reset(slot: u8, frame: u32) {
    activity()[slot as usize] = Activity { last_active: frame, still_since: frame, ..NO_ACTIVITY };
}
