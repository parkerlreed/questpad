//! Air-mouse USB mode: a standard HID boot mouse whose motion comes from the stylus / controller
//! IMU. The cursor math and click mapping live in `gamepad.rs` (it owns the per-slot input state);
//! this module only holds the USB report format and the writer task feeds it `gamepad::MOUSE`.
//!
//! Report (4 bytes): [buttons (bit0 left, 1 right, 2 middle)][dx i8][dy i8][wheel i8].

pub const VID: u16 = 0x1209;
pub const PID: u16 = 0x5152; // distinct from the gamepad (0x5151) so the OS sees a separate device

pub const REPORT_LEN: usize = 4;
pub const NEUTRAL: [u8; REPORT_LEN] = [0; REPORT_LEN];

#[rustfmt::skip]
pub const REPORT_DESCRIPTOR: &[u8] = &[
    0x05, 0x01,       // Usage Page (Generic Desktop)
    0x09, 0x02,       // Usage (Mouse)
    0xA1, 0x01,       // Collection (Application)
    0x09, 0x01,       //   Usage (Pointer)
    0xA1, 0x00,       //   Collection (Physical)
    0x05, 0x09,       //     Usage Page (Button)
    0x19, 0x01,       //     Usage Minimum (Button 1)
    0x29, 0x03,       //     Usage Maximum (Button 3)
    0x15, 0x00,       //     Logical Minimum (0)
    0x25, 0x01,       //     Logical Maximum (1)
    0x95, 0x03,       //     Report Count (3)
    0x75, 0x01,       //     Report Size (1)
    0x81, 0x02,       //     Input (Data, Variable, Absolute) -- 3 buttons
    0x95, 0x01,       //     Report Count (1)
    0x75, 0x05,       //     Report Size (5)
    0x81, 0x03,       //     Input (Constant) -- padding
    0x05, 0x01,       //     Usage Page (Generic Desktop)
    0x09, 0x30,       //     Usage (X)
    0x09, 0x31,       //     Usage (Y)
    0x09, 0x38,       //     Usage (Wheel)
    0x15, 0x81,       //     Logical Minimum (-127)
    0x25, 0x7F,       //     Logical Maximum (127)
    0x75, 0x08,       //     Report Size (8)
    0x95, 0x03,       //     Report Count (3)
    0x81, 0x06,       //     Input (Data, Variable, Relative) -- X, Y, Wheel
    0xC0,             //   End Collection
    0xC0,             // End Collection
];
