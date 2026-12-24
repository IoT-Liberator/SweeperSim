// SPDX-License-Identifier: Apache-2.0
//! What the demo AP and the demo MCU say to each other, in the S50 frame
//! format. These messages belong to the demo firmware: they are not the
//! vendor's device protocol.

use sweepersim_s50_serial_link::{encode, Frame};

/// Report of the demo MCU: two bytes, the panel keys (bit 0 Start) and the
/// bumper switches (bit 0 left, bit 1 right), set while pressed. Sent when
/// either changes.
pub const PANEL: u8 = 0xee;

/// A velocity request: forward in m/s, turn rate in rad/s, left positive.
pub fn velocity(linear: f32, angular: f32) -> Vec<u8> {
    let mut data = [0; 18];
    data[..6].copy_from_slice(&[0xd0, 2, 0, 1, 0xc0, 12]);
    data[6..10].copy_from_slice(&linear.to_le_bytes());
    data[10..14].copy_from_slice(&angular.to_le_bytes());
    encode(&data)
}

/// Whether the frame answers the version request: the demo node's presence
/// marker, or a version value from MCU firmware.
pub fn acknowledges(frame: &Frame) -> bool {
    frame.tlvs().any(|field| {
        (field.kind == 0xed && field.value == [1]) || (field.kind == 1 && field.value.len() == 64)
    })
}

pub fn panel(frame: &Frame) -> Option<(u8, u8)> {
    frame
        .tlvs()
        .find_map(|field| match (field.kind, field.value) {
            (PANEL, &[keys, bumpers]) => Some((keys, bumpers)),
            _ => None,
        })
}
