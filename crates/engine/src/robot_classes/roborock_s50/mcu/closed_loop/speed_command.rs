// SPDX-License-Identifier: Apache-2.0
//! The speed request the synthetic controller sends the S50's firmware.
use sweepersim_s50_serial_link::encode;

/// Chassis PublishSpeed requests forward encoder counts per 20 ms, yaw rate
/// in rad/s, and the unasserted optional flag. The caller owns sequence 1..=255.
/// `pitch` is the rim travel per encoder pulse in metres.
pub(super) fn speed_command(seq: u8, v_mps: f32, omega_rad_s: f32, pitch: f64) -> Vec<u8> {
    let counts = (f64::from(v_mps) / pitch / 50.0) as f32;
    let mut payload = [0; 18];
    payload[..6].copy_from_slice(&[0xd0, 2, 0, seq, 0xc0, 12]);
    payload[6..10].copy_from_slice(&counts.to_le_bytes());
    payload[10..14].copy_from_slice(&omega_rad_s.to_le_bytes());
    encode(&payload)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sweepersim_s50_serial_link::{frames, VERSION_REQUEST};

    #[test]
    fn host_frames_match_version_and_speed_layout() {
        assert_eq!(encode(&[0x80, 0]), VERSION_REQUEST);
        for seq in [1, 0xa9, 0xaa, 255] {
            let packet = speed_command(seq, -0.22, 0.6, 0.22 / 262.0);
            let frame = frames(&packet).next().unwrap();
            let mut fields = frame.tlvs();
            let seq_tlv = fields.next().unwrap();
            assert_eq!(seq_tlv.kind, 0xd0);
            assert_eq!(seq_tlv.value, [0, seq]);
            let speed = fields.next().unwrap();
            assert_eq!(speed.kind, 0xc0);
            assert_eq!(speed.value.len(), 12);
            assert_eq!(&speed.value[..4], &(-5.24f32).to_le_bytes());
            assert_eq!(&speed.value[4..8], &0.6f32.to_le_bytes());
            assert_eq!(&speed.value[8..], &[0; 4]);
            assert_eq!(fields.next(), None);
        }
    }
}
