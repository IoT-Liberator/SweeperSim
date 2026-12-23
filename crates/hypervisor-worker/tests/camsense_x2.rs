// SPDX-License-Identifier: Apache-2.0
//! The scanner's packets, read the way the public Camsense SDK reads them.

use sweepersim_hypervisor_worker::parts::camsense_x2::CamsenseX2;

const MS: u64 = 1_000_000;

fn checksum(data: &[u8]) -> u16 {
    let sum = data.as_chunks::<2>().0.iter().fold(0u32, |sum, pair| {
        (sum << 1).wrapping_add(u32::from(u16::from_le_bytes(*pair)))
    });
    (((sum & 0x7fff) + (sum >> 15)) & 0x7fff) as u16
}

fn degrees(bytes: &[u8]) -> f64 {
    f64::from(u16::from_le_bytes([bytes[0], bytes[1]]) - 0xa000) / 64.0
}

/// A wall 1 m away, and nothing to be seen behind the scanner.
fn wall(angle: f64) -> Option<u16> {
    (!(90.0..270.0).contains(&angle)).then_some(1000)
}

#[test]
fn it_is_silent_without_supply() {
    let mut part = CamsenseX2::new();
    part.set_power(false);
    assert!(part.advance(500 * MS, wall).is_empty());
}

#[test]
fn a_turn_is_fifty_packets_of_eight_points() {
    let mut part = CamsenseX2::new();
    part.set_power(true);
    // 312 turns a minute: one turn takes 192.3 ms.
    let bytes = part.advance(193 * MS, wall);
    assert_eq!(bytes.len(), 50 * 36);
    for (n, packet) in bytes.chunks(36).enumerate() {
        assert_eq!(packet[..4], [0x55, 0xaa, 0x03, 0x08]);
        assert_eq!(u16::from_le_bytes([packet[4], packet[5]]) / 64, 312);
        let start = degrees(&packet[6..]);
        assert!((start - n as f64 * 7.2).abs() < 0.02, "{n}: {start}");
        assert!((degrees(&packet[32..]) - start - 6.3).abs() < 0.04);
        assert_eq!(
            u16::from_le_bytes([packet[34], packet[35]]),
            checksum(&packet[..34])
        );
    }
    assert_eq!(bytes[8..11], [0xe8, 0x03, 100], "1000 mm, seen");
    let behind = &bytes[25 * 36..];
    assert_eq!(behind[9] & 0x80, 0x80, "no return");
}
