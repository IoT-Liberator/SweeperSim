// SPDX-License-Identifier: Apache-2.0
use sweepersim_s50_serial_link::{
    frames, summarize, version_reply, Decoder, Summary, Tlv7, VERSION_REQUEST,
};

fn packet(tlvs: &[u8]) -> Vec<u8> {
    // Independent bit-by-bit reference, including escaping of the CRC.
    let mut crc = 0u8;
    for &byte in tlvs {
        for bit in 0..8 {
            let feedback = (crc ^ (byte >> bit)) & 1;
            crc = (crc >> 1) ^ (feedback * 0x8c);
        }
    }
    let mut bytes = vec![0xaa, tlvs.len() as u8, 0];
    for &byte in tlvs.iter().chain([crc].iter()) {
        match byte {
            0xa9 => bytes.extend([0xa9, 0]),
            0xaa => bytes.extend([0xa9, 1]),
            _ => bytes.push(byte),
        }
    }
    bytes[2] = (bytes.len() - 3 - tlvs.len()) as u8;
    bytes
}

#[test]
fn request_and_escaped_values() {
    assert_eq!(packet(&[0x80, 0]), VERSION_REQUEST);
    for byte in 0..=255 {
        let wire = packet(&[19, 3, 0xa9, 0xaa, byte]);
        let frame = frames(&wire).next().unwrap();
        let tlv = frame.tlvs().next().unwrap();
        assert_eq!(tlv.kind, 19);
        assert_eq!(tlv.value, [0xa9, 0xaa, byte]);
    }
}

#[test]
fn resync_after_noise_truncation_and_special_logs() {
    let mut rx = vec![0x21, 0xaa, 64, 1, 0x42, 0xaa, 0xaa, 3, 0, 0xf9, 0x81, 0x5e];
    let mut payload = vec![208, 2, 1, 42, 1, 64];
    let value = std::array::from_fn::<_, 64, _>(|i| 0x90 + i as u8);
    payload.extend(value);
    rx.extend(packet(&payload));
    let first = frames(&rx).next().unwrap();
    assert_eq!(first.special(), Some(&[0xf9, 0x81, 0x5e][..]));
    assert_eq!(first.tlvs().count(), 0);
    assert_eq!(version_reply(&rx[..rx.len() - 1]), None);
    assert_eq!(version_reply(&rx), Some(value));
    assert_eq!(frames(&rx).count(), 2);
}

#[test]
fn rejects_bad_crc_bad_escape_and_malformed_tlvs() {
    let mut payload = vec![1, 64];
    payload.extend([0; 64]);
    let mut corrupt = packet(&payload);
    corrupt[5] ^= 1;
    assert_eq!(version_reply(&corrupt), None);
    payload.extend([7, 64, 0]);
    assert_eq!(version_reply(&packet(&payload)), None);
    assert_eq!(version_reply(&packet(&[1, 1, 42])), None);
    assert_eq!(frames(&[0xaa, 2, 1, 0x80, 0xa9, 2]).count(), 0);
    assert_eq!(frames(&[0xaa, 2, 0, 0xfa, 0x55]).count(), 0);
    assert_eq!(frames(&packet(&[7])).count(), 0);
}

#[test]
fn holds_partial_frames_across_chunks_but_resets_at_gaps() {
    let mut decoder = Decoder::default();
    let (a, b) = VERSION_REQUEST.split_at(4);
    let mut send = |chunk: &[u8]| chunk.iter().filter_map(|&v| decoder.push(v)).count();
    assert_eq!(send(a), 0);
    assert_eq!(send(b), 1);
    assert_eq!(send(a), 0);
    decoder.reset();
    assert!(b.iter().all(|&v| decoder.push(v).is_none()));
}

#[test]
fn little_endian_report_with_signed_counter_wrap_in_both_directions() {
    let mut raw = [0; 64];
    for i in 0..10 {
        raw[4 * i..4 * i + 4].copy_from_slice(&(i as f32 - 3.5).to_le_bytes());
    }
    raw[40..44].copy_from_slice(&i32::MAX.to_le_bytes());
    raw[44..48].copy_from_slice(&i32::MIN.to_le_bytes());
    raw[48..52].copy_from_slice(&(-2.5f32).to_le_bytes());
    raw[52..56].copy_from_slice(&[9, 8, 7, 6]);
    raw[56..64].copy_from_slice(&((1u64 << 36) + 99).to_le_bytes());
    let report = Tlv7::decode(&raw).unwrap();
    assert_eq!(report.accel_xyz, [-3.5, -2.5, -1.5]);
    assert_eq!(report.gyro_xyz, [-0.5, 0.5, 1.5]);
    assert_eq!(report.quaternion_xyzw, [2.5, 3.5, 4.5, 5.5]);
    assert_eq!(report.wheels, [i32::MAX, i32::MIN]);
    assert_eq!(report.filtered_mean_counts, -2.5);
    assert_eq!(report.unknown_52, [9, 8, 7, 6]);
    assert_eq!(report.mcu_ms, (1 << 36) + 99);
    assert_eq!(Tlv7::decode(&raw[..63]), None);
    let mut next = report.clone();
    next.wheels.reverse();
    assert_eq!(next.wheel_delta(&report), [1, -1]);
}

#[test]
fn counts_non_monotonic_and_missing_source_ticks() {
    let mut rx = vec![0xaa, 2, 0, 0xf7, 0x5e];
    for tick in [500u64, 520, 560, 560, 20, 40] {
        let mut payload = vec![7, 64];
        payload.extend([0; 56]);
        payload.extend(tick.to_le_bytes());
        rx.extend(packet(&payload));
    }
    assert_eq!(
        summarize(&rx),
        Summary {
            normal_frames: 6,
            special_frames: 1,
            tlv7_reports: 6,
            off_grid_steps: 3
        }
    );
}

#[test]
#[ignore = "requires external SWEEPERSIM_TIMING_ROOT with pilot and validation captures"]
fn private_rx_replay() {
    let root = std::path::PathBuf::from(
        std::env::var_os("SWEEPERSIM_TIMING_ROOT").expect("SWEEPERSIM_TIMING_ROOT"),
    );
    for (run, normal_frames, special_frames, tlv7_reports) in [
        ("pilot", 90_128, 297_259, 49_000),
        ("validation", 59_306, 188_775, 34_317),
    ] {
        let stream = std::fs::read(root.join(run).join("UART2_STM32_to_Linux.bin")).unwrap();
        let summary = summarize(&stream);
        println!("{run} {summary:?}");
        assert_eq!(
            summary,
            Summary {
                normal_frames,
                special_frames,
                tlv7_reports,
                off_grid_steps: 0
            }
        );
    }
}
