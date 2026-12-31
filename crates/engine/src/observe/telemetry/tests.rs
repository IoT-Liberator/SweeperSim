// SPDX-License-Identifier: Apache-2.0
use super::*;

fn word(bytes: &[u8], offset: usize) -> u64 {
    u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap())
}

fn power_row(record: &[u8]) -> (u32, [f32; 18]) {
    assert_eq!(&record[..4], &[5, 0, 76, 0]);
    let flags = u32::from_le_bytes(record[16..20].try_into().unwrap());
    let values = std::array::from_fn(|i| {
        let p = 20 + 4 * i;
        f32::from_le_bytes(record[p..p + 4].try_into().unwrap())
    });
    assert!(values.iter().all(|n| n.is_finite()));
    (flags, values)
}

#[test]
fn qmc_events_use_init_scales_and_both_clocks_across_reset() {
    let circuits = [
        ("right", "0x2c", "100,25,16.66,10"),
        ("left", "0x2d", "51,23,14,9"),
    ]
    .map(|(name, address, gains)| {
        format!(
            "{name} qmc TWI1 {address} supply=DLDO3 seed=1 trim=0,0,0 noise_ut=1,1,1 offset_ut=1 \
             counts_per_ut={gains} self_test_ut=1,1,1 trim_step=0.02 self_test_us=1 min_mv=1"
        )
        .parse()
        .unwrap()
    });
    let a = [0x2d, 1, 2, 0, 128, 255, 255];
    let b = [0x51, 255, 255, 0, 127, 3, 5];
    for enabled in [false, true] {
        let (tx, _rx) = mpsc::sync_channel(4);
        let mut r = Recorder::new(tx, enabled);
        r.qmc_sources(&circuits);
        r.qmc_read(10, 1 << 33, 1, 44, &a);
        r.reset(10);
        r.qmc_read(10, 1 << 34, 1, 45, &b);
        assert_eq!(r.failure, None);
        if !enabled {
            assert_eq!(&r.bytes[..4], &[4, 0, 0, 0]);
            assert_eq!(r.bytes.len(), 16);
            continue;
        }
        assert_eq!(&r.bytes[..4], &[6, 0, 24, 0]);
        assert_eq!(word(&r.bytes, 8), 10);
        assert_eq!(word(&r.bytes, 16), 1 << 33);
        assert_eq!(&r.bytes[24..32], &[1, 2, 0, 128, 255, 255, 44, 0x2d]);
        assert_eq!(f64::from_bits(word(&r.bytes, 32)), 25.);
        assert_eq!(&r.bytes[40..44], &[4, 0, 0, 0]);
        assert_eq!(&r.bytes[56..60], &[7, 0, 24, 0]);
        assert_eq!(word(&r.bytes, 72), 1 << 34);
        assert_eq!(&r.bytes[80..88], &[255, 255, 0, 127, 3, 5, 45, 0x51]);
        assert_eq!(f64::from_bits(word(&r.bytes, 88)), 14.);
        assert_eq!(r.bytes.len(), 96);
    }
}

#[test]
fn board_pairs_actual_ticks_with_power_only_when_requested() {
    for enabled in [false, true] {
        let mut b = crate::McuHalf::default();
        b.chip.boot(&[], 64);
        b.drive(0., 0.);
        b.world
            .physics
            .as_ref()
            .unwrap()
            .send(crate::physics::Request::Record);
        let (tx, rx) = mpsc::sync_channel(4);
        b.recording = Some(Recorder::new(tx, enabled));
        let end = u64::from(HZ) / 4;
        while b.ticks < end {
            b.advance_motion(true);
            b.publish_robot_live();
            b.ticks = b.deadline(end);
        }
        drop(b.recording.take());
        let mut data = Vec::new();
        write_stream(&mut data, rx, enabled).unwrap();
        assert_eq!(&data[..8], if enabled { b"RSimTLM2" } else { b"RSimTLM1" });
        let mut pos = 16;
        for i in 0..15 {
            let expected = (i / 3 * 20 + (i % 3) * 7) * crate::physics::SPAN;
            assert_eq!(data[pos], 1);
            assert_eq!(word(&data, pos + 8), expected);
            pos += 576;
            if enabled {
                let (flags, v) = power_row(&data[pos..]);
                assert_eq!(word(&data, pos + 8), expected);
                assert_eq!(flags & (PACK | SEATED), PACK);
                assert!(v[12] > 0. && v[13] < 0. && (0.0..=1.0).contains(&v[14]));
                pos += 92;
            }
        }
        assert_eq!(data[pos], 255);
        assert_eq!(word(&data, pos + 24), 16);
        assert!(data.ends_with(b"RSimIDX1"));
    }
}

#[test]
fn signed_windings_shunts_and_reset_order_are_preserved() {
    let mut chip = crate::processor::stm32f103::F103::default();
    chip.mcu.init();
    let pinout = crate::robot_classes::roborock_s50::wiring::pinout::Pinout::resolve(
        crate::description::s50(),
    )
    .unwrap();
    let mut feedback = crate::sensors::motors::Feedback::new(crate::description::s50().clone(), 0);
    chip.mcu.periph_write(0x4002_1018, 4, 1 << 6);
    chip.mcu.periph_write(0x4001_180c, 4, 4);
    chip.mcu.periph_write(0x4002_101c, 4, 1 << 3);
    chip.mcu.periph_write(0x4000_0c2c, 4, 99);
    chip.mcu.periph_write(0x4000_0c20, 4, 0x10);
    chip.mcu.periph_write(0x4000_0c38, 4, 50);
    chip.mcu.periph_write(0x4000_0c00, 4, 1);
    let duty = [-0.5, 0.25];
    let load = crate::sensors::motors::Load {
        winding_a: Some([-0.8, 0.3]),
        ..Default::default()
    };
    let drive = crate::sensors::motors::Drive {
        wheels: duty,
        cleaning: crate::robot_classes::roborock_s50::wiring::motors::cleaning(&chip, &pinout),
        fan_powered: true,
    };
    feedback
        .sample(&drive, &load)
        .expect("the S50 senses its motors");
    let (tx, rx) = mpsc::sync_channel(1);
    let mut r = Recorder::new(tx, true);
    r.reset(3);
    r.power(
        3,
        duty,
        &feedback,
        feedback
            .sense
            .map(crate::robot_classes::roborock_s50::wiring::code),
        None,
    );
    r.digital(3, 0);
    drop(r);
    let mut data = Vec::new();
    write_stream(&mut data, rx, true).unwrap();
    assert_eq!(data[16], 4);
    let (flags, v) = power_row(&data[32..]);
    assert_eq!(flags, FEEDBACK | CURRENTS | WINDING);
    assert_eq!(&v[..7], &[-0.5, 0.25, 0.5, 0., 0., -0.8, 0.3]);
    assert_eq!(
        v[7],
        (f64::from(crate::robot_classes::roborock_s50::wiring::code(
            feedback.sense[2]
        )) * 2.64
            / 4096.) as f32
    );
    assert_eq!(v[10], feedback.fan_hz as f32);
    assert!(v[10] > 0. && v[10] < 900.);
    // The shunt sees winding magnitude, while the rail sees PWM draw.
    assert!((v[11] - (0.475 + 0.5 * v[7])).abs() < 0.5 * 2.64 / 4096.);
    assert_eq!(data[124], 3);
}

#[test]
fn dock_contact_pilot_rated_and_gated_input_are_distinct() {
    let mut b = crate::McuHalf::default();
    b.chip.boot(&[], 64);
    b.attach_scene(
        (60, 60, 0.05),
        &".".repeat(3600),
        [1.232, 1.5, std::f64::consts::PI],
        None,
        &crate::dock::fixture([1., 1.5, 0.]),
    )
    .unwrap();
    b.advance_motion(true);
    let feedback = crate::sensors::motors::Feedback::default();
    let (tx, _rx) = mpsc::sync_channel(1);
    let mut r = Recorder::new(tx, true);
    let mut at = |b: &mut crate::McuHalf, ms| {
        let tick = ms * crate::tick::PER_MS;
        b.sample_power(tick, 0.);
        let pos = r.bytes.len();
        let board = b
            .power
            .as_ref()
            .zip(b.world.charging.as_ref())
            .map(|(power, charging)| (power.supply(&b.chip), charging));
        r.power(
            tick,
            [0.; 2],
            &feedback,
            feedback
                .sense
                .map(crate::robot_classes::roborock_s50::wiring::code),
            board,
        );
        power_row(&r.bytes[pos..])
    };
    let (flags, v) = at(&mut b, 149);
    assert_eq!(
        flags & (SEATED | PILOT | DETECTOR | RATED | GATE),
        SEATED | PILOT | DETECTOR
    );
    assert_eq!(&v[15..], &[0., 0., 4.2]);
    let (flags, v) = at(&mut b, 150);
    assert_eq!(
        flags & (SEATED | PILOT | DETECTOR | RATED | GATE),
        SEATED | RATED | DETECTOR
    );
    assert!(v[17] > 4.2 && v[15] == 0.);
    b.chip.mcu.periph_write(0x4002_1018, 4, 1 << 6);
    b.chip.mcu.periph_write(0x4001_1804, 4, 0x4442_4444);
    b.chip.mcu.periph_write(0x4001_1810, 4, 1 << 12);
    let (flags, v) = at(&mut b, 153);
    assert_eq!(
        flags & (SEATED | PILOT | DETECTOR | RATED | GATE),
        SEATED | RATED | GATE
    );
    assert!(v[15] > 4.2 && v[16] > 0.);
}

#[test]
fn captures_keep_actual_ticks_and_index_across_batches() {
    let (tx, rx) = mpsc::sync_channel(4);
    let mut r = Recorder::new(tx, false);
    let p = PhysicsV1 {
        epoch: 7,
        ticks: 200,
        model: 3,
        ..Default::default()
    };
    let t = TruthV1 {
        ticks: 200,
        z: -0.02,
        ..Default::default()
    };
    let l = RobotLiveV1 {
        ticks: 230,
        rays: 359,
        ..Default::default()
    };
    r.sample(&p, &t, &l);
    for i in 0..2000 {
        r.imu(230 + i, [-3, 1, 0], [1, 2, 16384]);
    }
    let tick = u64::from(HZ) * 2 + 5;
    r.digital(tick, 1);
    r.digital(tick, 1);
    r.digital(tick, 3);
    r.reset(tick);
    r.digital(tick, 3);
    drop(r);
    let mut data = Vec::new();
    write_stream(&mut data, rx, false).unwrap();
    assert_eq!(&data[..8], b"RSimTLM1");
    assert_eq!(&data[16..24], &[1, 0, 48, 2, 7, 0, 0, 0]);
    assert_eq!(word(&data, 24), 230);
    assert_eq!(word(&data, 32 + 24), 200);
    assert_eq!(data[32 + 228], 3);
    assert_eq!(f64::from_bits(word(&data, 32 + 232 + 56)), t.z);
    assert_eq!(word(&data, 32 + 560 - 8), 359);
    assert_eq!(&data[608..620], &[253, 255, 1, 0, 0, 0, 1, 0, 2, 0, 0, 64]);
    let i = 592 + 2000 * 28;
    assert_eq!(word(&data, i + 16), (1 << 32) | u64::from(DIGITAL));
    assert_eq!(word(&data, i + 24 + 16), (3 << 32) | 2);
    assert_eq!(data[i + 48], 4);
    assert_eq!(word(&data, i + 64 + 16), (3 << 32) | u64::from(DIGITAL));
    assert_eq!(data[i + 88], 255);
    let index = i + 104;
    assert_eq!(word(&data, index), 230);
    assert_eq!(word(&data, index + 8), 16);
    assert_eq!(word(&data, index + 16), tick);
    assert_eq!(word(&data, index + 24), i as u64);
    assert_eq!(word(&data, index + 32), 2);
    assert_eq!(&data[index + 40..], b"RSimIDX1");
}

#[test]
fn overrun_cannot_seal_a_truncated_stream() {
    let (tx, rx) = mpsc::sync_channel(1);
    let mut r = Recorder::new(tx, false);
    for tick in 0..3000 {
        r.imu(tick, [0; 3], [0; 3]);
    }
    let reader = thread::spawn(move || {
        let mut data = Vec::new();
        let error = write_stream(&mut data, rx, false).unwrap_err();
        assert!(error.to_string().contains("overrun"));
        assert!(data.len() > 16 && !data.ends_with(b"RSimIDX1"));
    });
    drop(r);
    reader.join().unwrap();
}
