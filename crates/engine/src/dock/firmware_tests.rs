// SPDX-License-Identifier: Apache-2.0
use crate::{McuHalf, Options, tick::PER_MS};

fn options(ms: u64) -> Options {
    Options {
        live: true,
        external: false,
        imu: true,
        trace: false,
        trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
        end: ms * PER_MS,
    }
}

/// Keep a single running board while moving the scene under it.
/// This isolates disconnection, reacquisition and the optical path.
#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_reseat_and_sectors() {
    let opts = options(13_000);
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    let mut wire = sweepersim_s50_serial_link::Decoder::default();
    let mut sources = vec![];
    let mut reports = [None; 5];
    for ms in (0..13_000).step_by(20) {
        let (index, x, y, wall) = match ms {
            0..4000 => (0, 0.232, 0., false),
            4000..6000 => (1, 0.60, -0.20, false),
            6000..8000 => (2, 0.60, 0.20, false),
            8000..10000 => (3, 0.60, 0., true),
            _ => (4, 0.232, 0., false),
        };
        if matches!(ms, 0 | 4000 | 6000 | 8000 | 10000) {
            let grid: String = (0..3600)
                .map(|i| if wall && i % 60 == 26 { '#' } else { '.' })
                .collect();
            b.attach_scene(
                (60, 60, 0.05),
                &grid,
                [1. + x, 1.5 + y, std::f64::consts::PI],
                None,
                &super::fixture([1., 1.5, 0.]),
            )
            .unwrap();
        }
        while b.ticks < (ms + 20) * PER_MS {
            b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
        }
        for [tick, channel, byte, _] in b.events.drain(..) {
            if channel != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for field in frame.tlvs() {
                let v = field.value;
                if field.kind == 0x20 && v.len() == 2 && sources.last() != Some(&v[0]) {
                    sources.push(v[0]);
                    eprintln!("t={} ms source={}", tick / PER_MS, v[0]);
                }
                if field.kind == 0x13 && v.len() == 4 {
                    reports[index] = Some([v[0], v[1], v[2]]);
                }
            }
        }
    }
    eprintln!(
        "sources={sources:?} sectors={reports:?} PE12={}",
        b.chip.mcu.gpio_read_output(4, 12)
    );
    assert_eq!(
        reports,
        [[1, 3, 2], [4; 3], [8; 3], [0; 3], [1, 3, 2]].map(Some)
    );
    assert_eq!(sources, [1, 0, 3, 1]);
    assert!(b.chip.mcu.gpio_read_output(4, 12));
}

/// Back away and return on encoder-controlled wheel drive alone.
/// No reposition, contact switch override or pose correction.
#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_drive_off_and_back() {
    let opts = options(14_000);
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.attach_scene(
        (60, 60, 0.05),
        &".".repeat(3600),
        [1.232, 1.5, std::f64::consts::PI],
        None,
        &super::fixture([1., 1.5, 0.]),
    )
    .unwrap();
    let mut wire = sweepersim_s50_serial_link::Decoder::default();
    let mut sources = Vec::new();
    for ms in (0..opts.end / PER_MS).step_by(20) {
        match ms {
            4000 => b.drive(-0.05, 0.),
            6500 => b.drive(0., 0.),
            7500 => b.drive(0.05, 0.),
            _ => {}
        }
        while b.ticks < (ms + 20) * PER_MS {
            b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
        }
        for [tick, channel, byte, _] in b.events.drain(..) {
            if channel != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for field in frame.tlvs() {
                if field.kind != 0x20 || field.value.len() != 2 {
                    continue;
                }
                let value = u16::from_le_bytes(field.value.try_into().unwrap());
                if sources.last() != Some(&value) {
                    sources.push(value);
                    eprintln!("drive {} ms source={value}", tick / PER_MS);
                    // The isolated bench is the host. Stop on the pilot
                    // transition as observed during a Linux return.
                    if value == 3 {
                        b.motion.as_mut().unwrap().command = [0.; 2];
                    }
                }
            }
        }
    }
    eprintln!("drive sources={sources:?}");
    assert_eq!(sources, [1, 0, 3, 1]);
    assert!(b.chip.mcu.gpio_read_output(4, 12));
}

/// Only normal UART speed and status requests. The MCU chooses
/// when to enable charging and programs the controller itself.
#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_dock() {
    for (x, approach) in [(0.232, false), (0.60, false), (0.35, true)] {
        let opts = options(if x == 0.232 { 180_000 } else { 10_000 });
        let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
        b.attach_scene(
            (60, 60, 0.05),
            &".".repeat(3600),
            [1. + x, 1.5, std::f64::consts::PI],
            None,
            &super::fixture([1., 1.5, 0.]),
        )
        .unwrap();
        if approach {
            b.drive(0.05, 0.);
        }
        let mut wire = sweepersim_s50_serial_link::Decoder::default();
        let mut sources = Vec::new();
        let mut pack = None;
        let mut initial_soc = None;
        let mut faults = false;
        let mut ir = [0u8; 3];
        let mut bins = 0;
        for ms in (0..opts.end / PER_MS).step_by(20) {
            if ms == 59_000 || (ms + 1000) * PER_MS == opts.end {
                let msg = b.motion.as_mut().unwrap().message(0x82, &[]);
                b.enqueue(b.ticks, msg);
            }
            while b.ticks < (ms + 20) * PER_MS {
                b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
            }
            for [tick, channel, byte, _] in b.events.drain(..) {
                if channel != 2 {
                    continue;
                }
                let Some(frame) = wire.push(byte as u8) else {
                    continue;
                };
                for field in frame.tlvs() {
                    let v = field.value;
                    if field.kind == 0x20 && v.len() == 2 {
                        let s = u16::from_le_bytes([v[0], v[1]]);
                        if sources.last() != Some(&s) {
                            eprintln!("x={x} t={} ms source={s}", tick / PER_MS);
                            sources.push(s);
                            if approach && s == 3 {
                                b.motion.as_mut().unwrap().command = [0.; 2];
                            }
                        }
                    }
                    if field.kind == 0x13 && v.len() == 4 && tick >= 4000 * PER_MS {
                        for (seen, byte) in ir.iter_mut().zip(v) {
                            *seen |= *byte;
                        }
                        bins += 1;
                    }
                    if field.kind == 8 && v.len() == 10 {
                        faults |= v[5..].iter().any(|&a| a != 0);
                        if x == 0.232 {
                            eprintln!(
                                "seated {} ms mV={} mA={} SOC={}",
                                tick / PER_MS,
                                u16::from_le_bytes([v[0], v[1]]),
                                u16::from_le_bytes([v[2], v[3]]),
                                v[4]
                            );
                        }
                        initial_soc.get_or_insert(v[4]);
                        pack = Some((
                            u16::from_le_bytes([v[0], v[1]]),
                            u16::from_le_bytes([v[2], v[3]]),
                            v[4],
                        ));
                    }
                }
            }
        }
        let (mv, ma, soc) = pack.expect("no pack report");
        eprintln!(
            "x={x} sources={sources:?} mV={mv} mA={ma} soc={soc} faults={faults}"
        );
        eprintln!("L/T/R masks={ir:?} reports={bins}");
        assert!(bins > 0);
        assert_eq!(ir, [1, 3, 2]);
        assert!(b.resets.is_empty() && !faults);
        assert_eq!(initial_soc, Some(85));
        if x == 0.232 {
            assert!(soc > 85);
        }
        if x == 0.60 {
            assert_eq!(sources, [0]);
            assert!(mv < 15700 && ma > 0 && ma < 300);
        } else {
            if approach {
                assert_eq!(sources, [0, 3, 1]);
            } else {
                assert_eq!(sources, [1]);
            }
            assert!(mv > 15700 && ma > 1000);
        }
    }
}
