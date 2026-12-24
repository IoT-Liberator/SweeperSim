// SPDX-License-Identifier: Apache-2.0
//! Same serial command with two independent interventions. One clamps the
//! physical gearbox, the other opens only its optical return to the MCU.
use crate::{
    physics::{Reply, Request},
    McuHalf, Options, tick::PER_MS,
};
use sweepersim_s50_serial_link::{Decoder, Tlv7};

fn run(locked: bool, target: f32) {
    let opts = Options {
        live: true,
        external: false,
        imu: true,
        trace: false,
        trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
        // Include the complete cumulative protection window for a
        // physical jam. The disconnected control only needs the short window.
        end: if locked { 910_000 * PER_MS } else { 24_000 * PER_MS },
    };
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.drive(target, 0.);
    let side = 1;
    let mut wire = Decoder::default();
    let mut counts = [0; 2];
    let mut initial = None;
    let mut status = Vec::new();
    let mut samples = 0;
    let mut high = 0;
    let mut peak = 0;
    let mut stop = None;
    let mut braked = false;
    let mut limited = false;
    let mut pulses_start = 0;
    let mut last_second = 0;
    for ms in (0..opts.end / PER_MS).step_by(20) {
        if ms == 5000 {
            initial = Some(counts);
            if locked {
                assert!(matches!(
                    b.world.physics.as_ref().unwrap().send(Request::BlockWheel {
                        side,
                        blocked: true
                    }),
                    Reply::Ok
                ));
            } else {
                b.motion.as_mut().unwrap().unplug_encoder[side] = true;
            }
        }
        let end = (ms + 20) * PER_MS;
        while b.ticks < end {
            b.advance_batch(&opts, end).unwrap();
        }
        let raw = b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(2, 2).unwrap();
        let ma = u32::from(raw) * 1320 / 4096;
        let duty = crate::s50_wiring::motors::read_drive(&b.chip, &b.pinout);
        if ms >= 5000 {
            samples += 1;
            high += u32::from(ma >= 780);
            peak = peak.max(ma);
            limited |= peak >= 801 && (duty[side] - 0.24).abs() < 0.001;
        }
        if ms == 6000 {
            pulses_start = b.motion.as_ref().unwrap().pulses[side];
        }
        if !locked && ms == 23_000 {
            let Reply::Snapshot(s) = b.world.physics.as_ref().unwrap().send(Request::Snapshot) else {
                unreachable!()
            };
            last_second = s.pulses[side];
        }
        for [tick, ch, byte, _] in b.events.drain(..) {
            if ch != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for f in frame.tlvs() {
                match f.kind {
                    7 => counts = Tlv7::decode(f.value).unwrap().wheels,
                    0x51 => {
                        let flags = [f.value[6], f.value[7]];
                        if matches!(flags[side], 0x04 | 0x10) {
                            stop.get_or_insert((tick / PER_MS, flags[side]));
                        }
                        if status.last().map(|&(_, old)| old) != Some(flags) {
                            status.push((tick / PER_MS, flags));
                        }
                    }
                    _ => {}
                }
            }
        }
        if stop.is_some() && duty == [0.; 2] {
            braked = true;
            break;
        }
        if ms % 60_000 == 0 || (5000..5500).contains(&ms) && ms % 100 == 0 {
            eprintln!("locked={locked} target={target} t={ms} duty={duty:.3?} right_mA={ma} counts={counts:?} flags={:?}",status.last());
        }
    }
    let initial = initial.unwrap();
    let rises = b.motion.as_ref().unwrap().pulses[side] - pulses_start;
    let Reply::Snapshot(s) = b.world.physics.as_ref().unwrap().send(Request::Snapshot) else {
        unreachable!()
    };
    eprintln!("locked={locked} target={target} counts={initial:?}->{counts:?} physical={:?} delivered_after_settling={rises} rim={:?} peak_mA={peak} over={high}/{samples} limited={limited} stop={stop:?} braked={braked} changes={} first={:?}",s.pulses, s.wheels,status.len(),&status[..status.len().min(12)]);
    assert!(b.resets.is_empty());
    assert!(initial[side] > 0 && counts[side].abs_diff(initial[side]) < 10);
    assert_eq!(rises, 0);
    if locked {
        assert!(status.iter().any(|&(_, s)| s[side] == 8));
        assert!(limited && braked);
        assert!(s.wheels[side].abs() < 0.001);
    } else {
        // The regulator can slow the motor in response to missing
        // feedback. Require actual rotation through the final second.
        assert!(last_second > pulses_start + 1000);
        assert!(s.pulses[side] > last_second && s.wheels[side] > 0.);
        assert!(peak < 780 && high == 0);
        assert!(status.iter().all(|&(_, s)| s == [0; 2]));
    }
}

#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_blocked_wheel() {
    run(true, 0.2);
}

#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_disconnected_encoder() {
    run(false, 0.2);
}

/// A horizontal, frictionless contact transmits normal force but no
/// traction. There is no wheel lift or obstacle input to trigger a stop.
#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_no_translation_with_spinning_tyres() {
    let opts = Options {
        live: true,
        external: false,
        imu: true,
        trace: false,
        trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
        end: 24_000 * PER_MS,
    };
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.drive(0.20, 0.);
    assert!(matches!(
        b.world.physics.as_ref().unwrap().send(Request::NoTraction),
        Reply::Ok
    ));
    let mut wire = Decoder::default();
    let mut counts = [0; 2];
    let mut reports = 0;
    let mut peak_ma = 0;
    for ms in (0..opts.end / PER_MS).step_by(20) {
        while b.ticks < (ms + 20) * PER_MS {
            b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
        }
        let raw = b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(2, 2).unwrap();
        peak_ma = peak_ma.max(u32::from(raw) * 1320 / 4096);
        for [_, ch, byte, _] in b.events.drain(..) {
            if ch != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for f in frame.tlvs() {
                match f.kind {
                    7 => counts = Tlv7::decode(f.value).unwrap().wheels,
                    0x51 => {
                        assert_eq!(f.value[6..8], [0; 2]);
                        reports += 1;
                    }
                    0x21..=0x23 => assert_eq!(f.value, [0; 2]),
                    _ => {}
                }
            }
        }
    }
    let Reply::Snapshot(s) = b.world.physics.as_ref().unwrap().send(Request::Snapshot) else {
        unreachable!()
    };
    let distance = s.pose[0].hypot(s.pose[1]);
    eprintln!("no traction: travel_m={distance:.6} counts={counts:?} physical={:?} rim={:?} peak_mA={peak_ma} wheel_reports={reports}",s.pulses,s.wheels);
    assert!(distance < 0.01 && counts.iter().all(|&n| n > 1000));
    assert!(s.wheels.iter().all(|v| *v > 0.) && reports > 0 && b.resets.is_empty());
    assert_eq!(s.pulses, b.motion.as_ref().unwrap().pulses);
}
