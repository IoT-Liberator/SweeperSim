// SPDX-License-Identifier: Apache-2.0
//! Exercise the real suspension and scanner link. The test rig acts on
//! mechanics only. The MCU chooses its own debounce and protection.
use crate::session::Removable;
use crate::{
    physics::{Event, Reply, Request, Signal},
    tick::PER_MS,
    McuHalf, Options,
};

fn pins(b: &McuHalf) -> [bool; 4] {
    [(3, 2), (3, 1), (3, 0), (2, 13)].map(|(p, n)| b.chip.mcu.gpio_read_input(p, n))
}

#[test]
fn switch_edges_are_ordered_and_a_held_contact_survives_reset() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.drive(0., 0.);
    b.advance_motion(true);
    assert_eq!(pins(&b), [false, false, true, false]);
    let at = 173;
    b.world.body.as_mut().unwrap().queue([
        Event {
            tick: at + 1,
            signal: Signal::Drop {
                side: 1,
                lifted: true,
            },
        },
        Event {
            tick: at,
            signal: Signal::Cap { pressed: true },
        },
        Event {
            tick: at,
            signal: Signal::Drop {
                side: 0,
                lifted: true,
            },
        },
    ]);
    assert_eq!(b.deadline(PER_MS), at);
    b.ticks = at;
    b.fit(Removable::DustBin, false);
    assert_eq!(pins(&b), [true, false, false, true]);
    assert_eq!(b.deadline(PER_MS), at + 1);
    b.ticks += 1;
    b.advance_motion(true);
    assert_eq!(pins(&b), [true, true, false, true]);
    b.press_cap(1);
    b.chip.boot(&[], 64);
    b.restart_motion();
    assert_eq!(pins(&b), [true, true, false, true]);
    assert_eq!(b.deadline(3 * PER_MS), b.ticks); // physical snapshot is due immediately
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut b.chip,
        &b.pinout,
        b.world.switches.advance(at + 1 + PER_MS),
    );
    assert!(!b.world.switches.pressed && b.world.switches.cap());
    assert!(!b.chip.mcu.gpio_read_input(3, 0));
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut b.chip,
        &b.pinout,
        [b.world.switches.compression(false)],
    );
    assert!(b.chip.mcu.gpio_read_input(3, 0));
    b.press_cap(1);
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut b.chip,
        &b.pinout,
        [b.world.switches.compression(true)],
    );
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut b.chip,
        &b.pinout,
        [b.world.switches.compression(false)],
    );
    assert!(!b.chip.mcu.gpio_read_input(3, 0));
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut b.chip,
        &b.pinout,
        b.world.switches.advance(b.ticks + PER_MS),
    );
    assert!(b.chip.mcu.gpio_read_input(3, 0));
}

#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn real_mcu_switches_and_protection() {
    let run_ticks = 15_000 * PER_MS;
    let opts = Options {
        external: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
    };
    let mut b = McuHalf::load(&opts, crate::description::s50().clone()).unwrap();
    b.drive(0.05, 0.);
    let mut wire = sweepersim_s50_serial_link::Decoder::default();
    let mut changes: [Vec<(u64, u16)>; 4] = Default::default();
    let mut first_brake = [None; 2];
    let mut moving = [false; 2];
    let mut brushing = false;
    let mut inhibited = false;
    let mut levels = pins(&b);
    for ms in 0..run_ticks / PER_MS {
        let rig = |req| {
            assert!(matches!(
                b.world.physics.as_ref().unwrap().send(req),
                Reply::Ok
            ))
        };
        match ms {
            4000 => b.press_cap(5), // shorter than debounce
            4200 => b.fit(Removable::DustBin, false),
            4250 => b.fit(Removable::DustBin, true),
            5000 => rig(Request::Lift([true, false])),
            6000 | 8000 | 13400 => rig(Request::Lift([false; 2])),
            7000 => rig(Request::Lift([false, true])),
            9000 => rig(Request::PressCap(true)),
            9200 => b.press_cap(300),
            9400 => rig(Request::PressCap(false)),
            10000 => b.fit(Removable::DustBin, false),
            10800 => b.fit(Removable::DustBin, true),
            12000 => rig(Request::Lift([true; 2])),
            _ => {}
        }
        if ms >= 4000 && ms % 500 == 0 {
            let cmd = b.motion.as_mut().unwrap().message(0xc3, &[70, 0]);
            b.enqueue(b.ticks, cmd);
        }
        while b.ticks < (ms + 1) * PER_MS {
            b.advance_batch(&opts, (ms + 1) * PER_MS).unwrap();
        }
        if pins(&b) != levels {
            levels = pins(&b);
            eprintln!("{} ms drop L/R, cap and bin GPIO={levels:?}", ms + 1);
        }
        let drive =
            crate::robot_classes::roborock_s50::wiring::motors::read_drive(&b.chip, &b.pinout);
        for (i, start) in [5000, 7000].into_iter().enumerate() {
            if (start - 100..start).contains(&ms) && drive.iter().all(|v| v.abs() > 0.) {
                moving[i] = true;
            }
            if (start..start + 1000).contains(&ms) && b.world.switches.lifted[i] && drive == [0.; 2]
            {
                first_brake[i].get_or_insert(ms + 1);
            }
        }
        // A stopped brush is a guest output. Check TIM4 channel 2 and
        // bridge enable independently of the simulated shunt input.
        let reg = |at| b.chip.mcu.periph_peek(at).unwrap_or_default();
        let main = reg(0x4001_080c) & (1 << 11) != 0
            && reg(0x4000_0800) & 1 != 0
            && reg(0x4000_0820) & (1 << 4) != 0
            && reg(0x4000_0838) != 0;
        brushing |= (11500..12000).contains(&ms) && main;
        // The controller repeats the main request at 12.5 and 13 s.
        if (12600..13400).contains(&ms) {
            assert_eq!(b.world.switches.lifted, [true; 2]);
            assert_ne!(b.motion.as_ref().unwrap().inputs.cliff(), 0);
            assert!(!main, "main bridge re-enabled at {ms} ms");
            inhibited = true;
        }
        for [tick, channel, byte, _] in b.events.drain(..) {
            if channel != 2 {
                continue;
            }
            let Some(frame) = wire.push(byte as u8) else {
                continue;
            };
            for f in frame.tlvs().filter(|f| (0x22..=0x25).contains(&f.kind)) {
                let v = u16::from_le_bytes(f.value.try_into().unwrap());
                let series = &mut changes[usize::from(f.kind - 0x22)];
                if series.last().map(|&(_, old)| old) != Some(v) {
                    series.push((tick / PER_MS, v));
                }
            }
        }
    }
    eprintln!("TLV 22..25={changes:?} moving={moving:?} brake ms={first_brake:?} main running={brushing} inhibited={inhibited}");
    for (index, start, end, value) in [
        (0, 5000, 6000, 1),
        (0, 7000, 8000, 256),
        (0, 12000, 13400, 257),
        (2, 10000, 10800, 1),
        (3, 9000, 9500, 1),
    ] {
        let series = &changes[index];
        assert!(series
            .iter()
            .any(|&(t, v)| (start..end).contains(&t) && v == value));
        assert!(series
            .iter()
            .any(|&(t, v)| (end..end + 1000).contains(&t) && v == 0));
    }
    for i in [2, 3] {
        assert!(changes[i].iter().all(|&(t, v)| t >= 9000 || v == 0));
    }
    assert!(changes[1]
        .iter()
        .any(|&(t, v)| (12000..13400).contains(&t) && v != 0));
    // Either single lift is sufficient even with all cliff sensors clear.
    assert!(changes[1].iter().all(|&(t, v)| t >= 12000 || v == 0));
    // The overlap of the loaded cap and a command is one continuous press.
    assert_eq!(
        changes[3].iter().map(|&(_, v)| v).collect::<Vec<_>>(),
        [0, 1, 0]
    );
    assert_eq!(
        changes[2].iter().map(|&(_, v)| v).collect::<Vec<_>>(),
        [0, 1, 0]
    );
    assert_eq!(moving, [true; 2]);
    assert!(first_brake.iter().all(Option::is_some));
    assert!(brushing && inhibited && b.resets.is_empty());
}
