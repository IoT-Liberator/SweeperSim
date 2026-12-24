// SPDX-License-Identifier: Apache-2.0
//! Integrated flat-floor control for the switches, motor protection and pack.
//! Only the MCU drives the bridges. All reports come from its USART2 wire.
use crate::{McuHalf, Options, tick::PER_MS};
use sweepersim_s50_serial_link::{Decoder, Tlv7};

#[test]
#[ignore = "30 virtual minutes with the private image at SWEEPERSIM_FIRMWARE"]
fn flat_cleaning_for_thirty_minutes() {
    // Include startup and brush ramp before counting 30 minutes at work.
    const CHECKPOINT: u64 = 5 * 60_000;
    const CLEAN_REPORTS: u32 = 30 * 60_000 / 20;
    let opts = Options {
        live: true,
        external: false,
        imu: true,
        trace: false,
        trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(),
        ram_kib: 64,
        end: 1_810_000 * PER_MS,
    };
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.drive(0.05, 0.);
    let mut wire = Decoder::default();
    let mut reports = [0u32; 256];
    let (mut close, mut driven) = (0, 0);
    let mut wheels = [0; 2];
    let mut previous = [0; 2];
    let mut pack = None;
    for ms in (0..opts.end / PER_MS).step_by(20) {
        // Same empty plane, 12 mm wall return and workload as the 1,210 s test.
        b.motion.as_mut().unwrap().wall.set(2759);
        if ms >= 4000 && ms % 500 == 0 {
            for (kind, percent) in [(0xc1, 60), (0xc3, 70), (0xc4, 83)] {
                let bytes = b.motion.as_mut().unwrap().message(kind, &[percent, 0]);
                b.enqueue(b.ticks, bytes);
            }
        }
        // The source and pack are otherwise sparse. Request actual MCU state
        // just before each milestone, independently of previous replies.
        if (ms + 1000) % CHECKPOINT == 0 {
            let bytes = b.motion.as_mut().unwrap().message(0x82, &[]);
            b.enqueue(b.ticks, bytes);
        }
        let end = (ms + 20) * PER_MS;
        while b.ticks < end {
            b.advance_batch(&opts, end).unwrap();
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
                reports[usize::from(field.kind)] += 1;
                match field.kind {
                    0x07 => wheels = Tlv7::decode(v).unwrap().wheels,
                    0x08 => {
                        assert_eq!(&v[5..], [0; 5], "pack faults at tick {tick}");
                        let word = |i| u16::from_le_bytes([v[i], v[i + 1]]);
                        pack = Some((word(0), word(2), v[4]));
                    }
                    // Source, bumper, both wheel drops, cliffs, bin and cap.
                    0x20..=0x25 => assert_eq!(v, [0; 2], "TLV {:02x} at tick {tick}", field.kind),
                    0x40 if v == [12, 0] => close += 1,
                    0x51 => assert_eq!(&v[6..8], [0; 2], "wheel status at tick {tick}"),
                    0x50 | 0x52 | 0x53 => {
                        assert_eq!(v[4], 0, "motor {:02x} at tick {tick}", field.kind);
                        if field.kind == 0x52 && v[5] != 0 && v[2..4] != [0, 0] {
                            let gpio = b.chip.mcu.sys().p.gpio.borrow();
                            if gpio.analog_pin_value(2, 0) > Some(0)
                                && gpio.analog_pin_value(0, 3) > Some(0)
                            {
                                driven += 1;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        if (ms + 20) % CHECKPOINT == 0 || end == opts.end {
            eprintln!(
                "flat {}s motion={} wheels={wheels:?} pack(mV,mA,SOC)={pack:?} pack_reports={} \
                 tlv20..25={:?} motors50..53={:?} close={close} driven={driven} resets={:?}",
                end / (1000 * PER_MS),
                reports[7],
                reports[8],
                &reports[0x20..=0x25],
                &reports[0x50..=0x53],
                b.resets
            );
            assert!(wheels[0] > previous[0] && wheels[1] > previous[1]);
            previous = wheels;
        }
    }
    assert_eq!(b.ticks, opts.end);
    assert!(b.resets.is_empty());
    assert!(reports[0x20..=0x25].iter().all(|&n| n > 0));
    assert!(reports[0x50..=0x53].iter().all(|&n| n > 0));
    assert!(reports[8] >= 7 && reports[0x20] >= 7); // startup and six refreshes
    for n in [reports[7], reports[0x51], close, driven] {
        assert!(n >= CLEAN_REPORTS, "fewer than 30 minutes of reports: {n}");
    }
}
