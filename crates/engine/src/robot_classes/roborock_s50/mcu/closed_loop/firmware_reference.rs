// SPDX-License-Identifier: Apache-2.0
use super::*;
#[test]
#[ignore = "requires SWEEPERSIM_FIRMWARE"]
fn off_dock_source_and_pack_first_minute() {
    let opts = crate::Options {
        live: true, external: false, imu: true, trace: false, trace_duty: false,
        image: std::env::var_os("SWEEPERSIM_FIRMWARE").unwrap().into(), ram_kib: 64,
        end: 60_000 * PER_MS,
    };
    let mut b = McuHalf::load(&opts, crate::robot::s50().clone()).unwrap();
    b.drive(0., 0.);
    let mut wire = sweepersim_s50_serial_link::Decoder::default();
    let mut sources = Vec::new();
    let mut packs = Vec::new();
    let mut close = 0;
    for ms in (0..60_000).step_by(20) {
        b.motion.as_mut().unwrap().wall.set(2759);
        if ms == 59_000 {
            let bytes = b.motion.as_mut().unwrap().message(0x82, &[]);
            b.enqueue(b.ticks, bytes);
        }
        while b.ticks < (ms + 20) * PER_MS {
            b.advance_batch(&opts, (ms + 20) * PER_MS).unwrap();
        }
        for [tick, channel, byte, _] in b.events.drain(..) {
            if channel != 2 { continue; }
            let Some(frame) = wire.push(byte as u8) else { continue };
            for field in frame.tlvs() {
                let v = field.value;
                let word = |i| u16::from_le_bytes([v[i], v[i+1]]);
                match field.kind {
                    0x20 => sources.push((tick,word(0))),
                    0x08 => packs.push((tick,word(0),word(2),v[4],v[5..].to_vec())),
                    0x40 if word(0) == 12 => close += 1,
                    _ => {}
                }
            }
        }
    }
    eprintln!("off dock ticks/source={sources:?} ticks/mV/mA/SOC/faults={packs:?} close={close}");
    assert!(!sources.is_empty() && sources.iter().all(|s| s.1 == 0));
    assert!(packs.len() >= 2 && packs.iter().all(|p| p.4 == [0; 5]));
    assert!(close > 2700 && b.resets.is_empty());
}
