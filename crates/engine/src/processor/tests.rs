// SPDX-License-Identifier: Apache-2.0
use super::{stm32f103::F103, Circuit, Happened, PointKind, Processor, ResetCause, Value};
use crate::tick::PER_MS;

/// Our own F103 image: enable USART2 and PB0, then for every received byte
/// echo it and toggle PB0.
fn guest() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x480cu16, 0x490d, 0x6001, // RCC_APB1ENR = USART2EN
        0x480d, 0x2108, 0x6001, // RCC_APB2ENR = IOPBEN
        0x480c, 0x2102, 0x6001, // GPIOB_CRL = PB0 push-pull output
        0x4d0c, // r5 = GPIOB_ODR
        0x480c, 0x2107, 0x6081, 0x490c, 0x60c1, // USART2 BRR, then UE|TE|RE
        0x2300, // r3 = 0
        0x6801, 0x0689, 0xd5fc, // wait for RXNE
        0x6841, 0x6041, // echo
        0x2201, 0x4053, 0x602b, // toggle PB0
        0xe7f6, 0xbf00,
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_101cu32, 1 << 17, 0x4002_1018, 0x4001_0c00, 0x4001_0c0c, 0x4000_4400, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image
}

/// Run `ticks` on from `now` in slices, as a board does.
fn run(chip: &mut dyn Processor, now: &mut u64, ticks: u64, out: &mut Vec<Happened>) {
    let end = *now + ticks;
    while *now < end {
        chip.begin(end.min(*now + 128)).unwrap();
        *now = chip.finish(out).unwrap();
    }
}

fn any_chip_echoes_and_toggles(chip: &mut dyn Processor, port: &str, pin: &str) {
    let port = chip.point(port, PointKind::Serial).unwrap();
    let pin = chip.point(pin, PointKind::Pin).unwrap();
    let mut out = Vec::new();
    for round in 0..2 {
        let mut now = chip.now();
        assert_eq!(now == 0, round == 0);
        run(chip, &mut now, PER_MS, &mut out);
        assert_eq!(chip.get(port), Value::Level(true));
        for (i, byte) in [0x41, 0x7a, 0x00].into_iter().enumerate() {
            assert!(chip.send(port, byte).unwrap());
            out.clear();
            run(chip, &mut now, PER_MS, &mut out);
            let echoed: Vec<u8> = out.iter()
                .filter_map(|h| match h {
                    Happened::Byte { port: from, byte, .. } if *from == port => Some(*byte),
                    _ => None,
                })
                .collect();
            assert_eq!(echoed, [byte]);
            assert_eq!(chip.get(pin), Value::Level(i % 2 == 0));
        }
        // After its reset the chip starts the same program over.
        chip.reset(ResetCause::Software).unwrap();
        assert_eq!(chip.get(port), Value::Level(false));
        assert!(!chip.send(port, 1).unwrap());
    }
}

#[test]
fn the_f103_echoes_and_toggles() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    any_chip_echoes_and_toggles(&mut chip, "USART2", "PB0");
    assert_eq!(chip.registers().len(), 20);
    assert_eq!(&*chip.read(0x0800_0000, 4).unwrap(), 0x2001_0000u32.to_le_bytes());
    assert!(chip.read(0x1000_0000, 4).is_err());
}

#[test]
fn a_charge_limit_is_a_point() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    chip.attach(Circuit::Charger { bus: 1, address: 0x6a });
    let [current, voltage] =
        ["charger.charge_current", "charger.charge_voltage"].map(|name| chip.point(name, PointKind::Circuit).unwrap());
    assert_eq!(chip.get(current), Value::Number(0.));
    // As firmware does it: the two set points, in one I²C1 write.
    let mcu = &chip.mcu;
    for (register, bit) in [(0x4002_1018, 6), (0x4002_101c, 21)] {
        mcu.periph_write(register, 4, mcu.periph_read(register, 4) | (1 << bit));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 8));
    mcu.periph_read(0x4000_5414, 4);
    mcu.periph_write(0x4000_5410, 4, 0x6a << 1);
    mcu.periph_read(0x4000_5414, 4);
    mcu.periph_read(0x4000_5418, 4);
    for byte in [10].into_iter().chain(1472_u16.to_le_bytes()).chain(16480_u16.to_le_bytes()) {
        mcu.periph_write(0x4000_5410, 4, u32::from(byte));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 9));
    assert_eq!(chip.get(current), Value::Number(1.472));
    assert_eq!(chip.get(voltage), Value::Number(16.48));
    // The charger runs from the pack: a reset of the chip leaves it programmed.
    chip.reset(ResetCause::Software).unwrap();
    chip.attach(Circuit::Charger { bus: 1, address: 0x6a });
    assert_eq!(chip.get(current), Value::Number(1.472));
}

#[test]
fn a_slice_behind_the_chips_time_runs_nothing_and_it_stops_at_or_past_the_mark() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    let mut out = Vec::new();
    chip.begin(1000).unwrap();
    let stopped = chip.finish(&mut out).unwrap();
    assert!(stopped >= 1000);
    for mark in [stopped, 100] {
        assert!(chip.begin(mark).unwrap() <= chip.now());
        assert_eq!(chip.finish(&mut out).unwrap(), stopped);
    }
    assert_eq!((chip.now(), out.len()), (stopped, 0));
}

#[test]
fn open_takes_away_what_the_board_put_there() {
    let mut chip = F103::default();
    chip.boot(&guest(), 64);
    let pin = chip.point("PB5", PointKind::Pin).unwrap();
    for value in [Value::Level(true), Value::Share(0.5), Value::Level(true)] {
        chip.set(pin, value);
        assert_eq!(chip.get(pin), value);
    }
    chip.set(pin, Value::Open);
    // Floating, never written: low.
    assert_eq!(chip.get(pin), Value::Level(false));
    assert!(!chip.mcu.gpio_read_output(1, 5));
}

#[test]
fn a_fault_keeps_its_time() {
    // The reset vector leads to an undefined instruction.
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    image.extend([0xbf00u16, 0xbf00, 0xffff, 0xffff].into_iter().flat_map(u16::to_le_bytes));
    let mut chip = F103::default();
    chip.boot(&image, 64);
    chip.begin(128).unwrap();
    let why = chip.finish(&mut Vec::new()).unwrap_err();
    assert!(why.starts_with("CPU fault"), "{why}");
    assert!(chip.now() > 0 && chip.now() < 128, "{}", chip.now());
}

#[test]
fn a_reset_the_program_asks_for_leaves_the_slice() {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    // AIRCR = VECTKEY | SYSRESETREQ, then wait.
    for op in [0x4802u16, 0x4903, 0x6001, 0xe7fe, 0xbf00, 0xbf00] {
        image.extend(op.to_le_bytes());
    }
    for word in [0xe000_ed0cu32, 0x05fa_0004] {
        image.extend(word.to_le_bytes());
    }
    let mut chip = F103::default();
    chip.boot(&image, 64);
    chip.begin(128).unwrap();
    let mut out = Vec::new();
    chip.finish(&mut out).unwrap();
    assert_eq!(out, [Happened::Reset { cause: ResetCause::Software }]);
}

#[test]
fn places_that_cannot_be_are_refused_when_looked_up() {
    let chip = F103::default();
    for (name, kind, why) in [
        ("PB5/TIM2_CH1", PointKind::PwmPin, "TIM2_CH1 does not reach PB5"),
        ("PE0", PointKind::Analog, "PE0 has no ADC input"),
        ("USART2", PointKind::Pin, "\"USART2\" is not a place for it"),
        ("GPIO4_D6", PointKind::Pin, "\"GPIO4_D6\" is not a place for it"),
    ] {
        assert_eq!(chip.point(name, kind).unwrap_err(), why);
    }
}
