// SPDX-License-Identifier: MIT OR Apache-2.0
//! The board text: wiring mistakes are refused, and points reach their parts.

use sweepersim_chip_rockchip_rk3308::Rk3308;
use sweepersim_hypervisor_worker::wiring::Wiring;
use sweepersim_worker_link::proto::Value;

fn refused(lines: &[&str]) -> String {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    let (last, before) = lines.split_last().unwrap();
    for line in before {
        wiring.add(&mut chip, line).unwrap();
    }
    wiring.add(&mut chip, last).unwrap_err().to_string()
}

#[test]
fn mistakes_name_what_is_wrong() {
    for (lines, what) in [
        (&["a vl6180 I2C9 0x29"][..], "I2C9"),
        (&["a vl6180 I2C1 0x99"], "0x99"),
        (&["a pulses GPIO4_E2"], "GPIO4_E2"),
        (&["a reflective SARADC_IN0 dark=0.2"], "emitter="),
        (
            &["a reflective SARADC_IN0 emitter=GPIO2_B4 active=down dark=0.2"],
            "active=down",
        ),
        (
            &["a vl6180 I2C1 0x29", "a vl6180 I2C1 0x2a"],
            "two parts called a",
        ),
        (&["a vl6180 I2C1 0x29", "b vl6180 I2C1 0x29"], "I2C1 0x29"),
        (&["a pulses GPIO4_B2", "b pulses GPIO4_B2"], "GPIO4_B2"),
        (&["a hym8563 I2C1 0x51 int=GPIO4_A6"], "set="),
        (&["a hym8563 I2C1 0x51 int=GPIO4_A6 set=noon"], "noon"),
    ] {
        let why = refused(lines);
        assert!(why.contains(what), "{lines:?}: {why}");
    }
}

#[test]
fn a_point_takes_only_its_kind() {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    wiring
        .add(&mut chip, "imu icm43600 I2C2 0x69 int=GPIO4_D0")
        .unwrap();
    let accel = wiring.point("imu.accel").unwrap();
    assert!(wiring
        .set(&mut chip, accel, &Value::Numbers(vec![0.0, 0.0, 9.8]))
        .is_ok());
    for wrong in [Value::Numbers(vec![9.8]), Value::Share(0.5)] {
        assert!(wiring.set(&mut chip, accel, &wrong).is_err());
    }
    assert!(wiring.point("imu.range").is_err());
    let pad = wiring.point("GPIO0_A6").unwrap();
    assert_eq!(wiring.point("GPIO0_A6").unwrap(), pad);
    assert!(wiring.set(&mut chip, pad, &Value::Level(false)).is_ok());
}

const I2C1: u64 = 0xff05_0000;
const GPIO4_PADS: u64 = 0xff26_0050;
const S: u64 = 1_000_000_000;

fn set(chip: &mut Rk3308, offset: u64, value: u32) {
    assert!(chip.write(I2C1 + offset, 4, value));
}

/// Run until the controller reports `pending`, and clear it.
fn finish(chip: &mut Rk3308, pending: u32) {
    set(chip, 0x18, pending);
    while !chip.irq(12) {
        let next = chip.next_event().unwrap();
        chip.advance(next);
    }
    set(chip, 0x1c, pending);
}

/// One message: START, the bytes of `send`, then `receive` bytes, STOP.
fn transfer(chip: &mut Rk3308, send: &[u8], receive: u32) -> Vec<u8> {
    let mode = if receive > 0 { 1 << 1 } else { 0 };
    if receive > 0 {
        // The controller sends the address and the register itself.
        set(chip, 0x08, 0x0100_0000 | 0xa2);
        set(chip, 0x0c, 0x0100_0000 | u32::from(send[0]));
    }
    set(chip, 0x00, 1 | mode | 1 << 3);
    finish(chip, 1 << 4);
    set(chip, 0x00, 1 | mode);
    if receive > 0 {
        set(chip, 0x14, receive);
        finish(chip, 1 << 3);
    } else {
        let bytes: Vec<u8> = [0xa2].iter().chain(send).copied().collect();
        for (n, four) in bytes.chunks(4).enumerate() {
            let mut word = [0; 4];
            word[..four.len()].copy_from_slice(four);
            set(chip, 0x100 + 4 * n as u64, u32::from_le_bytes(word));
        }
        set(chip, 0x10, bytes.len() as u32);
        finish(chip, 1 << 2);
    }
    set(chip, 0x00, 1 | 1 << 4);
    finish(chip, 1 << 5);
    (0..receive)
        .map(|n| {
            let word = chip.read(I2C1 + 0x200 + u64::from(n & !3), 4).unwrap();
            word.to_le_bytes()[n as usize % 4]
        })
        .collect()
}

#[test]
fn a_clock_tells_the_time_and_wakes_through_its_pad() {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    wiring
        .add(
            &mut chip,
            "clock hym8563 I2C1 0x51 int=GPIO4_A6 set=2026-01-01T12:00:00",
        )
        .unwrap();
    let high = |chip: &mut Rk3308| chip.read(GPIO4_PADS, 4).unwrap() & 1 << 6 != 0;
    chip.advance(2 * S);
    assert_eq!(transfer(&mut chip, &[0x02], 7), [2, 0, 0x12, 1, 4, 1, 0x26]);
    // An alarm at minute 1, let through to the pin.
    transfer(&mut chip, &[0x09, 0x01, 0x80, 0x80, 0x80], 0);
    transfer(&mut chip, &[0x01, 0x02], 0);
    assert!(high(&mut chip), "released, the board pulls it up");
    while high(&mut chip) {
        let next = chip.next_event().expect("the alarm is due");
        chip.advance(next);
    }
    assert_eq!(chip.next_event(), None);
    assert_eq!(transfer(&mut chip, &[0x02], 2), [0, 1]);
    transfer(&mut chip, &[0x01, 0x02], 0);
    assert!(high(&mut chip));
}

#[test]
fn a_floor_sensor_is_lit_at_the_pad_level_its_line_says() {
    const GPIO2: u64 = 0xff24_0000;
    const SARADC: u64 = 0xff1e_0000;
    for (active, lit_while_high) in [("active=high", true), ("active=low", false)] {
        let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
        let line = format!("a reflective SARADC_IN3 emitter=GPIO2_B4 {active} dark=0.2");
        wiring.add(&mut chip, &line).unwrap();
        let reflection = wiring.point("a.reflection").unwrap();
        wiring
            .set(&mut chip, reflection, &Value::Numbers(vec![1.4]))
            .unwrap();
        // The pad is an output, low and then high.
        assert!(chip.write(GPIO2 + 0x04, 4, 1 << 12));
        let read = [(0, 1), (1 << 12, 2)].map(|(level, millisecond)| {
            assert!(chip.write(GPIO2, 4, level));
            assert!(chip.write(SARADC + 0x08, 4, 0));
            assert!(chip.write(SARADC + 0x08, 4, 0x28 | 3));
            chip.advance(millisecond * 1_000_000);
            chip.read(SARADC, 4).unwrap()
        });
        assert_eq!(read[1] > read[0], lit_while_high, "{active}: {read:?}");
        assert_ne!(read[0], read[1], "{active}");
    }
}

#[test]
fn the_inertial_chips_latency_is_read_and_not_set() {
    let (mut chip, mut wiring) = (Rk3308::new(), Wiring::default());
    wiring
        .add(&mut chip, "imu icm43600 I2C2 0x69 int=GPIO4_D0")
        .unwrap();
    let latency = wiring.point("imu.latency").unwrap();
    let filter = 1.0 / (std::f64::consts::TAU * 180.0);
    assert_eq!(
        wiring.get(&chip, latency).unwrap(),
        Value::Numbers(vec![filter, 0.0])
    );
    let none = Value::Numbers(vec![0.0, 0.0]);
    assert!(wiring.set(&mut chip, latency, &none).is_err());
}
