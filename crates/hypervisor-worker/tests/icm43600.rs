// SPDX-License-Identifier: Apache-2.0
//! The ICM-43600 through its registers, in the order InvenSense's Linux driver
//! for it uses them.

use sweepersim_chip_rockchip_rk3308::{I2cDevice, Signal};
use sweepersim_hypervisor_worker::parts::icm43600::Icm43600;

const MS: u64 = 1_000_000;

fn write(part: &mut Icm43600, register: u8, value: u8, now: u64) {
    part.start(false);
    assert!(part.write(register, now));
    assert!(part.write(value, now));
    part.stop();
}

fn read(part: &mut Icm43600, register: u8, length: usize, now: u64) -> Vec<u8> {
    part.start(false);
    part.write(register, now);
    part.start(true);
    let bytes = (0..length).map(|_| part.read(now)).collect();
    part.stop();
    bytes
}

fn words(bytes: &[u8]) -> Vec<i16> {
    bytes
        .chunks(2)
        .map(|pair| i16::from_be_bytes([pair[0], pair[1]]))
        .collect()
}

/// Both sensors on in low noise mode, 100 samples a second, +/-4 g and
/// +/-500 degrees a second.
fn configured(now: u64) -> Icm43600 {
    let mut part = Icm43600::new();
    write(&mut part, 0x21, 2 << 5 | 9, now);
    write(&mut part, 0x20, 2 << 5 | 9, now);
    write(&mut part, 0x1f, 0x0f, now);
    part
}

#[test]
fn a_reset_is_reported_done_once() {
    let mut part = Icm43600::new();
    assert_eq!(read(&mut part, 0x75, 1, 0), [0x4e]);
    write(&mut part, 0x21, 0x49, 0);
    write(&mut part, 0x02, 0x10, 0);
    assert_eq!(read(&mut part, 0x3a, 1, 0), [0x10]);
    assert_eq!(read(&mut part, 0x3a, 1, 0), [0x00]);
    assert_eq!(read(&mut part, 0x21, 1, 0), [0], "back to reset values");
}

#[test]
fn registers_of_other_banks_are_reached_indirectly() {
    let mut part = Icm43600::new();
    write(&mut part, 0x79, 0x00, 0);
    write(&mut part, 0x7a, 0x01, 0);
    write(&mut part, 0x7b, 0x23, 0);
    write(&mut part, 0x7c, 0x00, 0);
    write(&mut part, 0x7d, 0x01, 0);
    assert_eq!(read(&mut part, 0x7e, 1, 0), [0x23]);
}

#[test]
fn its_data_registers_hold_the_motion() {
    let mut part = configured(0);
    part.set_motion(
        [0.0, -4.903_325, 9.806_65],
        [0.0, 0.0, 100_f64.to_radians()],
    );
    part.advance(10 * MS);
    // Temperature, accelerometer, gyroscope: 8192 counts a g, 65.5 a degree
    // a second, 25 degrees reads zero.
    let values = words(&read(&mut part, 0x09, 14, 10 * MS));
    assert_eq!(values, [0, 0, -4096, 8192, 0, 0, 6550]);
}

#[test]
fn packets_wait_in_the_fifo_until_the_watermark_interrupts() {
    let mut part = configured(0);
    part.set_motion([0.0, 0.0, 9.806_65], [100_f64.to_radians(), 0.0, 0.0]);
    // Counts in packets, high byte first; a watermark of three; stream into
    // the FIFO what both sensors give; active high interrupt on the watermark.
    write(&mut part, 0x35, 0x70, 0);
    write(&mut part, 0x29, 3, 0);
    write(&mut part, 0x79, 0x00, 0);
    write(&mut part, 0x7a, 0x01, 0);
    write(&mut part, 0x7b, 0x03, 0);
    write(&mut part, 0x28, 0x00, 0);
    write(&mut part, 0x06, 0x01, 0);
    write(&mut part, 0x2b, 0x04, 0);
    assert_eq!(part.due(), Some(10 * MS));
    part.advance(20 * MS);
    assert_eq!(part.level(), Some(false));
    part.advance(30 * MS);
    assert_eq!(part.level(), Some(true));
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 3]);
    let packet = read(&mut part, 0x3f, 16, 30 * MS);
    assert_eq!(packet[0], 0x68, "accel, gyro and a timestamp");
    assert_eq!(words(&packet[1..13]), [0, 0, 8192, 6550, 0, 0]);
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 2]);
    assert_eq!(read(&mut part, 0x3a, 1, 30 * MS)[0] & 0x04, 0x04);
    assert_eq!(part.level(), Some(false), "read once");
    write(&mut part, 0x02, 0x04, 30 * MS);
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 0]);
}
