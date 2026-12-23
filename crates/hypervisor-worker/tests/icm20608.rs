// SPDX-License-Identifier: Apache-2.0
//! The ICM-20608 through its registers, in the order `inv_mpu6050` of Linux
//! uses them.

use sweepersim_chip_rockchip_rk3308::{I2cDevice, Signal};
use sweepersim_hypervisor_worker::parts::icm20608::Icm20608;

const MS: u64 = 1_000_000;

fn write(part: &mut Icm20608, register: u8, value: u8, now: u64) {
    part.start(false);
    assert!(part.write(register, now));
    assert!(part.write(value, now));
    part.stop();
}

fn read(part: &mut Icm20608, register: u8, length: usize, now: u64) -> Vec<u8> {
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

/// Awake, 100 samples a second, +/-4 g and +/-500 degrees a second.
fn configured(now: u64) -> Icm20608 {
    let mut part = Icm20608::new();
    write(&mut part, 0x6b, 0x01, now);
    write(&mut part, 0x1a, 0x03, now);
    write(&mut part, 0x19, 9, now);
    write(&mut part, 0x1b, 1 << 3, now);
    write(&mut part, 0x1c, 1 << 3, now);
    part
}

#[test]
fn it_identifies_itself_and_wakes_up_asleep() {
    let mut part = Icm20608::new();
    assert_eq!(read(&mut part, 0x75, 1, 0), [0xaf]);
    assert_eq!(read(&mut part, 0x6b, 1, 0), [0x40], "asleep");
    write(&mut part, 0x6b, 0x01, 0);
    write(&mut part, 0x19, 7, 0);
    write(&mut part, 0x6b, 0x80, 0);
    assert_eq!(read(&mut part, 0x6b, 1, 0), [0x40], "reset");
    assert_eq!(read(&mut part, 0x19, 1, 0), [0]);
    part.advance(100 * MS);
    assert_eq!(part.due(), None, "nothing is measured asleep");
}

#[test]
fn its_data_registers_hold_the_motion_in_the_set_ranges() {
    let mut part = configured(0);
    part.set_motion(
        [0.0, -4.903_325, 9.806_65],
        [0.0, 0.0, 100_f64.to_radians()],
    );
    part.advance(10 * MS);
    let bytes = read(&mut part, 0x3b, 14, 10 * MS);
    let values = words(&bytes);
    // 8192 counts a g, 65.5 a degree a second; 25 degrees reads zero.
    assert_eq!(values, [0, -4096, 8192, 0, 0, 0, 6550]);
}

#[test]
fn samples_come_at_the_set_rate_and_interrupt() {
    let mut part = configured(0);
    write(&mut part, 0x38, 0x01, 0);
    assert_eq!(part.due(), Some(10 * MS));
    part.advance(10 * MS - 1);
    assert_eq!(part.level(), Some(false));
    part.advance(10 * MS);
    assert_eq!(part.level(), Some(true), "a pulse of 50 us");
    part.advance(10 * MS + 50_000);
    assert_eq!(part.level(), Some(false));
    assert_eq!(read(&mut part, 0x3a, 1, 11 * MS), [0x01], "data ready");
    assert_eq!(read(&mut part, 0x3a, 1, 11 * MS), [0x00], "read once");
    // Latched until the status is read.
    write(&mut part, 0x37, 0x20, 11 * MS);
    part.advance(25 * MS);
    assert_eq!(part.level(), Some(true));
    read(&mut part, 0x3a, 1, 25 * MS);
    assert_eq!(part.level(), Some(false));
}

#[test]
fn the_fifo_queues_what_is_enabled_in_register_order() {
    let mut part = configured(0);
    part.set_motion([0.0, 0.0, 9.806_65], [100_f64.to_radians(), 0.0, 0.0]);
    write(&mut part, 0x6a, 0x04, 0);
    write(&mut part, 0x23, 0x78, 0);
    write(&mut part, 0x6a, 0x40, 0);
    part.advance(30 * MS);
    assert_eq!(read(&mut part, 0x72, 2, 30 * MS), [0, 36]);
    let first = words(&read(&mut part, 0x74, 12, 30 * MS));
    assert_eq!(first, [0, 0, 8192, 6550, 0, 0]);
    assert_eq!(read(&mut part, 0x72, 2, 30 * MS), [0, 24]);
    write(&mut part, 0x6a, 0x44, 30 * MS);
    assert_eq!(read(&mut part, 0x72, 2, 30 * MS), [0, 0]);
    // 512 bytes: the oldest make room, and the status says so.
    part.advance(1000 * MS);
    let count = read(&mut part, 0x72, 2, 1000 * MS);
    assert_eq!(u16::from_be_bytes([count[0], count[1]]), 512);
    assert_eq!(read(&mut part, 0x3a, 1, 1000 * MS)[0] & 0x10, 0x10);
}
