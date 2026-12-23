// SPDX-License-Identifier: Apache-2.0
//! The VL6180 through its registers, as `drivers/iio/light/vl6180.c` of Linux
//! uses them: 16 bit addresses, high byte first.

use sweepersim_chip_rockchip_rk3308::I2cDevice;
use sweepersim_hypervisor_worker::parts::vl6180::Vl6180;

fn write(part: &mut Vl6180, register: u16, value: u8) {
    part.start(false);
    let [high, low] = register.to_be_bytes();
    for byte in [high, low, value] {
        assert!(part.write(byte, 0));
    }
    part.stop();
}

fn read(part: &mut Vl6180, register: u16) -> u8 {
    part.start(false);
    for byte in register.to_be_bytes() {
        part.write(byte, 0);
    }
    part.start(true);
    let value = part.read(0);
    part.stop();
    value
}

#[test]
fn it_identifies_itself_and_has_just_left_reset() {
    let mut part = Vl6180::new();
    assert_eq!(read(&mut part, 0x000), 0xb4);
    assert_eq!(read(&mut part, 0x016), 1);
    write(&mut part, 0x016, 0);
    assert_eq!(read(&mut part, 0x016), 0);
}

#[test]
fn a_range_measurement_gives_the_distance_and_says_it_is_ready() {
    let mut part = Vl6180::new();
    part.set_range(Some(57));
    assert_eq!(read(&mut part, 0x04f), 0);
    write(&mut part, 0x018, 1);
    assert_eq!(read(&mut part, 0x018), 0, "single shot");
    assert_eq!(read(&mut part, 0x04f), 0x04);
    assert_eq!(read(&mut part, 0x062), 57);
    assert_eq!(read(&mut part, 0x04d), 0x01, "ready, no error");
    write(&mut part, 0x015, 0x07);
    assert_eq!(read(&mut part, 0x04f), 0);
    part.set_range(None);
    write(&mut part, 0x018, 1);
    assert_eq!(read(&mut part, 0x062), 255);
    assert_eq!(read(&mut part, 0x04d) >> 4, 11, "nothing in range");
}
