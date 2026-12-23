// SPDX-License-Identifier: Apache-2.0
//! The analog switch between pads, as its select lines and the converter see
//! it.

use sweepersim_chip_rockchip_rk3308::{Pin, Rk3308};
use sweepersim_hypervisor_worker::parts::sgm48752::Sgm48752;

const GPIO1: u64 = 0xff23_0000;
const SARADC: u64 = 0xff1e_0000;

fn set(c: &mut Rk3308, at: u64, value: u32) {
    assert!(c.write(at, 4, value));
}

fn convert(c: &mut Rk3308, channel: u32, now: u64) -> u32 {
    set(c, SARADC + 0x08, 0);
    set(c, SARADC + 0x08, 0x28 | channel);
    c.advance(now);
    c.read(SARADC, 4).unwrap()
}

#[test]
fn the_select_pads_choose_the_inputs_the_converter_sees() {
    let mut c = Rk3308::new();
    let part = Sgm48752::new([Pin::new(1, 'A', 1), Pin::new(1, 'A', 0)]);
    for input in 0..8 {
        part.set_input(input, 100 * (input as u32 + 1));
    }
    c.connect_analog(4, Box::new(part.output(0)));
    c.connect_analog(5, Box::new(part.output(1)));
    let counts = |mv: u32| mv * 1024 / 1800;
    // Both select pads as outputs, low.
    set(&mut c, GPIO1 + 0x04, 0b11);
    set(&mut c, GPIO1, 0);
    assert_eq!(convert(&mut c, 4, 1_000_000), counts(100));
    assert_eq!(convert(&mut c, 5, 2_000_000), counts(500));
    // Channel 2: the first pad is bit 0 of the choice.
    set(&mut c, GPIO1, 0b01);
    assert_eq!(convert(&mut c, 4, 3_000_000), counts(300));
    set(&mut c, GPIO1, 0b11);
    assert_eq!(convert(&mut c, 5, 4_000_000), counts(800));
    part.set_input(7, 900);
    assert_eq!(convert(&mut c, 5, 5_000_000), counts(900));
}
