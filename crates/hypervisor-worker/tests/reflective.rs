// SPDX-License-Identifier: Apache-2.0
//! An infrared reflection sensor: what the converter sees follows the emitter.

use sweepersim_chip_rockchip_rk3308::{Pin, Rk3308};
use sweepersim_hypervisor_worker::parts::reflective::Reflective;

#[test]
fn it_is_bright_while_its_emitter_is_lit_over_something() {
    let mut c = Rk3308::new();
    let emitter = Pin::new(2, 'B', 4);
    let sensor = Reflective::new(emitter, 200);
    c.connect_analog(3, Box::new(sensor.clone()));
    let mut now = 0;
    let mut convert = |c: &mut Rk3308| {
        now += 1_000_000;
        assert!(c.write(0xff1e_0008, 4, 0));
        assert!(c.write(0xff1e_0008, 4, 0x28 | 3));
        c.advance(now);
        c.read(0xff1e_0000, 4).unwrap()
    };
    let counts = |mv: u32| mv * 1024 / 1800;
    sensor.set_reflection(1400);
    assert_eq!(convert(&mut c), counts(200), "dark: only the room's light");
    // The emitter's pad as a GPIO output, high.
    assert!(c.write(0xff24_0004, 4, 1 << 12));
    assert!(c.write(0xff24_0000, 4, 1 << 12));
    assert_eq!(convert(&mut c), counts(1400));
    sensor.set_reflection(200);
    assert_eq!(convert(&mut c), counts(200), "nothing below to reflect it");
}
