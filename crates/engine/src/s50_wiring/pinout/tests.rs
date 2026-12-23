// SPDX-License-Identifier: Apache-2.0
use crate::{physics, robot::Robot, Bench};

const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");

#[test]
fn swapped_encoder_pins_swap_the_wheels() {
    let swapped = S50
        .replace("\"encoder_left\">mcu:PE9<", "\"encoder_left\">mcu:PE11 <")
        .replace("\"encoder_right\">mcu:PE11<", "\"encoder_right\">mcu:PE9<")
        .replace("mcu:PE11 <", "mcu:PE11<");
    let mut bench = Bench::for_robot(Robot::parse(&swapped).unwrap().into()).unwrap();
    bench.mcu.init();
    bench.drive(0.0, 0.0);
    let left = physics::Event { tick: bench.ticks, signal: physics::Signal::Encoder { wheel: 0, high: true } };
    bench.motion.as_mut().unwrap().queue([left]);
    bench.advance_motion(true);
    let level = |pin| bench.mcu.gpio_read_input(4, pin);
    assert_eq!((level(9), level(11)), (false, true), "the left wheel's pulses arrive on PE11");
}
