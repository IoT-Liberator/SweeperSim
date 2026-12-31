// SPDX-License-Identifier: Apache-2.0
use crate::{description::Robot, physics, McuHalf};

const S50: &str = include_str!("../../../../../../../robots/s50/robot.sdf");

#[test]
fn swapped_encoder_pins_swap_the_wheels() {
    let swapped = S50
        .replace("\"encoder_left\">mcu:PE9<", "\"encoder_left\">mcu:PE11 <")
        .replace("\"encoder_right\">mcu:PE11<", "\"encoder_right\">mcu:PE9<")
        .replace("mcu:PE11 <", "mcu:PE11<");
    let mut bench = McuHalf::for_robot(Robot::parse(&swapped).unwrap().into()).unwrap();
    bench.chip.mcu.init();
    bench.drive(0.0, 0.0);
    let left = physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Encoder {
            wheel: 0,
            high: true,
        },
    };
    bench.world.body.as_mut().unwrap().queue([left]);
    bench.advance_motion(true);
    let level = |pin| bench.chip.mcu.gpio_read_input(4, pin);
    assert_eq!(
        (level(9), level(11)),
        (false, true),
        "the left wheel's pulses arrive on PE11"
    );
}

/// The S50 with `from` replaced by `to`, and why it is refused.
fn refusal(from: &str, to: &str) -> String {
    let wrong = S50.replacen(from, to, 1);
    assert_ne!(wrong, S50, "{from} is not in the file");
    Robot::parse(&wrong).expect_err(to).to_string()
}

#[test]
fn wrong_wiring_is_refused_and_named() {
    let cases = [
        (
            "mcu:PE11<",
            "mcu:PE9<",
            "encoder_left and encoder_right are both on PE9",
        ),
        (
            "mcu:PD8<",
            "mcu:PD2<",
            "bumper_left and wheel_drop_left are both on PD2",
        ),
        (
            "TIM4_CH3<",
            "TIM4_CH2<",
            "main_brush_pwm and side_brush_pwm are both on TIM4_CH2",
        ),
        ("mcu:PC0<", "mcu:PE0<", "fan_current: PE0 has no ADC input"),
        (
            "PD15/TIM4_CH4",
            "PD15/TIM2_CH1",
            "floor_emitter: TIM2_CH1 does not reach PD15",
        ),
        (
            "\"application_idle\">",
            "\"cliff_middle\">mcu:PE5</sim:wire><sim:wire signal=\"application_idle\">",
            "cliff_middle: the board has no such signal",
        ),
        (
            "\"application_idle\">",
            "\"cap_contct\">mcu:PE5</sim:wire><sim:wire signal=\"application_idle\">",
            "cap_contct: the board has no such signal",
        ),
        (
            "\"encoder_left\">",
            "\"encoder_left\" active=\"high\">",
            "encoder_left: active means nothing here",
        ),
    ];
    for (from, to, why) in cases {
        let said = refusal(from, to);
        assert!(said.contains(why), "{to}: {said}");
    }
}

/// The text of the `<sensor>` with this name.
fn sensor(name: &str) -> &'static str {
    let start = S50.find(&format!("<sensor name=\"{name}\"")).unwrap();
    &S50[start..start + S50[start..].find("</sensor>").unwrap() + "</sensor>".len()]
}

#[test]
fn floor_sensors_keep_their_pins_by_name() {
    // Without the front right sensor, and with a fifth one behind.
    let right = sensor("cliff_side_right");
    let rear = right
        .replace("cliff_side_right", "cliff_rear")
        .replace("0.061 -0.15", "-0.15 0");
    let changed = S50
        .replace(sensor("cliff_front_right"), "")
        .replace(right, &format!("{right}{rear}"))
        .replace(
            "<sim:wire signal=\"cliff_front_right\">mcu:PA4</sim:wire>",
            "<sim:wire signal=\"cliff_rear\">mcu:PB0</sim:wire>",
        );
    let mut bench = McuHalf::for_robot(Robot::parse(&changed).unwrap().into()).unwrap();
    bench.chip.mcu.init();
    bench.drive(0.0, 0.0);
    // The emitters lit: port D's clock, then PD15 high.
    bench.chip.mcu.periph_write(0x4002_1018, 4, 1 << 5);
    bench.chip.mcu.periph_write(0x4001_1410, 4, 1 << 15);
    // The second sensor of the file, now the left side one, sees no floor.
    let gone = physics::Event {
        tick: bench.ticks,
        signal: physics::Signal::Floor {
            sensor: 1,
            missing: true,
        },
    };
    bench.world.body.as_mut().unwrap().queue([gone]);
    bench.advance_motion(true);
    let gpio = bench.chip.mcu.sys().p.gpio.borrow();
    let read = |port, pin| gpio.analog_pin_value(port, pin);
    // Left front, left side, right side, rear; nothing for the right front.
    assert_eq!(
        [read(2, 5), read(2, 4), read(0, 7), read(1, 0), read(0, 4)],
        [Some(2300), Some(300), Some(2300), Some(2300), None]
    );
}
