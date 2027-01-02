// SPDX-License-Identifier: Apache-2.0
//! A test library for both processors. It drives straight with every actuator
//! on once Start is pressed; Dock stops the wheels, and Spot enables charging.
use sweepersim_firmware::{firmware, Firmware, Input, Output, Refusal, Robot, Step};

struct Drive {
    keys: [Input; 3],
    wheels: [Output; 2],
    actuators: [Output; 5],
    charger: [Output; 2],
    pressed: [bool; 3],
    drive: bool,
    charge: bool,
}

/// The navigating processor turns the lidar; the other does the rest.
enum Probe {
    Lidar(Output),
    Drive(Box<Drive>),
}

impl Firmware for Probe {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        if cfg!(refuses) {
            return Err("planned refusal".into());
        }
        if let Some(lidar) = robot.find_output("lidar.duty") {
            return Ok(Self::Lidar(lidar));
        }
        let output = |name: &str| robot.output(name);
        Ok(Self::Drive(Box::new(Drive {
            keys: [robot.input("key.start")?, robot.input("key.dock")?, robot.input("key.spot")?],
            wheels: [output("wheel.left.duty")?, output("wheel.right.duty")?],
            actuators: [
                output("main_brush.duty")?,
                output("side_brush.duty")?,
                output("fan.duty")?,
                output("led.0")?,
                output("led.1")?,
            ],
            charger: [output("charger.gate")?, output("charger.current")?],
            pressed: [false; 3],
            drive: false,
            charge: false,
        })))
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let probe = match self {
            Self::Lidar(lidar) => {
                step.set(*lidar, 0.7);
                return Ok(());
            }
            Self::Drive(probe) => probe,
        };
        let down = probe.keys.map(|key| step.is_on(key));
        let newly: [bool; 3] = std::array::from_fn(|i| down[i] && !probe.pressed[i]);
        probe.pressed = down;
        probe.drive = (probe.drive || newly[0]) && !newly[1];
        probe.charge |= newly[2];
        for wheel in probe.wheels {
            step.set(wheel, if probe.drive { 0.35 } else { 0.0 });
        }
        if probe.drive {
            for (output, value) in probe.actuators.into_iter().zip([0.5, -0.5, 0.6, 1.0, 0.5]) {
                step.set(output, value);
            }
        } else {
            for output in probe.actuators {
                step.set(output, 0.0);
            }
        }
        if probe.charge {
            step.set(probe.charger[0], 1.0);
            step.set(probe.charger[1], 1.472);
        }
        Ok(())
    }
}

firmware!(Probe, name: "probe", processors: "ap mcu");
