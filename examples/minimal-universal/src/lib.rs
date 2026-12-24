// SPDX-License-Identifier: Apache-2.0
//! The smallest useful firmware: after a press of Start, drive ahead, and back
//! off in a curve for a second after a bump. The lidar turns, if there is one.
//! It runs as a whole robot.

use sweepersim_firmware::{firmware, Firmware, Input, Output, Refusal, Robot, Step};

struct Minimal {
    start: Input,
    going: bool,
    bumper: [Input; 2],
    wheels: [Output; 2],
    /// The lidar's motor, on a robot that has one.
    scanner: Option<Output>,
    back_until_ns: u64,
}

impl Firmware for Minimal {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            start: robot.input("key.start")?,
            going: false,
            bumper: [robot.input("bumper.left")?, robot.input("bumper.right")?],
            wheels: [
                robot.output("wheel.left.duty")?,
                robot.output("wheel.right.duty")?,
            ],
            scanner: robot.find_output("lidar.duty"),
            back_until_ns: 0,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        if let Some(scanner) = self.scanner {
            step.set(scanner, 0.7);
        }
        self.going |= step.is_on(self.start);
        if !self.going {
            return Ok(());
        }
        if self.bumper.iter().any(|bumper| step.is_on(*bumper)) {
            self.back_until_ns = step.time_ns() + 1_000_000_000;
        }
        let duty = if step.time_ns() < self.back_until_ns {
            [-0.3, -0.1]
        } else {
            [0.3, 0.3]
        };
        for (wheel, duty) in self.wheels.iter().zip(duty) {
            step.set(*wheel, duty);
        }
        Ok(())
    }
}

firmware!(Minimal, name: "minimal", processors: "all");
