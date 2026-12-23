// SPDX-License-Identifier: Apache-2.0
//! The smallest useful firmware: drive ahead, and back off in a curve for a
//! second after a bump. It runs as a whole robot.

use sweepersim_firmware::{firmware, Firmware, Input, Output, Refusal, Robot, Step};

struct Minimal {
    bumper: [Input; 2],
    wheels: [Output; 2],
    back_until_ns: u64,
}

impl Firmware for Minimal {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            bumper: [robot.input("bumper.left")?, robot.input("bumper.right")?],
            wheels: [
                robot.output("wheel.left.duty")?,
                robot.output("wheel.right.duty")?,
            ],
            back_until_ns: 0,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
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
