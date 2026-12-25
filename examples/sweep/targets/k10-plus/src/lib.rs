// SPDX-License-Identifier: Apache-2.0
//! The SwitchBot K10+: one Linux processor does everything, so one library is
//! the whole robot. The two halves stand side by side and hand each other their
//! messages in memory.
use sweep_core::{Pack, Wheel};
use sweep_interface::{Motor, Navigator};
use sweepersim_firmware::{firmware, Firmware, Refusal, Robot, Step};

/// A four-cell pack, not measured. No current is set: the robot does not list a
/// charger the firmware would drive.
const PACK: Pack = Pack { charge_a: 0.0, low_v: 13.5, charged_v: 16.0 };

/// 11.33 rad/s on a wheel of 30 mm, from its description; a wheel rolling free
/// there draws some 50 mA. Neither is measured.
const WHEEL: Wheel = Wheel { full_duty_m_s: 0.34, open_a: 0.02 };

struct K10Plus {
    motor: Motor,
    navigator: Navigator,
    /// What the motion half said in the last step.
    status: Option<sweep_core::proto::Frame>,
}

impl Firmware for K10Plus {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self { motor: Motor::new(robot, WHEEL, PACK)?, navigator: Navigator::new(robot, PACK)?, status: None })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let status = self.status.take();
        let command = self.navigator.step(step, status.as_ref().map_or(&[], |frame| frame.bytes()));
        self.status = self.motor.step(step, command.as_ref().map_or(&[], |frame| frame.bytes()));
        Ok(())
    }
}

firmware!(K10Plus, name: "sweep", boards: "k10_plus_mainboard", processors: "all linux");
