// SPDX-License-Identifier: Apache-2.0
//! What the S50's microcontroller drives, as the body asks for it.

use crate::{
    processor::{stm32f103::F103, Processor, Reading, Value},
    robot_classes::roborock_s50::wiring::{motors, pinout::Pinout, power::PowerSection},
    sensors::battery::ChargeLimits,
    world::Outputs,
};

pub(crate) struct Driven<'a> {
    pub chip: &'a F103,
    pub pinout: &'a Pinout,
    pub power: Option<&'a PowerSection>,
}

impl Outputs for Driven<'_> {
    fn wheels(&self) -> [f64; 2] {
        motors::read_drive(self.chip, self.pinout)
    }
    fn wheels_powered(&self) -> bool {
        motors::bridge_enabled(self.chip, self.pinout)
    }
    fn cleaning(&self) -> [f64; 3] {
        motors::cleaning(self.chip, self.pinout)
    }
    fn fan_powered(&self) -> bool {
        self.chip.get(self.pinout.fan_power).high()
    }
    fn emitters_lit(&self) -> bool {
        self.chip.get(self.pinout.floor_emitter) == Value::Level(true)
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        self.power.map_or_else(Default::default, |power| power.charger(self.chip))
    }
}
