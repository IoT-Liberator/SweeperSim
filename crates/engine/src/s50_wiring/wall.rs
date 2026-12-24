// SPDX-License-Identifier: Apache-2.0
//! The wall-follow receiver on its analog pin.

use crate::{
    dock::Charging,
    processor::{stm32f103::{F103, VDDA}, Processor, Value},
    robot,
    s50_wiring::{circuits::Points, pinout::Pinout, power::PowerSection},
};

/// A single analog switch serves the wall receiver and the battery board.
/// Changes to physical sources update its table. GPIO writes select the
/// live cell directly, including writes between two CPU batch boundaries.
pub struct Wall {
    pub(crate) response: Option<robot::WallResponse>,
    pub(crate) code: Option<u16>,
    pub(crate) dirty: bool,
}

impl Default for Wall {
    fn default() -> Self {
        Self::new(None)
    }
}

impl Wall {
    pub(crate) fn for_robot(robot: &robot::Robot) -> Self {
        Self::new(robot.model.sensors.iter().find_map(|s| s.wall.clone()))
    }

    pub fn new(response: Option<robot::WallResponse>) -> Self {
        Self { response, code: None, dirty: true }
    }

    pub fn set(&mut self, code: u16) {
        self.dirty |= self.code != Some(code);
        self.code = Some(code);
    }

    pub(crate) fn update(
        &mut self,
        chip: &mut F103,
        pinout: &Pinout,
        points: &Points,
        board: Option<(&PowerSection, &Charging)>,
    ) {
        let response = self.response.as_ref();
        let (phase, wall) = if let Some((b, _)) = board {
            (b.wall_phase(), self.code.or_else(|| response.map(|r| r.miss)))
        } else if response.is_some() {
            (pinout.wall_phase, self.code)
        } else {
            return;
        };
        let Some(switch) = points.switch else { return };
        for (i, &source) in switch.inputs.iter().enumerate() {
            let pair = [i & 2 != 0, i & 1 != 0];
            let level = if pair == phase {
                wall
            } else {
                board.and_then(|(b, charging)| b.switched(&charging.battery, pair, i & 4 != 0))
            };
            let volts = level.map(|code| f64::from(code) / 4096. * VDDA);
            chip.set(source, volts.map_or(Value::Open, |v| Value::Numbers(vec![v])));
        }
        self.dirty = false;
    }
}
