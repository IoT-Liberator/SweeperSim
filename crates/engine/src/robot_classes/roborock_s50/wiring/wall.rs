// SPDX-License-Identifier: Apache-2.0
//! The wall-follow receiver on its analog pin.

use crate::{
    description,
    dock::Charging,
    processor::Processor,
    robot_classes::roborock_s50::wiring::{
        analog_switch, circuits::Points, pinout::Pinout, power::PowerSection,
    },
};

/// What the wall receiver shows the analog switch it shares with the battery
/// board.
pub struct Wall {
    pub(crate) response: Option<description::WallResponse>,
    pub(crate) code: Option<u16>,
    pub(crate) dirty: bool,
}

impl Wall {
    pub(crate) fn for_robot(robot: &description::Robot) -> Self {
        Self::new(robot.model.sensors.iter().find_map(|s| s.wall.clone()))
    }

    pub fn new(response: Option<description::WallResponse>) -> Self {
        Self {
            response,
            code: None,
            dirty: true,
        }
    }

    pub fn set(&mut self, code: u16) {
        self.dirty |= self.code != Some(code);
        self.code = Some(code);
    }

    pub(crate) fn update(
        &mut self,
        chip: &mut dyn Processor,
        pinout: &Pinout,
        points: &Points,
        board: Option<(&PowerSection, &Charging)>,
    ) {
        let response = self.response.as_ref();
        let (phase, wall) = if let Some((b, _)) = board {
            (
                b.wall_phase(),
                self.code.or_else(|| response.map(|r| r.miss)),
            )
        } else if response.is_some() {
            (pinout.wall_phase, self.code)
        } else {
            return;
        };
        analog_switch::show(chip, points, phase, wall, board);
        self.dirty = false;
    }
}
