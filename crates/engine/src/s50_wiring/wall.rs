// SPDX-License-Identifier: Apache-2.0
//! The wall-follow receiver on its analog pin.

use crate::{robot, s50_wiring::pinout::Pinout};
use crate::processor::stm32f103::port_pin;
use s50_stm32::Mcu;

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

    pub(crate) fn update(&mut self, mcu: &Mcu, pinout: &Pinout, board: Option<&crate::s50_wiring::power::PowerSection>) {
        use s50_stm32::peripherals::gpio::AnalogMux;
        let response = self.response.as_ref();
        let pair = port_pin;
        let output = pair(pinout.analog_switch);
        let select = pinout.analog_select.map(pair);
        let (bank, phase, wall) = if let Some(b) = board {
            (Some(pair(pinout.supply_switch)), b.wall_phase(), self.code.or_else(|| response.map(|r| r.miss)))
        } else if response.is_some() {
            (None, pinout.wall_phase, self.code)
        } else {
            return;
        };
        let levels = [false, true].map(|gate| {
            std::array::from_fn(|i| {
                let pair = [i & 2 != 0, i & 1 != 0];
                if pair == phase { wall } else { board.and_then(|b| b.switched(pair, gate)) }
            })
        });
        mcu.sys().p.gpio.borrow_mut().analog_mux = Some(AnalogMux { output, select, bank, levels });
        self.dirty = false;
    }
}
