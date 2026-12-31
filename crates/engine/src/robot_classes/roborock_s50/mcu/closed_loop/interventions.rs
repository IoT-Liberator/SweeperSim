// SPDX-License-Identifier: Apache-2.0
//! Charger connection, bin, battery and scheduled disturbances.

use super::*;
use crate::session::Removable;
use crate::world::Change;

impl McuHalf {
    /// Real boots start here before the first instruction. Synthetic
    /// benches that create an MCU by hand also enter on their first drive.
    pub(crate) fn connect_power(&mut self) {
        // A standalone bench can run conversions before drive() sets up
        // motion. Present the idle shunts and tach level from power-on.
        let changes = self.world.motors_at_rest(
            self.ticks,
            &Self::outputs(&self.chip, &self.pinout, &self.power),
        );
        self.show(changes);
        if let (Some(side), Some(circuit)) = (&self.robot.charging, &self.robot.power_circuit) {
            if self.power.is_none() {
                // The description was checked against the pinout when read.
                self.power = self.points.charger.and_then(|charger| {
                    crate::robot_classes::roborock_s50::wiring::power::PowerSection::new(
                        &side.power,
                        circuit.clone(),
                        &self.pinout,
                        charger,
                    )
                    .ok()
                });
                if let Some(board) = &self.power {
                    board.fit_clock(&mut self.chip);
                }
            }
            let Some(board) = &self.power else { return };
            board.connect(&mut self.chip);
            let changes = self.world.power_on(
                self.ticks,
                &Self::outputs(&self.chip, &self.pinout, &self.power),
            );
            self.show(changes);
            let board = self.power.as_ref().zip(self.world.charging.as_ref());
            Wall::for_robot(&self.robot).update(&mut self.chip, &self.pinout, &self.points, board);
        } else {
            crate::robot_classes::roborock_s50::wiring::power::connect_without_pack(
                &mut self.chip,
                &self.pinout,
            );
        }
    }

    /// Putting a part on or off is a mechanical change at this exact board
    /// tick. A stationary standalone bench may not have started physics yet.
    pub(crate) fn fit(&mut self, part: Removable, fitted: bool) {
        let outputs = Self::outputs(&self.chip, &self.pinout, &self.power);
        let changes = self.world.fit(self.ticks, part, fitted, &outputs);
        self.show(changes);
    }

    pub(crate) fn press_cap(&mut self, ms: u64) {
        let changes = self.world.press_cap(self.ticks, ms);
        self.show(changes);
    }

    pub(crate) fn press_key(&mut self, index: usize, ms: u64) {
        let changes = self.world.press_key(index, self.ticks, ms);
        self.show(changes);
    }

    /// A change to the world or a fault. Switches the board owns are set
    /// here, everything physical goes to the physics worker.
    pub(crate) fn disturb(&mut self, d: crate::physics::disturbances::Disturbance) {
        use crate::physics::disturbances::Disturbance::{Cap, Part};
        match d {
            Part { part, fitted } => self.fit(part, fitted),
            Cap { pressed: true } => self.press_cap(u32::MAX.into()),
            Cap { pressed: false } => {
                let changes = self.world.release_cap(self.ticks);
                self.show(changes);
            }
            other => self.world.disturb(other),
        }
    }

    /// The pack's charge now, as if it had been fitted so.
    pub(crate) fn set_battery_soc(&mut self, soc: f64) {
        let outputs = Self::outputs(&self.chip, &self.pinout, &self.power);
        let changes = self.world.set_charge(soc, self.ticks, &outputs);
        // Only a contact or sense level follows from a new charge.
        for change in changes {
            if let (Change::Supply { contact }, Some(power), Some(charging)) =
                (change, &self.power, &self.world.charging)
            {
                power.show(&mut self.chip, charging, contact);
            }
        }
    }
}

#[cfg(test)]
impl McuHalf {
    /// Bring the charging side to `at` and show it.
    pub(crate) fn sample_power(&mut self, at: u64, load_ma: f64) {
        let mut changes = Vec::new();
        let outputs = Self::outputs(&self.chip, &self.pinout, &self.power);
        self.world
            .integrate_charging(at, load_ma, &outputs, &mut changes);
        self.show(changes);
    }
}
