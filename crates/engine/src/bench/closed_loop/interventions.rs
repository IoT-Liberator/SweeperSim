// SPDX-License-Identifier: Apache-2.0
//! Charger connection, bin, battery and scheduled disturbances.

use super::*;

impl Bench {
    /// Real boots start here before the first instruction. Synthetic
    /// benches that create an MCU by hand also enter on their first drive.
    pub(crate) fn connect_power(&mut self) {
        // A standalone bench can run conversions before drive() sets up
        // motion. Present the idle shunts and tach level from power-on.
        crate::s50_wiring::motors::connect(&mut self.chip, &self.pinout, self.ticks, self.robot.clone());
        if let (Some(side), Some(circuit)) = (&self.robot.charging, &self.robot.power_circuit) {
            if self.power.is_none() {
                // The description was checked against the pinout when read.
                self.power = self.points.charger.and_then(|charger| {
                    crate::s50_wiring::power::PowerSection::new(side.power.clone(), circuit.clone(), &self.pinout, charger).ok()
                });
            }
            let Some(board) = self.power.as_mut() else { return };
            board.connect(&mut self.chip, self.ticks);
            Wall::for_robot(&self.robot).update(&mut self.chip, &self.pinout, &self.points, Some(board));
        } else {
            crate::s50_wiring::power::connect_without_pack(&mut self.chip, &self.pinout);
        }
    }
}

impl Bench {
    /// A bin command is a mechanical change at this exact board tick.
    /// A stationary standalone bench may not have started physics yet.
    pub(crate) fn set_bin_removed(&mut self, removed: bool) {
        if let Some(m) = &mut self.motion {
            m.queue([physics::Event {
                tick: self.ticks,
                signal: physics::Signal::Bin { removed },
            }]);
            self.deliver(self.ticks);
        } else {
            crate::s50_wiring::switches::apply(&mut self.chip, &self.pinout, [self.switches_and_keys.bin(removed)]);
        }
    }

    pub(crate) fn press_cap(&mut self, ms: u64) {
        let change = self.switches_and_keys.press(self.ticks, ms);
        crate::s50_wiring::switches::apply(&mut self.chip, &self.pinout, change);
    }

    pub(crate) fn press_key(&mut self, index: usize, ms: u64) {
        let change = self.switches_and_keys.press_key(index, self.ticks, ms);
        crate::s50_wiring::switches::apply(&mut self.chip, &self.pinout, change);
    }

    /// A change to the world or a fault. Switches the board owns are set
    /// here, everything physical goes to the physics worker.
    pub(crate) fn disturb(&mut self, d: crate::physics::disturbances::Disturbance) {
        use crate::physics::disturbances::Disturbance::{Bin, Cap};
        match d {
            Bin { removed } => self.set_bin_removed(removed),
            Cap { pressed: true } => self.press_cap(u32::MAX.into()),
            Cap { pressed: false } => {
                self.switches_and_keys.release_at = Some(self.ticks);
                crate::s50_wiring::switches::apply(&mut self.chip, &self.pinout, self.switches_and_keys.advance(self.ticks));
            }
            other => {
                if let Some(phy) = &self.physics {
                    phy.send(physics::Request::Disturb(other));
                }
            }
        }
    }

    /// The pack's charge now, as if it had been fitted so.
    pub(crate) fn set_battery_soc(&mut self, soc: f64) {
        if let Some(board) = &mut self.power {
            board.charging.battery.soc = soc;
            board.sample(&mut self.chip, self.ticks, 0.0);
        }
    }
}
