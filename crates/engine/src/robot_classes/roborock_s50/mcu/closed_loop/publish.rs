// SPDX-License-Identifier: Apache-2.0
//! What the bench shows to observers.

use super::*;
use crate::processor::{Processor, Reading, Value};

impl McuHalf {
    /// What stands at the board's pins, for a viewer.
    pub(crate) fn board_signals(&self) -> Vec<crate::library_runner::names::Published> {
        let Some(m) = &self.motion else {
            return Vec::new();
        };
        let motors = &self.world.motors;
        let view = crate::robot_classes::roborock_s50::wiring::view::view(
            self,
            m.wall.code,
            motors.winding_a.unwrap_or_default(),
            motors.fan_hz,
        );
        let led =
            crate::robot_classes::roborock_s50::wiring::lamps::high_pct(&self.chip, &self.pinout)
                .map(|p| p.unwrap_or(0.0) / 100.0);
        let pulses = self.world.charging.as_ref().map_or([0; 3], |c| c.ir.falls);
        crate::library_runner::names::published(&self.robot, &view, motors.auxiliary, led, pulses)
    }

    /// At most one frame per physics boundary. Read the levels already
    /// delivered, never the events queued ahead or a fresh IMU sample.
    pub(super) fn take_robot_live(&mut self) -> Option<latest_io::RobotLiveV1> {
        let mut row = self.world.take_live()?;
        let m = self.motion.as_ref()?;
        row.pulses = m.pulses;
        row.bumper = m.inputs.bumper().into();
        row.cliff = m.inputs.cliff().into();
        // The analog source array is passive. Reading an ADC register
        // instead could acknowledge a conversion. Rank order LF RF LB RB.
        if let [Some(lf), Some(rf), Some(lb), Some(rb)] =
            crate::robot_classes::roborock_s50::wiring::floor::readings(
                &self.chip,
                &self.pinout,
                &self.robot,
            )
        {
            row.cliff_adc = [lf, rf, lb, rb];
            row.flags |= latest_io::CLIFF_ADC;
        }
        if let Some((board, c)) = self.power.as_ref().zip(self.world.charging.as_ref()) {
            row.flags |= c.live_flags(board.contact(&self.chip));
        }
        if m.wall.response.is_some() {
            row.flags |= latest_io::HAS_WALL;
            if let Some(code) = m.wall.code {
                row.wall = code.into();
                row.flags |= latest_io::WALL_VALID;
            }
            let [a, b] = self.pinout.wall_phase;
            let wall = f64::from(2 * u8::from(a) + u8::from(b));
            let selected = self
                .points
                .switch
                .and_then(|switch| self.chip.get(switch.selected).number());
            if m.wall.code.is_some() && selected == Some(wall) {
                row.flags |= latest_io::WALL_SELECTED;
            }
        }
        let imu = self.points.imu;
        let rate = imu.and_then(|imu| self.chip.get(imu.rate).number());
        let words = imu.and_then(|imu| match self.chip.get(imu.counts) {
            Value::Numbers(n) if n.len() == 6 => Some(n),
            _ => None,
        });
        if let Some(words) = words {
            row.raw_gyro = std::array::from_fn(|i| words[i] as i16);
            row.raw_accel = std::array::from_fn(|i| words[3 + i] as i16);
            let Some(hz) = rate else {
                return Some(row);
            };
            row.imu_hz = hz as u32;
            row.flags |= latest_io::IMU_VALID;
        }
        Some(row)
    }

    pub(crate) fn publish_robot_live(&mut self) {
        if let Some(row) = self.take_robot_live() {
            if let (Some(rec), true) = (&mut self.recording, self.motion.is_some()) {
                if let Some(pair) = self.world.take_captured() {
                    rec.sample(&pair.physics, &pair.truth, &row);
                    let body = self.world.body.as_ref().expect("a moving body");
                    let board = self
                        .power
                        .as_ref()
                        .zip(self.world.charging.as_ref())
                        .map(|(power, charging)| (power.supply(&self.chip), charging));
                    let sense = self
                        .world
                        .motors
                        .sense
                        .map(crate::robot_classes::roborock_s50::wiring::code);
                    rec.power(row.ticks, body.duty, &self.world.motors, sense, board);
                }
            }
            self.world.publish_live(row);
        }
    }
}
