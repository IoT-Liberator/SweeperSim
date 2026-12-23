// SPDX-License-Identifier: Apache-2.0
//! What the bench shows to observers.

use super::*;

impl Bench {
    /// What stands at the board's pins, for a viewer.
    pub(crate) fn board_signals(&self) -> Vec<(&'static str, &'static str, f64)> {
        let Some(m) = &self.motion else { return Vec::new() };
        let switched = crate::sensors::board_pins::Switched {
            bin_removed: self.button.bin_removed,
            cap: self.button.cap(),
            wheel_drop: self.button.lifted,
        };
        let view = crate::sensors::board_pins::view(
            &self.mcu, self.ticks, self.power.as_ref(), m.wall.code, switched,
            m.feedback.winding_a.unwrap_or_default(), m.feedback.fan_hz,
        );
        let led = crate::sensors::panel_leds::high_pct(&self.mcu).map(|p| p.unwrap_or(0.0) / 100.0);
        let pulses = self.power.as_ref().map_or([0; 3], |b| b.ir.falls);
        crate::sensors::board_pins::signals(&view, m.feedback.auxiliary, led, pulses)
    }

    /// At most one frame per physics boundary. Read the levels already
    /// delivered, never the events queued ahead or a fresh IMU sample.
    pub(super) fn take_robot_live(&mut self) -> Option<latest_io::RobotLiveV1> {
        let m = self.motion.as_mut()?;
        let mut row = m.live.take()?;
        row.pulses = m.pulses;
        row.bumper = m.inputs.bumper().into();
        row.cliff = m.inputs.cliff().into();
        // The analog source array is passive. Reading an ADC register
        // instead could acknowledge a conversion. Rank order LF RF LB RB.
        let gpio = self.mcu.sys().p.gpio.borrow();
        let pins = [(2, 5), (0, 4), (2, 4), (0, 7)];
        let adc = pins.map(|(port, pin)| gpio.analog_pin_value(port, pin));
        if let [Some(lf), Some(rf), Some(lb), Some(rb)] = adc {
            row.cliff_adc = [lf, rf, lb, rb];
            row.flags |= latest_io::CLIFF_ADC;
        }
        if let Some(board) = self.power.as_ref().filter(|b| b.ir.active()) {
            row.flags |= latest_io::dock_flags(board.ir.masks);
            // active() tracks a configured station even with all beams dark.
            let [port, pin] = board.battery.cfg.contact;
            row.flags |= latest_io::dock_power_flags(
                board.seated, board.pilot_active, self.mcu.gpio_read_input(port, pin), board.battery.cell_a,
            );
        }
        if m.wall.response.is_some() {
            row.flags |= latest_io::HAS_WALL;
            if let Some(code) = m.wall.code {
                row.wall = code.into();
                row.flags |= latest_io::WALL_VALID;
            }
            if m.wall.code.is_some() && gpio.analog_mux.as_ref().is_some_and(|mux| {
                let phase = self.power.as_ref().map(|b| b.battery.cfg.phases[0])
                    .unwrap_or_else(|| m.wall.response.as_ref().unwrap().select);
                mux.select.map(|p| gpio.output_level(p)) == phase.map(Some)
            }) {
                row.flags |= latest_io::WALL_SELECTED;
            }
        }
        if let Some((gyro, accel)) = m.imu_sample {
            row.raw_gyro = gyro;
            row.raw_accel = accel;
            let stream = s50_stm32::peripherals::bosch::stream(self.mcu.sys());
            let Some(period) = stream.period.filter(|_| !stream.starting) else { return Some(row); };
            row.imu_hz = (1000 * PER_MS).div_ceil(period) as u32;
            row.flags |= latest_io::IMU_VALID;
        }
        Some(row)
    }

    pub(crate) fn publish_robot_live(&mut self) {
        if let Some(row) = self.take_robot_live() {
            if let (Some(rec), Some(m)) = (&mut self.recording, &mut self.motion) {
                if let Some(pair) = m.captured.take() {
                    rec.sample(&pair.physics, &pair.truth, &row);
                    rec.power(row.ticks, m.duty, &m.feedback, self.power.as_ref(), &self.mcu);
                }
            }
            latest_io::publish(row);
        }
    }
}
