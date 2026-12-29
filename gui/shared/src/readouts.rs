// SPDX-License-Identifier: Apache-2.0
//! A run's values as the apps print them. Front ends own widgets, never the wire format.
use crate::strings as s;
use crate::units;
use crate::{
    geometry::{Drawn, Part},
    speed, Session, HZ,
};
use sweepersim_engine::{
    host::{LiveRow, RayRow},
    view::Signals,
};

/// The titles of [`Session::tiles`]; the IMU of a motor controller is named
/// with its bus.
pub fn tile_titles(motor_controller: bool) -> [String; 6] {
    [
        s::telemetry_position(),
        s::telemetry_velocity(),
        s::telemetry_wheel_pwm(),
        s::telemetry_encoders(),
        if motor_controller {
            s::telemetry_imu("SPI2")
        } else {
            s::sensor_imu()
        },
        s::telemetry_lidar(),
    ]
}

/// An IMU's sample rate, nothing where none is told.
pub(crate) fn rate(hz: u32) -> String {
    if hz == 0 {
        String::new()
    } else {
        format!("{hz} Hz")
    }
}

/// The value drawn beside one part of the robot.
pub fn reading(r: LiveRow, part: Part) -> String {
    if r.sequence == 0 {
        return s::sensor_value_no_signal();
    }
    let s = Signals::from(&r);
    match part {
        Part::Cliff(i @ 0..4) => match s.cliff[i] {
            0 => s::sensor_value_not_modelled(),
            1 => s::sensor_value_no_signal(),
            3 => s::sensor_value_drop(),
            _ if s.cliff_adc != 0 => format!("ADC {}", r.cliff_adc[i]),
            _ => s::sensor_value_floor(),
        },
        Part::Dock if s.ir != 0 => {
            let [left, top, right] = s.masks;
            format!("{left:X} · {top:X} · {right:X}")
        }
        Part::Dock => s::sensor_value_no_signal(),
        Part::Bumper if s.bumper != [0, 0] => s::sensor_value_contact(),
        Part::Bumper => s::sensor_value_clear(),
        Part::Imu if s.imu != 0 => format!("{} rad/s", units::radians_per_second(s.gyro[2])),
        Part::Imu => s::sensor_value_no_signal(),
        Part::Wheel(i) => format!("{} %", units::percent(r.duty[i])),
        Part::Wall => match s.wall {
            0 => s::sensor_value_not_modelled(),
            2 => format!("ADC {}", r.wall),
            _ => s::sensor_value_no_signal(),
        },
        Part::Lidar if s.lidar != 0 => format!("{} rpm", units::rpm(r.rpm)),
        Part::Lidar => s::sensor_value_no_signal(),
        Part::Cliff(_) | Part::Proximity => s::sensor_value_not_modelled(),
    }
}
/// A count, from a million on in millions: a card has room for two of six digits.
fn short_count(n: u64) -> String {
    if n < 1_000_000 {
        n.to_string()
    } else {
        format!("{:.2} M", n as f64 / 1e6)
    }
}

impl Session {
    pub fn phase(&self) -> String {
        if !self.running() {
            s::phase_stopped()
        } else if self.stopping {
            s::phase_stopping()
        } else if self.paused {
            s::phase_paused()
        } else {
            s::phase_running()
        }
    }
    pub fn mode_name(&self) -> String {
        if self.config.board() {
            s::status_mode_board()
        } else if self.config.bench() {
            s::bench_title()
        } else {
            s::settings_native_library()
        }
    }
    /// The title of the MCU's diagram and what runs beside the MCU.
    pub fn diagram_heading(&self) -> (String, String) {
        let beside = if self.config.bench() {
            s::mcu_runs_alone()
        } else {
            s::mcu_runs_with_linux()
        };
        (self.mode_name(), beside)
    }
    pub fn status_line(&self) -> String {
        let t = self.ticks();
        let ms = t / (HZ as u64 / 1000);
        let mut parts = vec![
            self.phase(),
            format!("T+{:02}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000),
        ];
        if self.parts.motor_controller {
            parts.push(format!("{} {t}", s::mcu_tick()));
        }
        parts.push(self.mode_name());
        parts.join("   ·   ")
    }
    /// The status bar's right end: the modelled clock of a motor controller
    /// and the physics, then the scene.
    pub fn clock_line(&self) -> String {
        let scene = self.scene.name.clone().unwrap_or_else(s::menu_scene);
        if !self.parts.motor_controller {
            return scene;
        }
        format!(
            "{}     {}  ·  {scene}",
            s::status_modelled_time("72"),
            s::status_sync_rapier()
        )
    }
    pub fn sync_line(&self) -> String {
        // One processor: there is nothing to be in step with.
        if !self.parts.motor_controller {
            return self.reached().map_or_else(String::new, |reached| {
                format!("{:.2}×", speed::shown(self.speed, Some(reached)))
            });
        }
        let mut parts = vec![];
        if self.live.sequence != 0 {
            parts.push(format!("✓ {}", s::status_sync_rapier()));
        }
        if self.config.bench() || self.config.board() {
            parts.push(s::term_mcu())
        } else {
            parts.push(self.mode_name())
        }
        if self.config.board() {
            let mark = if self.consoles.linux.is_empty() {
                "…"
            } else {
                "✓"
            };
            parts.push(format!("{mark} {}", s::term_linux_cpu()));
        }
        if !self.config.board() || self.reached().is_some() {
            parts.push(format!("{:.2}×", speed::shown(self.speed, self.reached())))
        }
        if let Some(gap) = self.core.get("clock_gap") {
            parts.push(gap.clone())
        }
        parts.join("   ")
    }
    pub fn tiles(&self) -> [(String, String); 6] {
        let r = self.live;
        if r.sequence == 0 {
            return std::array::from_fn(|_| ("—".into(), s::telemetry_no_value()));
        }
        [
            (
                format!(
                    "{} · {} m",
                    units::metres(r.pose[0]),
                    units::metres(r.pose[1])
                ),
                s::telemetry_yaw(&units::degrees(r.pose[2])),
            ),
            (
                format!("{} mm/s", units::millimetres_per_second(r.velocity[0])),
                format!("{} rad/s", units::radians_per_second(r.velocity[1])),
            ),
            (
                format!(
                    "{} / {} %",
                    units::percent(r.duty[0]),
                    units::percent(r.duty[1])
                ),
                s::telemetry_left_right(),
            ),
            (r.pulses.map(short_count).join(" / "), s::telemetry_pulses()),
            (
                reading(r, Part::Imu),
                self.bench_figure(self.mcu.imu_edges)
                    // A count is only true if the run was recorded throughout.
                    .filter(|_| self.transfers.gaps.is_empty())
                    // A rate is shown where one is told.
                    .map_or_else(|| rate(r.imu_hz), |n| format!("{n} DRDY")),
            ),
            (s::telemetry_rays(r.rays.into()), {
                let rpm = units::rpm(r.rpm);
                if r.rpm > 0. {
                    s::telemetry_lidar_active(&rpm)
                } else {
                    s::telemetry_lidar_stopped(&rpm)
                }
            }),
        ]
    }
    pub fn sensor_summary(&self) -> String {
        self.geometry
            .callouts()
            .iter()
            .map(|c| format!("{} {}", c.name, reading(self.live, c.part)))
            .collect::<Vec<_>>()
            .join(", ")
    }
    /// The console's line count, or that no Linux runs.
    pub fn console_count(&self, linux: bool) -> String {
        if linux && self.config.bench() {
            return s::status_not_simulated();
        }
        let console = if linux {
            &self.consoles.linux
        } else {
            &self.consoles.stm
        };
        s::panel_console_count(console.received())
    }
    pub fn cursor_time(&self, review: u64) -> String {
        format!("{:.3} ms", self.timeline_end(review) * 1000.)
    }
    pub fn timeline_end(&self, review: u64) -> f64 {
        review.min(self.ticks().max(self.transfers.newest())) as f64 / HZ
    }
    /// The CSV of the scan, or of the transfers up to `tick`, as a job for a
    /// thread of its own: the window only hands over a copy.
    pub fn csv(
        &self,
        rays: bool,
        mcu: bool,
        linux: bool,
        tick: u64,
    ) -> Box<dyn FnOnce() -> String + Send> {
        if rays {
            let rays = self.rays.clone();
            return Box::new(move || {
                let mut s = String::from("bin,tick,start_x_m,start_y_m,end_x_m,end_y_m,range_m\n");
                for r in &rays {
                    let ([a, b, _], [c, d, _]) = (r.from, r.to);
                    s += &format!(
                        "{},{},{a},{b},{c},{d},{}\n",
                        r.bin,
                        crate::ticks(r.ns),
                        r.metres
                    );
                }
                s
            });
        }
        let events = self.transfers.events.clone();
        let gaps = self.transfers.gaps.clone();
        Box::new(move || {
            crate::transfers::csv(
                events
                    .iter()
                    .filter(|e| e.0 <= tick && if e.1 >= 10 { linux } else { mcu }),
                &gaps,
                tick,
            )
        })
    }
    pub fn active_rays(&self) -> impl Iterator<Item = &RayRow> {
        self.rays.iter().filter(move |ray| {
            self.live
                .ns
                .checked_sub(ray.ns)
                .is_some_and(|age| age <= 500_000_000)
        })
    }
    pub fn scope_summary(&self, laser: bool) -> String {
        if laser {
            return format!(
                "{} rpm   ·   {}",
                units::rpm(self.live.rpm),
                s::inspector_current_rays(self.active_rays().count() as u64)
            );
        }
        let m = &self.map;
        if m.grid.is_empty() {
            return s::map_waiting();
        }
        let fit = if m.fitted() {
            s::map_fit(
                &format!("{:.2}", m.head.rms * 100.),
                &format!("{:.2}", m.head.peak * 100.),
            )
        } else {
            m.unfitted()
        };
        format!(
            "{}   ·   {fit}",
            s::map_size(
                &m.head.width.to_string(),
                &m.head.height.to_string(),
                m.head.pairs.into()
            )
        )
    }
}

/// Where panes turned the light of `ray`, and after that where it really
/// ended: the mirrored part to draw, starting where the straight part stops.
/// Empty for a ray that went straight, which stops at `ray.to`.
pub fn mirrored(ray: &RayRow) -> &[[f64; 3]] {
    match ray.turns {
        0 => &[],
        turns => &ray.path[..ray.path.len().min(turns as usize + 1)],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::strings as s;
    #[test]
    fn measured_pending_absent_and_unknown_are_distinct() {
        let mut row = LiveRow {
            sequence: 1,
            flags: 1 << 8,
            ..LiveRow::default()
        };
        assert_eq!(reading(row, Part::Cliff(0)), s::sensor_value_no_signal());
        assert_eq!(reading(row, Part::Cliff(1)), s::sensor_value_not_modelled());
        assert_eq!(Signals::from(&row).dock, [0; 4]);
        row.flags |= 1 << 6 | 1 << 4 | 1 << 13 | 1 << 14 | 1 << 29 | 1 << 12 | 5 << 16;
        row.cliff_adc[0] = 318;
        row.raw_gyro[2] = 500;
        assert_eq!(Signals::from(&row).dock, [2, 1, 1, 2]);
        assert_eq!(reading(row, Part::Cliff(0)), "ADC 318");
        assert_eq!(reading(row, Part::Dock), "5 · 0 · 0");
        assert!(reading(row, Part::Imu).ends_with("rad/s"));
        row.cliff = 1;
        assert_eq!(reading(row, Part::Cliff(0)), s::sensor_value_drop());
        row.sequence = 0;
        assert_eq!(reading(row, Part::Cliff(0)), s::sensor_value_no_signal());
    }
    #[test]
    fn two_counts_fit_a_card_however_long_the_run() {
        assert_eq!(short_count(999_999), "999999");
        assert_eq!(short_count(1_234_567), "1.23 M");
        assert!(short_count(99_999_999).len() <= "100.00 M".len());
    }
}
