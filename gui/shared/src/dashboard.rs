// SPDX-License-Identifier: Apache-2.0
//! Derived presentation data. OS front ends own widgets, never the wire format or telemetry history.
use crate::strings as s;
use crate::{channel_name, desktop::Floor, geometry::Part, readings::reading, Session, HZ};
pub const SPEEDS: [f64; 5] = [0.25, 0.5, 1., 2., 4.];
pub const SPANS: [f64; 6] = [0.001, 0.005, 0.02, 0.1, 1., 10.];
pub fn tile_titles() -> [String; 6] {
    [
        s::telemetry_position(),
        s::telemetry_velocity(),
        s::telemetry_wheel_pwm(),
        s::telemetry_encoders(),
        s::telemetry_imu("SPI2"),
        s::telemetry_lidar(),
    ]
}
impl Session {
    pub fn stop(&mut self) {
        self.send("quit");
    }
    pub fn set_speed(&mut self, index: usize) {
        if let Some(&v) = SPEEDS.get(index) {
            if !self.config.board() && self.speed != v {
                self.speed = v;
                if !self.config.bench() {
                    self.send(&format!("speed {v}"));
                }
            }
        }
    }
    pub fn refresh_floor(&mut self, f: Floor, tick: u64) {
        if f.map == 3 {
            self.request_reference()
        }
        if f.coverage {
            self.view.coverage(tick)
        }
    }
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
    pub fn status_line(&self) -> String {
        let t = self.live.ticks;
        let ms = t / (HZ as u64 / 1000);
        format!(
            "{}   ·   T+{:02}:{:02}.{:03}   ·   {} {}   ·   {}",
            self.phase(),
            ms / 60000,
            ms / 1000 % 60,
            ms % 1000,
            s::mcu_tick(),
            t,
            self.mode_name()
        )
    }
    pub fn sync_line(&self) -> String {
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
            let mark = if self.linux.is_empty() { "…" } else { "✓" };
            parts.push(format!("{mark} {}", s::term_linux_cpu()));
        }
        let multiplier = format!("{:.2}×", self.speed);
        if let Some(speed) = self.core.get("run_speed") {
            parts.push(speed.clone())
        } else if !self.config.board() {
            parts.push(multiplier)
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
                format!("{:.2} · {:.2} m", r.x, r.y),
                s::telemetry_yaw(&format!("{:.1}", r.yaw.to_degrees())),
            ),
            (
                format!("{:.1} mm/s", r.velocity * 1000.),
                format!("{:.2} rad/s", r.angular),
            ),
            (
                format!("{:.1} / {:.1} %", r.duty_l * 100., r.duty_r * 100.),
                s::telemetry_left_right(),
            ),
            (format!("{} / {}", r.left, r.right), s::telemetry_pulses()),
            (
                reading(r, Part::Imu),
                self.bench["edges"]
                    .as_u64()
                    // A count is only true if the run was recorded throughout.
                    .filter(|_| self.gaps.is_empty())
                    .map_or_else(|| format!("{} Hz", r.imu_hz), |n| format!("{n} DRDY")),
            ),
            (s::telemetry_rays(r.rays.into()), {
                let hz = format!("{:.1}", r.rpm / 60.);
                if r.rpm > 0. {
                    s::telemetry_lidar_active(&hz)
                } else {
                    s::telemetry_lidar_stopped(&hz)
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
    pub fn register(&self, n: usize) -> String {
        self.bench["regs"][n]
            .as_u64()
            .map(|x| format!("0x{x:08X}"))
            .unwrap_or_else(|| "—".into())
    }
    pub fn processor(&self) -> Vec<(String, String)> {
        let mut v = vec![
            (s::mcu_engine(), self.mode_name()),
            (s::mcu_clock(), format!("{} MHz", HZ as u64 / 1000000)),
            (s::mcu_tick(), self.live.ticks.to_string()),
            (s::sensor_imu(), format!("{} Hz", self.live.imu_hz)),
        ];
        if self.config.bench() || self.config.board() {
            v.extend([
                ("PC".into(), self.register(15)),
                ("SP".into(), self.register(13)),
                ("LR".into(), self.register(14)),
            ]);
            if self.has_registers() {
                v.extend([
                    ("xPSR".into(), self.register(16)),
                    ("IPSR".into(), self.register(19)),
                    ("PRIMASK".into(), self.register(17)),
                ]);
            }
            if let Some(value) = self.bench["vtor"].as_u64() {
                v.push(("VTOR".into(), format!("0x{value:08X}")));
            }
        } else {
            let r = self.live;
            v.extend([
                (s::sensor_lidar(), s::telemetry_rays(r.rays.into())),
                (format!("{} L", s::telemetry_encoders()), r.left.to_string()),
                (
                    format!("{} R", s::telemetry_encoders()),
                    r.right.to_string(),
                ),
            ]);
        }
        v
    }
    pub fn has_registers(&self) -> bool {
        self.bench["regs"].is_array()
    }
    pub fn register_dump(&self) -> String {
        let names = [
            "R0", "R1", "R2", "R3", "R4", "R5", "R6", "R7", "R8", "R9", "R10", "R11", "R12", "SP",
            "LR", "PC", "xPSR", "PRIMASK", "CONTROL", "IPSR", "MSP", "PSP", "BASEPRI",
        ];
        let mut rows = names
            .iter()
            .enumerate()
            .map(|(i, k)| format!("{k:12}  {}", self.register(i)))
            .collect::<Vec<_>>();
        for (key, label) in [
            ("vtor", "VTOR".to_owned()),
            ("replies", s::mcu_report_replies()),
            ("dataBytes", s::mcu_report_imu_bytes()),
            ("edges", "DRDY".to_owned()),
        ] {
            if let Some(v) = self.bench[key].as_u64() {
                rows.push(format!("{label:12}  {v}"));
            }
        }
        rows.join("\n")
    }
    pub fn console_count(&self, linux: bool) -> String {
        if linux {
            s::panel_console_count(self.linux.len() as u64)
        } else {
            s::panel_console_count(self.stm.len() as u64)
        }
    }
    pub fn transfers(&self, bus: usize) -> String {
        let mut rows = vec![format!(
            "{}   ·   {}",
            channel_name(bus),
            s::latest_events(self.counts[bus] as u64)
        )];
        if bus == 2 || bus == 3 {
            rows.push(format!("RX · CH6    {:>14} B", self.counts[3]));
            rows.push(format!("TX · CH7    {:>14} B", self.counts[2]));
            if let Some(n) = self.bench["replies"].as_u64() {
                rows.push(format!("{:<11}{n:>15}", s::mcu_report_replies()))
            }
            if let Some(v) = self.bench["version"].as_bool() {
                let state = if v {
                    s::mcu_report_received()
                } else {
                    s::mcu_report_pending()
                };
                rows.push(format!("{:<11}{state:>15}", s::mcu_report_version()))
            }
        } else if matches!(bus, 4 | 5) {
            for (name, k) in [
                (s::mcu_report_imu_bytes(), "dataBytes"),
                ("DRDY".to_owned(), "edges"),
            ] {
                if let Some(v) = self.bench[k].as_u64() {
                    rows.push(format!("{name:<12}{v:>14}"))
                }
            }
        }
        if self.config.bench() {
            let offset = match bus {
                1 => Some(0),
                2 | 3 => Some(5),
                4 | 5 => Some(10),
                _ => None,
            };
            if let Some(i) = offset {
                if let Some(sr) = self.bench["peripherals"][i].as_u64() {
                    rows.push(format!("SR              0x{sr:08X}"))
                }
            }
        }
        rows.push(format!(
            "{:<11}{:>15}",
            s::mcu_report_tick(),
            self.live.ticks
        ));
        if self.counts[bus] == 0 {
            rows.push(s::mcu_latest_waiting())
        } else {
            rows.extend(
                self.recent(bus)
                    .lines()
                    .skip(1)
                    .take(8usize.saturating_sub(rows.len()))
                    .map(str::to_owned),
            )
        }
        rows.join("\n")
    }
    pub fn cursor_time(&self, review: u64) -> String {
        format!("{:.3} ms", self.timeline_end(review) * 1000.)
    }
    pub fn timeline_end(&self, review: u64) -> f64 {
        review.min(
            self.live
                .ticks
                .max(self.events.back().map(|e| e.0).unwrap_or(0)),
        ) as f64
            / HZ
    }
}
