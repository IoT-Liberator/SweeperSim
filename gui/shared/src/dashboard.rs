// SPDX-License-Identifier: Apache-2.0
//! Derived presentation data. OS front ends own widgets, never the wire format or telemetry history.
use crate::{
    desktop::Floor,
    readings::{readings, SENSORS},
    Session, CHANNELS, HZ,
};
pub const SPEEDS: [f64; 5] = [0.25, 0.5, 1., 2., 4.];
pub const SPANS: [f64; 6] = [0.001, 0.005, 0.02, 0.1, 1., 10.];
pub const TILES: [&str; 6] = [
    "Position",
    "Speed",
    "Wheel PWM",
    "Encoders",
    "IMU · SPI2",
    "LiDAR",
];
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
    pub fn phase(&self) -> &'static str {
        if !self.running() {
            "Stopped"
        } else if self.stopping {
            "Stopping"
        } else if self.paused {
            "Paused"
        } else {
            "Running"
        }
    }
    pub fn mode_name(&self) -> &'static str {
        if self.config.board() {
            "STM32 · R16"
        } else if self.config.bench() {
            "STM32 bench"
        } else {
            "Native MCU"
        }
    }
    pub fn status_line(&self) -> String {
        let t = self.live.ticks;
        let ms = t / (HZ as u64 / 1000);
        format!(
            "{}   ·   T+{:02}:{:02}.{:03}   ·   Tick {}   ·   {}",
            self.phase(),
            ms / 60000,
            ms / 1000 % 60,
            ms % 1000,
            t,
            self.mode_name()
        )
    }
    pub fn sync_line(&self) -> String {
        let mut parts = vec![];
        if self.live.sequence != 0 {
            parts.push("✓ Rapier");
        }
        if self.config.bench() || self.config.board() {
            parts.push("STM32")
        } else {
            parts.push(self.mode_name())
        }
        if self.config.board() {
            parts.push(if self.linux.is_empty() {
                "Linux …"
            } else {
                "✓ Linux"
            });
        }
        let multiplier = format!("{:.2}×", self.speed);
        if let Some(s) = self.core.get("Run speed") {
            parts.push(s)
        } else if !self.config.board() {
            parts.push(&multiplier)
        }
        if let Some(s) = self.core.get("Clock gap") {
            parts.push(s)
        }
        parts.join("   ")
    }
    pub fn hud(&self) -> String {
        let r = self.live;
        let name = self.plan.name.as_deref().unwrap_or("Scene");
        let zones = self
            .plan
            .segments
            .as_ref()
            .map_or(String::new(), |v| format!("{} zones   ·   ", v.len()));
        format!(
            "{}   ·   {}\nX {:.2}    Y {:.2} m    Yaw {:.1}°\nGround truth   ·   {}{:.1} cm grid",
            name,
            self.phase(),
            r.x,
            r.y,
            r.yaw.to_degrees(),
            zones,
            self.plan.cell * 100.
        )
    }
    pub fn tiles(&self) -> [(String, String); 6] {
        let r = self.live;
        if r.sequence == 0 {
            return std::array::from_fn(|_| ("—".into(), "No sample".into()));
        }
        [
            (
                format!("{:.2} · {:.2} m", r.x, r.y),
                format!("Yaw {:.1}°", r.yaw.to_degrees()),
            ),
            (
                format!("{:.1} mm/s", r.velocity * 1000.),
                format!("{:.2} rad/s", r.angular),
            ),
            (
                format!("{:.1} / {:.1} %", r.duty_l * 100., r.duty_r * 100.),
                "Left / right".into(),
            ),
            (format!("{} / {}", r.left, r.right), "Pulses".into()),
            (
                readings(r)[4].clone(),
                self.bench["edges"]
                    .as_u64()
                    // A count is only true if the run was recorded throughout.
                    .filter(|_| self.gaps.is_empty())
                    .map_or_else(|| format!("{} Hz", r.imu_hz), |n| format!("{n} DRDY")),
            ),
            (
                format!("{} rays", r.rays),
                format!(
                    "{:.1} Hz · {}",
                    r.rpm / 60.,
                    if r.rpm > 0. { "active" } else { "idle" }
                ),
            ),
        ]
    }
    pub fn sensor_summary(&self) -> String {
        SENSORS
            .iter()
            .zip(readings(self.live))
            .map(|(n, v)| format!("{n} {v}"))
            .collect::<Vec<_>>()
            .join(", ")
    }
    pub fn register(&self, n: usize) -> String {
        self.bench["regs"][n]
            .as_u64()
            .map(|x| format!("0x{x:08X}"))
            .unwrap_or_else(|| "—".into())
    }
    pub fn processor(&self) -> Vec<(&'static str, String)> {
        let mut v = vec![
            ("Engine", self.mode_name().into()),
            ("Clock", format!("{} MHz", HZ as u64 / 1000000)),
            ("Tick", self.live.ticks.to_string()),
            ("IMU", format!("{} Hz", self.live.imu_hz)),
        ];
        if self.config.bench() || self.config.board() {
            v.extend([
                ("PC", self.register(15)),
                ("SP", self.register(13)),
                ("LR", self.register(14)),
            ]);
            if self.has_registers() {
                v.extend([
                    ("xPSR", self.register(16)),
                    ("IPSR", self.register(19)),
                    ("PRIMASK", self.register(17)),
                ]);
            }
            if let Some(value) = self.bench["vtor"].as_u64() {
                v.push(("VTOR", format!("0x{value:08X}")));
            }
        } else {
            let r = self.live;
            v.extend([
                ("LiDAR", format!("{} rays", r.rays)),
                ("Encoder L", r.left.to_string()),
                ("Encoder R", r.right.to_string()),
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
            ("vtor", "VTOR"),
            ("replies", "Replies"),
            ("dataBytes", "IMU bytes"),
            ("edges", "DRDY"),
        ] {
            if let Some(v) = self.bench[key].as_u64() {
                rows.push(format!("{label:12}  {v}"));
            }
        }
        rows.join("\n")
    }
    pub fn console_count(&self, linux: bool) -> String {
        if linux {
            format!("R16  ·  {} lines", self.linux.len())
        } else {
            format!("MCU  ·  {} lines", self.stm.len())
        }
    }
    pub fn transfers(&self, bus: usize) -> String {
        let mut rows = vec![format!(
            "{}   ·   {} events",
            CHANNELS[bus], self.counts[bus]
        )];
        if bus == 2 || bus == 3 {
            rows.push(format!("RX · CH6    {:>14} B", self.counts[3]));
            rows.push(format!("TX · CH7    {:>14} B", self.counts[2]));
            if let Some(n) = self.bench["replies"].as_u64() {
                rows.push(format!("Replies    {n:>15}"))
            }
            if let Some(v) = self.bench["version"].as_bool() {
                rows.push(format!(
                    "Version    {:>15}",
                    if v { "Received" } else { "Pending" }
                ))
            }
        } else if matches!(bus, 4 | 5) {
            for (name, k) in [("IMU bytes", "dataBytes"), ("DRDY", "edges")] {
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
        rows.push(format!("MCU tick   {:>15}", self.live.ticks));
        if self.counts[bus] == 0 {
            rows.push("Waiting for transfers".into())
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
