// SPDX-License-Identifier: Apache-2.0
//! A run's values as the apps print them. Front ends own widgets, never the wire format.
use crate::strings as s;
use crate::units;
use crate::{
    geometry::{Drawn, Part},
    speed,
    timeline::channel_name,
    Session, HZ,
};
use sweepersim_engine::{
    host::{LiveRow, RayRow, MCU_VERSION},
    view::Signals,
};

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
/// Labelled values, one on a line.
fn rows(rows: &[(String, String)]) -> String {
    rows.iter()
        .map(|(label, value)| format!("{label:13}{value}"))
        .collect::<Vec<_>>()
        .join("\n")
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
            (
                format!("{} / {}", r.pulses[0], r.pulses[1]),
                s::telemetry_pulses(),
            ),
            (
                reading(r, Part::Imu),
                self.bench_figure(self.mcu.imu_edges)
                    // A count is only true if the run was recorded throughout.
                    .filter(|_| self.transfers.gaps.is_empty())
                    .map_or_else(|| format!("{} Hz", r.imu_hz), |n| format!("{n} DRDY")),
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
    /// A figure of the MCU alone, once it has told any.
    fn bench_figure(&self, value: u64) -> Option<u64> {
        self.has_registers().then_some(value)
    }
    /// The register named `name`, as the engine names it.
    fn value(&self, name: &str) -> Option<u64> {
        self.registers
            .iter()
            .find(|row| row.name.split(|&b| b == 0).next() == Some(name.as_bytes()))
            .map(|row| row.value)
    }
    /// The register `name` in hexadecimal.
    pub fn register(&self, name: &str) -> String {
        self.value(name)
            .map(|x| format!("0x{x:08X}"))
            .unwrap_or_else(|| "—".into())
    }
    pub fn processor(&self) -> Vec<(String, String)> {
        let mut v = vec![
            (s::mcu_engine(), self.mode_name()),
            (s::mcu_clock(), format!("{} MHz", HZ as u64 / 1000000)),
            (s::mcu_tick(), self.ticks().to_string()),
            (s::sensor_imu(), format!("{} Hz", self.live.imu_hz)),
        ];
        if self.config.bench() || self.config.board() {
            v.extend([
                ("PC".into(), self.register("pc")),
                ("SP".into(), self.register("sp")),
                ("LR".into(), self.register("lr")),
            ]);
            if self.has_registers() {
                v.extend([
                    ("xPSR".into(), self.register("xpsr")),
                    ("IPSR".into(), self.register("ipsr")),
                    ("PRIMASK".into(), self.register("primask")),
                ]);
            }
            if let Some(value) = self.value("vtor") {
                v.push(("VTOR".into(), format!("0x{value:08X}")));
            }
        } else {
            let r = self.live;
            v.extend([
                (s::sensor_lidar(), s::telemetry_rays(r.rays.into())),
                (
                    format!("{} L", s::telemetry_encoders()),
                    r.pulses[0].to_string(),
                ),
                (
                    format!("{} R", s::telemetry_encoders()),
                    r.pulses[1].to_string(),
                ),
            ]);
        }
        v
    }
    pub fn has_registers(&self) -> bool {
        !self.registers.is_empty()
    }
    pub fn register_dump(&self) -> String {
        const NAMES: [&str; 23] = [
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp",
            "lr", "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri",
        ];
        let mut rows = NAMES
            .iter()
            .map(|&name| {
                let shown = if name == "xpsr" {
                    "xPSR".to_owned()
                } else {
                    name.to_uppercase()
                };
                format!("{shown:12}  {}", self.register(name))
            })
            .collect::<Vec<_>>();
        for (value, label) in [
            (self.value("vtor"), "VTOR".to_owned()),
            (self.bench_figure(self.mcu.replies), s::mcu_report_replies()),
            (
                self.bench_figure(self.mcu.imu_bytes),
                s::mcu_report_imu_bytes(),
            ),
            (self.bench_figure(self.mcu.imu_edges), "DRDY".to_owned()),
        ] {
            if let Some(v) = value {
                rows.push(format!("{label:12}  {v}"));
            }
        }
        rows.join("\n")
    }
    pub fn console_count(&self, linux: bool) -> String {
        if linux {
            s::panel_console_count(self.consoles.linux.len() as u64)
        } else {
            s::panel_console_count(self.consoles.stm.len() as u64)
        }
    }
    pub fn transfers(&self, bus: usize) -> String {
        let mut rows = vec![format!(
            "{}   ·   {}",
            channel_name(bus),
            s::latest_events(self.transfers.counts[bus] as u64)
        )];
        if bus == 2 || bus == 3 {
            rows.push(format!("RX · CH6    {:>14} B", self.transfers.counts[3]));
            rows.push(format!("TX · CH7    {:>14} B", self.transfers.counts[2]));
            if let Some(n) = self.bench_figure(self.mcu.replies) {
                rows.push(format!("{:<11}{n:>15}", s::mcu_report_replies()))
            }
            if let Some(flags) = self.bench_figure(u64::from(self.mcu.flags)) {
                let state = if flags & u64::from(MCU_VERSION) != 0 {
                    s::mcu_report_received()
                } else {
                    s::mcu_report_pending()
                };
                rows.push(format!("{:<11}{state:>15}", s::mcu_report_version()))
            }
        } else if matches!(bus, 4 | 5) {
            for (name, value) in [
                (s::mcu_report_imu_bytes(), self.mcu.imu_bytes),
                ("DRDY".to_owned(), self.mcu.imu_edges),
            ] {
                if let Some(v) = self.bench_figure(value) {
                    rows.push(format!("{name:<12}{v:>14}"))
                }
            }
        }
        if self.config.bench() {
            let port = match bus {
                1 => Some("usart1.sr"),
                2 | 3 => Some("usart2.sr"),
                4 | 5 => Some("spi2.sr"),
                _ => None,
            };
            if let Some(name) = port {
                if let Some(sr) = self.value(name) {
                    rows.push(format!("SR              0x{sr:08X}"))
                }
            }
        }
        rows.push(format!("{:<11}{:>15}", s::mcu_report_tick(), self.ticks()));
        if self.transfers.counts[bus] == 0 {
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
            self.ticks()
                .max(self.transfers.events.back().map(|e| e.0).unwrap_or(0)),
        ) as f64
            / HZ
    }
    pub fn report(&self, tab: u32, tick: u64) -> String {
        let r = self.live;
        let p = self.motion.cursor(tick);
        let t = self.truth;
        match tab {
            0 => {
                let [a, b, c] = [
                    s::inspector_label_pitch(),
                    s::inspector_label_roll(),
                    s::inspector_label_yaw_rate(),
                ];
                let single = [
                    (a, format!("{:8.3}°", p.pitch.to_degrees())),
                    (b, format!("{:8.3}°", p.roll.to_degrees())),
                    (
                        c,
                        format!("{:>8} rad/s", units::radians_per_second(p.yaw_rate)),
                    ),
                    (
                        s::inspector_label_bumper(),
                        format!("{:>8} mm", units::millimetres(p.bumper * 1e3)),
                    ),
                    (
                        s::inspector_label_scanner_cap(),
                        format!("{:>8} mm", units::millimetres(p.cap * 1e3)),
                    ),
                    (
                        s::inspector_label_castor(),
                        format!("{:8.3}°", p.swivel.to_degrees()),
                    ),
                    (
                        s::inspector_label_roller(),
                        format!("{:8.3}°", p.roller.to_degrees().rem_euclid(360.)),
                    ),
                    (
                        s::inspector_label_lidar(),
                        format!("{:>8} rpm", units::rpm(p.rpm)),
                    ),
                ];
                let pairs = [
                    (
                        s::inspector_label_angle() + " °",
                        2,
                        p.angle[0].to_degrees() % 360.,
                        p.angle[1].to_degrees() % 360.,
                    ),
                    (
                        s::inspector_label_speed() + " rad/s",
                        2,
                        p.speed[0],
                        p.speed[1],
                    ),
                    (s::inspector_label_load() + " N", 3, p.load[0], p.load[1]),
                    (
                        s::inspector_label_springs() + " mm",
                        3,
                        p.suspension[0] * 1e3,
                        p.suspension[1] * 1e3,
                    ),
                ];
                format!(
                    "T+{:.4} s  ·  {}   {}\n\n{}\n\n{:14}{:>7}{:>10}\n{}",
                    p.ns as f64 / 1e9,
                    s::physics_samples(self.motion.stats().count.into()),
                    s::physics_samples_lost(self.lost.into()),
                    rows(&single),
                    "",
                    s::inspector_label_left(),
                    s::inspector_label_right(),
                    pairs
                        .map(|(name, digits, l, r)| format!("{name:14}{l:9.digits$} {r:9.digits$}"))
                        .join(
                            "
"
                        )
                )
            }
            1 => rows(&[
                (
                    s::inspector_label_position(),
                    format!(
                        "{}   {} m",
                        units::metres(r.pose[0]),
                        units::metres(r.pose[1])
                    ),
                ),
                (
                    s::inspector_label_heading(),
                    format!("{}°", units::degrees(r.pose[2])),
                ),
                (
                    s::inspector_label_velocity(),
                    format!("{} mm/s", units::millimetres_per_second(r.velocity[0])),
                ),
                (
                    s::inspector_label_yaw_rate(),
                    format!("{} rad/s", units::radians_per_second(r.velocity[1])),
                ),
                (
                    s::inspector_label_wheel_pwm(),
                    format!(
                        "{} / {} %",
                        units::percent(r.duty[0]),
                        units::percent(r.duty[1])
                    ),
                ),
                (
                    s::inspector_label_rims(),
                    format!(
                        "{} / {} mm/s",
                        units::millimetres_per_second(r.rim[0]),
                        units::millimetres_per_second(r.rim[1])
                    ),
                ),
                (
                    s::inspector_label_encoders(),
                    format!("{} / {}", r.pulses[0], r.pulses[1]),
                ),
                (s::inspector_label_travel(), format!("{:.3} m", r.travel_mm)),
                (
                    s::inspector_label_lidar(),
                    format!("{} rpm", units::rpm(r.rpm)),
                ),
            ]),
            2 => format!(
                "IMU {} Hz\n{}",
                r.imu_hz,
                rows(&[
                    (
                        s::inspector_label_gyroscope(),
                        format!("{} {} {}", r.raw_gyro[0], r.raw_gyro[1], r.raw_gyro[2])
                    ),
                    (
                        s::inspector_label_acceleration(),
                        format!("{} {} {}", r.raw_accel[0], r.raw_accel[1], r.raw_accel[2])
                    ),
                    (
                        s::inspector_label_body(),
                        format!("{:.2} {:.2} {:.2} m/s²", p.accel[0], p.accel[1], p.accel[2])
                    ),
                    (
                        s::inspector_label_lidar(),
                        format!(
                            "{} rpm · {}",
                            units::rpm(r.rpm),
                            s::telemetry_rays(r.rays.into())
                        )
                    ),
                    (s::inspector_label_scan_batches(), self.scans.to_string()),
                    (
                        s::inspector_label_bearing(),
                        format!("{}°", units::degrees(t.head + t.pose[2]))
                    ),
                    (s::inspector_label_plane(), format!("{:.4} m", t.scanner_z)),
                    (
                        s::inspector_label_bin(),
                        format!("{:.1} / {}", t.bin, t.bins)
                    )
                ])
            ),
            3 => self
                .geometry
                .callouts()
                .iter()
                .map(|c| format!("{:20}  {}\n", c.name, reading(r, c.part)))
                .collect(),
            4 => {
                if self.config.bench() {
                    self.register_dump()
                } else if self.core.is_empty() {
                    s::inspector_no_counters()
                } else {
                    self.core
                        .iter()
                        .map(|(k, v)| format!("{k:20}  {v}\n"))
                        .collect()
                }
            }
            _ => {
                if !self.capture.power {
                    return s::inspector_new_recording();
                }
                let e = self.power.latest;
                let v = e.values;
                let mut txt = format!(
                    "{} {} · {} · T+{:.3} s",
                    s::inspector_power_epoch(),
                    e.epoch,
                    s::physics_samples(e.count.into()),
                    e.tick as f64 / HZ
                );
                if e.available & 1 != 0 {
                    txt += &format!(
                        "\n{:12}{} / {} %",
                        s::inspector_label_wheel_pwm(),
                        units::percent(v[0].into()),
                        units::percent(v[1].into())
                    );
                    if e.flags & 1 != 0 {
                        txt += &format!("\n{:12}{:.0} Hz", s::inspector_power_fan(), v[10]);
                    }
                    if e.flags & 2 != 0 {
                        txt += &format!("\n{:12}{:.3} A", s::inspector_power_motor_load(), v[11]);
                    }
                    if e.flags & 8 != 0 {
                        txt += &format!(
                            "\n{:12}{:.2} V   {:.3} A   {:.1} %\n{:12}{:.2} V   {:.3} A\n",
                            s::inspector_power_battery(),
                            v[12],
                            v[13],
                            v[14] * 100.,
                            s::inspector_power_dock_input(),
                            v[15],
                            v[16]
                        );
                        for (i, key) in [
                            (4, s::inspector_power_seated()),
                            (5, s::inspector_power_rated()),
                            (6, s::inspector_power_gate()),
                            (7, s::inspector_power_pilot()),
                            (9, s::inspector_power_cut()),
                        ] {
                            txt += &format!(
                                "{key} {}  ",
                                if e.flags & (1 << i) != 0 {
                                    s::inspector_power_on()
                                } else {
                                    s::inspector_power_off()
                                }
                            );
                        }
                        if e.flags & 256 != 0 {
                            txt += &format!("\n{:12}{:.2} V", s::inspector_power_detector(), v[17]);
                        }
                    }
                }
                for (i, m) in e.compass.iter().enumerate() {
                    txt += &format!("\n\nQMC {i}  ");
                    if e.available & (2 << i) == 0 {
                        txt += &s::inspector_power_no_reads();
                        continue;
                    }
                    txt += &format!(
                        "0x{:02X} · MCU {:.3} s · AP {:.3} s\n",
                        m.addr,
                        m.tick as f64 / HZ,
                        m.ap as f64 / 24e6
                    );
                    if m.meta & 64 != 0 {
                        txt += &s::inspector_power_self_test()
                    } else if m.meta & 2 != 0 {
                        txt += &s::inspector_power_overflow()
                    } else if m.meta & 99 == 33 {
                        txt += &format!(
                            "XYZ  {:.2}  {:.2}  {:.2} µT",
                            m.x as f64 / m.gain,
                            m.y as f64 / m.gain,
                            m.z as f64 / m.gain
                        );
                    } else {
                        txt += &s::inspector_power_no_fresh_field()
                    }
                    txt += &format!("\n{}  {}  {}  {}", s::inspector_power_raw(), m.x, m.y, m.z);
                }
                txt
            }
        }
    }
    pub fn csv(&self, rays: bool, mcu: bool, linux: bool, tick: u64) -> String {
        if rays {
            let mut s = String::from("bin,tick,start_x_m,start_y_m,end_x_m,end_y_m,range_m\n");
            for r in &self.rays {
                let ([a, b], [c, d]) = (r.from, r.to);
                s += &format!(
                    "{},{},{a},{b},{c},{d},{}\n",
                    r.bin,
                    crate::ticks(r.ns),
                    r.metres
                );
            }
            s
        } else {
            crate::transfers::csv(
                self.transfers
                    .events
                    .iter()
                    .filter(|e| e.0 <= tick && if e.1 >= 10 { linux } else { mcu }),
            )
        }
    }
}
impl Session {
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
                "{} rpm   ·   {}   ·   {}",
                units::rpm(self.live.rpm),
                s::inspector_current_rays(self.active_rays().count() as u64),
                s::inspector_scans(self.scans as u64)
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
            s::map_move_further()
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
}
