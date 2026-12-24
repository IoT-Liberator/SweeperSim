// SPDX-License-Identifier: Apache-2.0
//! A run's values as the apps print them. Front ends own widgets, never the wire format.
use crate::strings as s;
use crate::units;
use crate::{geometry::Part, timeline::channel_name, Live, Session, HZ};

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
pub fn reading(r: Live, part: Part) -> String {
    let Some(s) = r.signals() else {
        return s::sensor_value_no_signal();
    };
    match part {
        Part::Cliff(i @ 0..4) => match s.cliff[i] {
            0 => s::sensor_value_not_modelled(),
            1 => s::sensor_value_no_signal(),
            3 => s::sensor_value_drop(),
            _ if s.cliff_adc != 0 => format!("ADC {}", [r.fl, r.fr, r.sl, r.sr][i]),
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
        Part::Wheel(i) => format!("{} %", units::percent([r.duty_l, r.duty_r][i])),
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
                format!("{} · {} m", units::metres(r.x), units::metres(r.y)),
                s::telemetry_yaw(&units::degrees(r.yaw)),
            ),
            (
                format!("{} mm/s", units::millimetres_per_second(r.velocity)),
                format!("{} rad/s", units::radians_per_second(r.angular)),
            ),
            (
                format!(
                    "{} / {} %",
                    units::percent(r.duty_l),
                    units::percent(r.duty_r)
                ),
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
    pub fn report(&self, tab: u32, tick: u64) -> String {
        let r = self.live;
        let p = self.view.cursor(tick);
        let t = self.view.truth;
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
                        p.angle_l.to_degrees() % 360.,
                        p.angle_r.to_degrees() % 360.,
                    ),
                    (
                        s::inspector_label_speed() + " rad/s",
                        2,
                        p.speed_l,
                        p.speed_r,
                    ),
                    (s::inspector_label_load() + " N", 3, p.load_l, p.load_r),
                    (
                        s::inspector_label_springs() + " mm",
                        3,
                        p.spring_l * 1e3,
                        p.spring_r * 1e3,
                    ),
                ];
                format!(
                    "T+{:.4} s  ·  {}   {}\n\n{}\n\n{:14}{:>7}{:>10}\n{}",
                    p.ticks as f64 / HZ,
                    s::physics_samples(self.view.stats.count.into()),
                    s::physics_samples_lost(self.view.stats.dropped.into()),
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
                    format!("{}   {} m", units::metres(r.x), units::metres(r.y)),
                ),
                (
                    s::inspector_label_heading(),
                    format!("{}°", units::degrees(r.yaw)),
                ),
                (
                    s::inspector_label_velocity(),
                    format!("{} mm/s", units::millimetres_per_second(r.velocity)),
                ),
                (
                    s::inspector_label_yaw_rate(),
                    format!("{} rad/s", units::radians_per_second(r.angular)),
                ),
                (
                    s::inspector_label_wheel_pwm(),
                    format!(
                        "{} / {} %",
                        units::percent(r.duty_l),
                        units::percent(r.duty_r)
                    ),
                ),
                (
                    s::inspector_label_rims(),
                    format!(
                        "{} / {} mm/s",
                        units::millimetres_per_second(r.rim_l),
                        units::millimetres_per_second(r.rim_r)
                    ),
                ),
                (
                    s::inspector_label_encoders(),
                    format!("{} / {}", r.left, r.right),
                ),
                (s::inspector_label_travel(), format!("{:.3} m", r.travel)),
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
                        format!("{} {} {}", r.gx, r.gy, r.gz)
                    ),
                    (
                        s::inspector_label_acceleration(),
                        format!("{} {} {}", r.ax, r.ay, r.az)
                    ),
                    (
                        s::inspector_label_body(),
                        format!("{:.2} {:.2} {:.2} m/s²", p.ax, p.ay, p.az)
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
                        format!("{}°", units::degrees(t.head + t.yaw))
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
                let e = self.view.electrical;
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
            if let Some(bench) = &self.bench_view {
                return bench.csv();
            }
            let mut s = String::from("bin,tick,start_x_m,start_y_m,end_x_m,end_y_m,range_m\n");
            for r in self.rays.values() {
                let [a, b, c, d, e] = r.points;
                s += &format!("{},{},{a},{b},{c},{d},{e}\n", r.bin, r.tick);
            }
            s
        } else {
            crate::trace::csv(
                self.events
                    .iter()
                    .filter(|e| e.0 <= tick && if e.1 >= 10 { linux } else { mcu }),
            )
        }
    }
}
impl Session {
    pub fn active_rays(&self) -> impl Iterator<Item = &crate::Ray> {
        self.rays.values().filter(move |ray| {
            self.live
                .ticks
                .checked_sub(ray.tick)
                .is_some_and(|age| age <= crate::HZ as u64 / 2)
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
        let m = self.view.map;
        if self.view.grid.is_empty() {
            return s::map_waiting();
        }
        let fit = if m.flags & 4 != 0 {
            s::map_fit(
                &format!("{:.2}", m.rms * 100.),
                &format!("{:.2}", m.peak * 100.),
            )
        } else {
            s::map_move_further()
        };
        format!(
            "{}   ·   {fit}",
            s::map_size(&m.width.to_string(), &m.height.to_string(), m.pairs.into())
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::strings as s;
    #[test]
    fn measured_pending_absent_and_unknown_are_distinct() {
        assert_eq!(size_of::<crate::Signals>(), 208);
        assert_eq!(size_of::<Live>(), 184);
        let mut row = Live {
            abi: 1,
            size: 184,
            sequence: 1,
            flags: 1 << 8,
            ..Live::default()
        };
        assert_eq!(reading(row, Part::Cliff(0)), s::sensor_value_no_signal());
        assert_eq!(reading(row, Part::Cliff(1)), s::sensor_value_not_modelled());
        assert_eq!(row.signals().unwrap().dock, [0; 4]);
        row.flags |= 1 << 6 | 1 << 4 | 1 << 13 | 1 << 14 | 1 << 29 | 1 << 12 | 5 << 16;
        row.fl = 318;
        row.gz = 500;
        assert_eq!(row.signals().unwrap().dock, [2, 1, 1, 2]);
        assert_eq!(reading(row, Part::Cliff(0)), "ADC 318");
        assert_eq!(reading(row, Part::Dock), "5 · 0 · 0");
        assert!(reading(row, Part::Imu).ends_with("rad/s"));
        row.cliff = 1;
        assert_eq!(reading(row, Part::Cliff(0)), s::sensor_value_drop());
        row.size = 0;
        assert!(row.signals().is_none());
    }
}
