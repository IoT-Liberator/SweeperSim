// SPDX-License-Identifier: Apache-2.0
//! The text of the inspector's six tabs.
use crate::{geometry::Drawn, readouts::reading, strings as s, units, Session, HZ};

/// Labelled values, one on a line.
fn rows(rows: &[(String, String)]) -> String {
    rows.iter()
        .map(|(label, value)| format!("{label:13}{value}"))
        .collect::<Vec<_>>()
        .join("\n")
}
impl Session {
    /// What was lost beside the physics samples, if anything was.
    fn lost_events(&self) -> String {
        match self.events_lost {
            0 => String::new(),
            n => format!("   {}", s::inspector_events_lost(n)),
        }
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
                    "T+{:.4} s  ·  {}   {}{}\n\n{}\n\n{:14}{:>7}{:>10}\n{}",
                    p.ns as f64 / 1e9,
                    s::physics_samples(self.motion.stats().count.into()),
                    s::physics_samples_lost(self.samples_lost.into()),
                    self.lost_events(),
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
                (
                    s::inspector_label_travel(),
                    format!("{} mm", units::millimetres(r.travel_mm)),
                ),
                (
                    s::inspector_label_lidar(),
                    format!("{} rpm", units::rpm(r.rpm)),
                ),
            ]),
            2 => format!(
                "{}\n{}",
                format!("IMU {}", crate::readouts::rate(r.imu_hz)).trim_end(),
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
                    "{} {} · {} · {} T+{:.3} s",
                    s::inspector_power_epoch(),
                    e.epoch,
                    s::physics_samples(e.count.into()),
                    s::term_mcu(),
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
}
