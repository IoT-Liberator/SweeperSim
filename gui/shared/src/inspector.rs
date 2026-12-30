// SPDX-License-Identifier: Apache-2.0
//! The text of the inspector's pages, in the order of data/controls.json. The
//! Mac app has the same rules in Swift (`session/InspectorPages.swift`), and
//! `data/inspector-sample.json` holds both to the same pages.
use crate::{
    choices,
    column::{self, reading, Joint},
    geometry::Drawn,
    strings as s, units, Session, HZ,
};
use std::collections::BTreeMap;
use sweepersim_engine::{
    host::{LiveRow, PhysicsRow, TruthRow},
    view::{Electrical, Signals},
};

/// Labelled values, one on a line.
fn rows(rows: &[(String, String)]) -> String {
    rows.iter()
        .map(|(label, value)| format!("{label:13}{value}"))
        .collect::<Vec<_>>()
        .join("\n")
}

/// The joints at a step of the physics, under how much of the run it holds.
fn chassis_page(count: u64, lost: u64, events: u64, p: &PhysicsRow, lidar: bool) -> String {
    let events = match events {
        0 => String::new(),
        n => format!("   {}", s::inspector_events_lost(n)),
    };
    let held = format!(
        "T+{:.4} s\n{}   {}{events}",
        p.ns as f64 / 1e9,
        s::physics_samples(count),
        s::physics_samples_lost(lost),
    );
    if count == 0 {
        return format!("{held}\n\n{}", s::sensor_value_no_signal());
    }
    let (singles, pairs) = column::joints(p, lidar);
    let line = |j: &Joint| {
        let right = j
            .right
            .as_deref()
            .map_or_else(String::new, |r| format!("{r:>12}"));
        format!("{:16}{:>12}{right}", j.label, j.value)
    };
    let block = |joints: &[Joint]| joints.iter().map(line).collect::<Vec<_>>().join("\n");
    format!(
        "{held}\n\n{}\n\n{:16}{:>12}{:>12}\n{}",
        block(&singles),
        "",
        s::inspector_label_left(),
        s::inspector_label_right(),
        block(&pairs)
    )
}

/// Where the robot is and how it moves.
fn motion_page(r: LiveRow, lidar: bool) -> String {
    if r.sequence == 0 {
        return s::sensor_value_no_signal();
    }
    let both = |a: String, b: String, unit: &str| format!("{a} / {b}{unit}");
    let [l, t] = r.pulses;
    let mut all = vec![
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
            both(units::percent(r.duty[0]), units::percent(r.duty[1]), " %"),
        ),
        (
            s::inspector_label_rims(),
            both(
                units::millimetres_per_second(r.rim[0]),
                units::millimetres_per_second(r.rim[1]),
                " mm/s",
            ),
        ),
        (s::inspector_label_encoders(), format!("{l} / {t}")),
        (
            s::inspector_label_travel(),
            format!("{} mm", units::millimetres(r.travel_mm)),
        ),
    ];
    if lidar {
        all.push((
            s::inspector_label_lidar(),
            format!("{} rpm", units::rpm(r.rpm)),
        ));
    }
    rows(&all)
}

/// The inertial sensor and the scanner. `p` is the newest step, if any.
fn imu_page(r: LiveRow, p: Option<&PhysicsRow>, t: &TruthRow, lidar: bool) -> String {
    if r.sequence == 0 {
        return s::sensor_value_no_signal();
    }
    let signals = Signals::from(&r);
    let raw = |v: [i16; 3]| {
        if signals.imu == 0 {
            s::sensor_value_no_signal()
        } else {
            format!("{} {} {}", v[0], v[1], v[2])
        }
    };
    let scanner = |value: String| {
        if signals.lidar == 0 {
            s::sensor_value_not_modelled()
        } else {
            value
        }
    };
    let rate = crate::readouts::rate(r.imu_hz);
    let mut all = vec![
        (s::inspector_label_gyroscope(), raw(r.raw_gyro)),
        (s::inspector_label_acceleration(), raw(r.raw_accel)),
        (
            s::inspector_label_body(),
            p.map_or_else(s::sensor_value_no_signal, |p| {
                let [x, y, z] = p.accel;
                format!("{x:.2} {y:.2} {z:.2} m/s²")
            }),
        ),
    ];
    if lidar {
        all.extend([
            (
                s::inspector_label_lidar(),
                scanner(format!(
                    "{} rpm · {}",
                    units::rpm(r.rpm),
                    s::telemetry_rays(r.rays)
                )),
            ),
            (
                s::inspector_label_bearing(),
                scanner(format!("{}°", units::degrees(t.head + t.pose[2]))),
            ),
            (
                s::inspector_label_plane(),
                scanner(format!("{:.4} m", t.scanner_z)),
            ),
            (
                s::inspector_label_bin(),
                scanner(format!("{:.1} / {}", t.bin, t.bins)),
            ),
        ]);
    }
    format!("{}\n{}", format!("IMU {rate}").trim_end(), rows(&all))
}

/// What the engine and the chips of a run count.
fn counters_page(counters: &BTreeMap<String, String>) -> String {
    if counters.is_empty() {
        return s::inspector_no_counters();
    }
    let lines = counters.iter().map(|(k, v)| format!("{k:20}  {v}"));
    lines.collect::<Vec<_>>().join("\n")
}

/// Power, battery, dock and compass as the last record has them.
fn power_page(e: &Electrical) -> String {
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

impl Session {
    /// The text of page `page` of the inspector; `tick` is where its history
    /// stands, which the joints follow.
    pub fn report(&self, page: u32, tick: u64) -> String {
        let lidar = self.geometry.lidar.is_some();
        match choices::inspector_page_id(page) {
            "chassis" => chassis_page(
                self.motion.stats().count.into(),
                self.samples_lost,
                self.events_lost,
                &self.motion.cursor(tick),
                lidar,
            ),
            "motors" => motion_page(self.live, lidar),
            "imu" => {
                let held = self.motion.stats().count > 0;
                let p = held.then(|| self.motion.cursor(u64::MAX));
                imu_page(self.live, p.as_ref(), &self.truth, lidar)
            }
            "sensors" => self.reading_report(),
            "processors" => self.counter_report(),
            _ if !self.capture.power => s::inspector_new_recording(),
            _ => power_page(&self.power.latest),
        }
    }

    /// Every sensor of the drawing with what it reads.
    fn reading_report(&self) -> String {
        let r = self.live;
        self.geometry
            .callouts()
            .iter()
            .map(|c| {
                format!(
                    "{:20}  {}\n",
                    c.name,
                    reading(r, c.part).text.replace('\n', "  ")
                )
            })
            .collect()
    }

    /// The registers of the MCU bench, or a run's counters.
    fn counter_report(&self) -> String {
        if self.config.bench() {
            self.register_dump()
        } else {
            counters_page(&self.core)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::column::tests::live;
    use serde_json::Value;

    fn number(v: &Value, key: &str) -> f64 {
        v[key].as_f64().unwrap_or(0.)
    }
    fn many<const N: usize>(v: &Value, key: &str) -> [f64; N] {
        std::array::from_fn(|i| v[key][i].as_f64().unwrap_or(0.))
    }
    fn physics(v: &Value) -> PhysicsRow {
        PhysicsRow {
            ns: number(v, "ns") as u64,
            pitch: number(v, "pitch"),
            roll: number(v, "roll"),
            yaw_rate: number(v, "yaw_rate"),
            bumper: number(v, "bumper"),
            cap: number(v, "cap"),
            swivel: number(v, "swivel"),
            roller: number(v, "roller"),
            rpm: number(v, "rpm"),
            head: number(v, "head"),
            angle: many(v, "angle"),
            speed: many(v, "speed"),
            load: many(v, "load"),
            suspension: many(v, "suspension"),
            accel: many(v, "accel"),
            flags: number(v, "flags") as u32,
            ..PhysicsRow::default()
        }
    }
    fn electrical(v: &Value) -> Electrical {
        let mut e = Electrical::default();
        e.epoch = number(v, "epoch") as u32;
        e.flags = number(v, "flags") as u32;
        e.count = number(v, "count") as u32;
        e.available = number(v, "available") as u32;
        e.tick = number(v, "tick") as u64;
        e.values = many::<18>(v, "values").map(|n| n as f32);
        for (i, c) in e.compass.iter_mut().enumerate() {
            let v = &v["compass"][i];
            (c.tick, c.ap) = (number(v, "tick") as u64, number(v, "ap") as u64);
            (c.gain, c.addr, c.meta) = (
                number(v, "gain"),
                number(v, "addr") as u8,
                number(v, "meta") as u8,
            );
            [c.x, c.y, c.z] = ["x", "y", "z"].map(|k| number(v, k) as i16);
        }
        e
    }
    /// The page each case of `kind` reads as.
    fn page(kind: &str, case: &Value) -> String {
        let row = |key: &str| live(&case[key]);
        let lidar = case["lidar"] != false;
        match kind {
            "chassis" => {
                let n = |key| number(case, key) as u64;
                let p = physics(&case["physics"]);
                chassis_page(n("count"), n("lost"), n("events"), &p, lidar)
            }
            "motors" => motion_page(row("live"), lidar),
            "imu" => {
                let t = &case["truth"];
                let truth = TruthRow {
                    head: number(t, "head"),
                    pose: [0., 0., number(t, "yaw")],
                    scanner_z: number(t, "scanner_z"),
                    bin: number(t, "bin"),
                    bins: number(t, "bins") as u32,
                    ..TruthRow::default()
                };
                let p = case["physics"]
                    .is_object()
                    .then(|| physics(&case["physics"]));
                imu_page(row("live"), p.as_ref(), &truth, lidar)
            }
            "counters" => {
                let counters = case["counters"].as_object().unwrap();
                let of = |(k, v): (&String, &Value)| (k.clone(), v.as_str().unwrap().into());
                counters_page(&counters.iter().map(of).collect())
            }
            "power" => power_page(&electrical(&case["electrical"])),
            other => panic!("no page {other}"),
        }
    }

    #[test]
    fn the_sample_pages_read_as_the_mac_app_reads_them() {
        let sample: Value =
            serde_json::from_str(include_str!("../data/inspector-sample.json")).unwrap();
        for (kind, cases) in sample.as_object().unwrap() {
            for case in cases.as_array().unwrap() {
                let name = &case["name"];
                let want = case["page"].as_str().unwrap_or("");
                assert_eq!(page(kind, case), want, "{kind}: {name}");
            }
        }
    }
}
