// SPDX-License-Identifier: Apache-2.0
//! The text of the inspector's pages, in the order of data/controls.json.
//! `data/inspector-sample.json` holds the pages.
use crate::{
    choices,
    column::{self, reading, Joint},
    geometry::{Drawn, Part},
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
pub fn chassis_page(count: u64, lost: u64, events: u64, p: &PhysicsRow, lidar: bool) -> String {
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
pub fn motion_page(r: LiveRow, lidar: bool) -> String {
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
pub fn imu_page(r: LiveRow, p: Option<&PhysicsRow>, t: &TruthRow, lidar: bool) -> String {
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
pub fn counters_page(counters: &BTreeMap<String, String>) -> String {
    if counters.is_empty() {
        return s::inspector_no_counters();
    }
    let lines = counters.iter().map(|(k, v)| format!("{k:20}  {v}"));
    lines.collect::<Vec<_>>().join("\n")
}

// The electrical record of a recording, as the engine's telemetry writes it
// (crates/engine/src/observe/telemetry.rs).
/// `Electrical::available`: a power record has come.
const HAS_POWER: u32 = 1;
/// `Electrical::available`: the first compass has been read; the second is the
/// next bit.
const HAS_COMPASS: u32 = 1 << 1;
/// `Electrical::flags`: which of the values are fed.
const FEEDBACK: u32 = 1;
const CURRENTS: u32 = 1 << 1;
const PACK: u32 = 1 << 3;
const DETECTOR: u32 = 1 << 8;
/// `Electrical::flags`: the dock's and the battery's switches.
const SEATED: u32 = 1 << 4;
const RATED: u32 = 1 << 5;
const GATE: u32 = 1 << 6;
const PILOT: u32 = 1 << 7;
const CUT: u32 = 1 << 9;
/// Places in `Electrical::values`: the two wheels' duties come first.
const FAN_HZ: usize = 10;
const MOTOR_LOAD_A: usize = 11;
const PACK_V: usize = 12;
const CELL_A: usize = 13;
const CHARGE: usize = 14;
const DOCK_V: usize = 15;
const DOCK_A: usize = 16;
const DETECTOR_V: usize = 17;
/// `Compass::meta` is the part's status in the low bits and the mode it
/// measured in above them.
const OVERFLOWED: u8 = 1 << 1;
const SELF_TEST_MODE: u8 = 1 << 6;
/// The bits that tell a fresh field from a normal measurement: data ready, no
/// overflow, normal mode.
const FIELD_BITS: u8 = 0x63;
const FRESH_FIELD: u8 = 0x21;

/// Power, battery, dock and compass as the last record has them.
pub fn power_page(e: &Electrical) -> String {
    let v = e.values;
    let mut txt = format!(
        "{} {} · {} · {} T+{:.3} s",
        s::inspector_power_epoch(),
        e.epoch,
        s::physics_samples(e.count.into()),
        s::term_mcu(),
        e.tick as f64 / HZ
    );
    if e.available & HAS_POWER != 0 {
        txt += &format!(
            "\n{:12}{} / {} %",
            s::inspector_label_wheel_pwm(),
            units::percent(v[0].into()),
            units::percent(v[1].into())
        );
        if e.flags & FEEDBACK != 0 {
            txt += &format!("\n{:12}{:.0} Hz", s::inspector_power_fan(), v[FAN_HZ]);
        }
        if e.flags & CURRENTS != 0 {
            txt += &format!(
                "\n{:12}{:.3} A",
                s::inspector_power_motor_load(),
                v[MOTOR_LOAD_A]
            );
        }
        if e.flags & PACK != 0 {
            txt += &format!(
                "\n{:12}{:.2} V   {:.3} A   {:.1} %\n{:12}{:.2} V   {:.3} A\n",
                s::inspector_power_battery(),
                v[PACK_V],
                v[CELL_A],
                v[CHARGE] * 100.,
                s::inspector_power_dock_input(),
                v[DOCK_V],
                v[DOCK_A]
            );
            for (switch, key) in [
                (SEATED, s::inspector_power_seated()),
                (RATED, s::inspector_power_rated()),
                (GATE, s::inspector_power_gate()),
                (PILOT, s::inspector_power_pilot()),
                (CUT, s::inspector_power_cut()),
            ] {
                txt += &format!(
                    "{key} {}  ",
                    if e.flags & switch != 0 {
                        s::inspector_power_on()
                    } else {
                        s::inspector_power_off()
                    }
                );
            }
            if e.flags & DETECTOR != 0 {
                txt += &format!(
                    "\n{:12}{:.2} V",
                    s::inspector_power_detector(),
                    v[DETECTOR_V]
                );
            }
        }
    }
    for (i, m) in e.compass.iter().enumerate() {
        txt += &format!("\n\nQMC {i}  ");
        if e.available & (HAS_COMPASS << i) == 0 {
            txt += &s::inspector_power_no_reads();
            continue;
        }
        txt += &format!(
            "0x{:02X} · MCU {:.3} s · AP {:.3} s\n",
            m.addr,
            m.tick as f64 / HZ,
            m.ap as f64 / 24e6
        );
        if m.meta & SELF_TEST_MODE != 0 {
            txt += &s::inspector_power_self_test()
        } else if m.meta & OVERFLOWED != 0 {
            txt += &s::inspector_power_overflow()
        } else if m.meta & FIELD_BITS == FRESH_FIELD {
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

/// Each sensor by its name with what it reads, one on a line.
pub fn sensors_page(r: LiveRow, sensors: impl IntoIterator<Item = (String, Part)>) -> String {
    let line = |(name, part): (String, Part)| {
        let text = reading(r, part).text.replace('\n', "  ");
        format!("{name:20}  {text}\n")
    };
    sensors.into_iter().map(line).collect()
}

impl Session {
    /// The text of page `page` of the inspector; `tick` is where its history
    /// stands, which the joints follow.
    pub fn report(&self, page: u32, tick: u64) -> String {
        let lidar = self.geometry.lidar.is_some();
        match choices::inspector_page_id(page) {
            "chassis" => chassis_page(
                self.motion.stats().count.into(),
                self.samples_lost
                    .saturating_add(self.motion.stats().dropped),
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
        let callouts = self.geometry.callouts();
        sensors_page(self.live, callouts.into_iter().map(|c| (c.name, c.part)))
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
    fn the_sample_pages_read_as_written() {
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
