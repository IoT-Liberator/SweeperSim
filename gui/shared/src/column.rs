// SPDX-License-Identifier: Apache-2.0
//! What the robot's column reads as: the values beside the drawing, the
//! telemetry tiles and the joints. `data/column-sample.json` holds the answers.
use crate::{geometry::Part, strings as s, units};
use sweepersim_engine::{
    host::{LiveRow, PhysicsRow},
    view::Signals,
};

/// A value, or why there is none.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum State {
    Normal,
    Alert,
    NoSignal,
    NotModelled,
}

/// What stands beside one part of the robot.
#[derive(Clone, PartialEq, Debug)]
pub struct Reading {
    pub state: State,
    /// At most two lines.
    pub text: String,
    /// The long form, for hovering and for a screen reader.
    pub detail: String,
    /// A rate, told beside the part's name.
    pub rate: Option<String>,
}

impl Reading {
    fn new(state: State, text: String) -> Self {
        let detail = text.clone();
        Self {
            state,
            text,
            detail,
            rate: None,
        }
    }
    fn detail(mut self, detail: String) -> Self {
        self.detail = detail;
        self
    }
    fn no_signal() -> Self {
        Self::new(State::NoSignal, s::sensor_value_no_signal())
    }
    fn not_modelled() -> Self {
        Self::new(State::NotModelled, s::sensor_value_not_modelled())
    }
}

fn contact(state: u32) -> String {
    match state {
        1 => s::sensor_value_no(),
        2 => s::sensor_value_yes(),
        _ => s::sensor_value_unknown(),
    }
}

/// Three axes in a line of the narrowest column: one decimal from ten on, and
/// no space after the symbol where all three are signed.
fn axes_line(symbol: &str, vector: [f64; 3]) -> String {
    let xyz = vector
        .map(|v| units::fixed(v, if v.abs() < 10. { 2 } else { 1 }))
        .join(" ");
    let gap = if xyz.chars().count() > 16 { "" } else { " " };
    format!("{symbol}{gap}{xyz}")
}

fn all_axes(vector: [f64; 3]) -> String {
    vector.map(|v| units::fixed(v, 4)).join(" ")
}

fn lidar(r: LiveRow, s: &Signals) -> Reading {
    match s.lidar {
        0 => Reading::not_modelled(),
        2 => Reading::new(State::Normal, s::telemetry_lidar_active(&units::rpm(r.rpm))),
        _ => Reading::new(State::Normal, s::sensor_value_stopped()),
    }
}

fn dock(s: &Signals) -> Reading {
    match s.ir {
        0 => return Reading::not_modelled(),
        2 => return Reading::new(State::NoSignal, s::sensor_value_no_station()),
        _ => {}
    }
    let [left, top, right] = s.masks.map(|mask| format!("{mask:X}"));
    let names = [
        s::sensor_value_inner_left(),
        s::sensor_value_inner_right(),
        s::sensor_value_outer_left(),
        s::sensor_value_outer_right(),
    ];
    let [l, t, r] = s.sectors.map(|seen| {
        let lit: Vec<&str> = (0..4)
            .filter(|&i| seen[i] != 0)
            .map(|i| names[i].as_str())
            .collect();
        if lit.is_empty() {
            s::sensor_value_dark()
        } else {
            lit.join(", ")
        }
    });
    let [seated, pilot, rated, charging] = s.dock.map(contact);
    Reading::new(
        State::Normal,
        s::sensor_value_receivers(&left, &top, &right),
    )
    .detail(
        [
            s::sensor_value_visible_ir(&l, &t, &r),
            s::sensor_value_pad_contact(&seated),
            s::sensor_value_pilot(&pilot),
            s::sensor_value_rated_voltage(&rated),
            s::sensor_value_charging(&charging),
        ]
        .join(" "),
    )
}

fn wheel(r: LiveRow, s: &Signals, i: usize) -> Reading {
    let rim = units::signed_millimetres_per_second(r.rim[i]);
    // A speed that prints as none names no direction.
    let motion = match s.wheel[i] {
        1 if rim != "+0" => s::sensor_value_forward(),
        2 if rim != "+0" => s::sensor_value_reverse(),
        _ => s::sensor_value_stopped(),
    };
    let speed = format!("{rim} mm/s");
    let command = format!("{} %", units::percent(r.duty[i]));
    let count = s::sensor_value_pulses(&r.pulses[i].to_string());
    Reading::new(State::Normal, format!("{speed} {command}\n{count}"))
        .detail(s::sensor_value_rim(&speed, &motion, &count, &command))
}

fn imu(r: LiveRow, s: &Signals) -> Reading {
    if s.imu == 0 {
        return Reading::no_signal();
    }
    // A rate is shown where one is told.
    let rate = (s.imu_hz > 0).then(|| format!("{} Hz", s.imu_hz));
    let gyro = s::sensor_value_gyro(&all_axes(s.gyro), &all_axes(s.accel));
    let detail = match &rate {
        Some(rate) => format!("{gyro}, {rate}"),
        None => gyro,
    };
    let text = format!("{}\n{}", axes_line("ω", s.gyro), axes_line("a", s.accel));
    let mut out = Reading::new(State::Normal, text).detail(detail);
    out.rate = rate.filter(|_| r.sequence != 0);
    out
}

/// The value drawn beside one part of the robot.
pub fn reading(r: LiveRow, part: Part) -> Reading {
    if r.sequence == 0 {
        return Reading::no_signal();
    }
    let s = Signals::from(&r);
    match part {
        Part::Lidar => lidar(r, &s),
        Part::Dock => dock(&s),
        Part::Cliff(i @ 0..4) => match s.cliff[i] {
            0 => Reading::not_modelled(),
            1 => Reading::no_signal(),
            code => {
                let drop = code == 3;
                let floor = if drop {
                    s::sensor_value_drop()
                } else {
                    s::sensor_value_floor()
                };
                let level = if s.cliff_adc != 0 {
                    s::sensor_value_adc(&r.cliff_adc[i].to_string())
                } else {
                    s::sensor_value_bit(if drop { "1" } else { "0" })
                };
                let state = if drop { State::Alert } else { State::Normal };
                Reading::new(state, format!("{floor} · {level}"))
            }
        },
        Part::Wall => match s.wall {
            0 => Reading::not_modelled(),
            2 => {
                let code = r.wall.to_string();
                Reading::new(State::Normal, s::sensor_value_adc(&code)).detail(
                    // A library is given the code itself, with no pin to select.
                    if s.sil != 0 {
                        s::sensor_value_adc(&code)
                    } else if s.wall_selected != 0 {
                        s::sensor_value_pa0_selected(&code)
                    } else {
                        s::sensor_value_pa0_not_selected(&code)
                    },
                )
            }
            _ => Reading::no_signal(),
        },
        Part::Bumper => {
            let [left, right] = s.bumper.map(|closed| {
                if closed == 0 {
                    s::sensor_value_open()
                } else {
                    s::sensor_value_closed()
                }
            });
            let travel = format!("{} mm", units::millimetres(r.travel_mm));
            let state = if s.bumper == [0, 0] {
                State::Normal
            } else {
                State::Alert
            };
            let switches = s::sensor_value_switches(&left, &right);
            Reading::new(state, format!("{switches}\n{travel}"))
                .detail(s::sensor_value_shell(&left, &right, &travel))
        }
        Part::Wheel(i) => wheel(r, &s, i),
        Part::Imu => imu(r, &s),
        Part::Cliff(_) | Part::Proximity => Reading::not_modelled(),
    }
}

/// One telemetry tile.
#[derive(Clone, PartialEq, Debug)]
pub struct Tile {
    /// None reads as `unavailable`.
    pub value: Option<String>,
    pub note: String,
    pub help: Option<String>,
    pub unavailable: String,
}

impl Tile {
    fn new(value: Option<String>, note: String) -> Self {
        Self {
            value,
            note,
            help: None,
            unavailable: s::sensor_value_no_signal(),
        }
    }
    /// What the tooltip says: its own help, else the two lines of the tile.
    pub fn hover_text(&self) -> String {
        let spelled = || format!("{}, {}", self.shown(), self.note);
        self.help.clone().unwrap_or_else(spelled)
    }
    /// What the tile shows where a value goes.
    pub fn shown(&self) -> &str {
        self.value.as_deref().unwrap_or(&self.unavailable)
    }
}

/// Seven digits on both sides still fit one line of the narrowest tile.
fn pair_of_counts([left, right]: [u64; 2]) -> String {
    let tight = format!("{left}/{right}");
    if (14..=15).contains(&tight.len()) {
        tight
    } else {
        format!("{left} / {right}")
    }
}

/// The tiles, in the order of their titles; the scanner's only where the robot
/// has one. `bench_edges` is the count an MCU alone tells; `drdy` the
/// data-ready edges a whole recording has.
pub fn tiles(
    r: LiveRow,
    data_ready: bool,
    bench_edges: Option<u64>,
    drdy: u64,
    lidar_fitted: bool,
) -> Vec<Tile> {
    let has = r.sequence != 0;
    let signals = Signals::from(&r);
    let position = Tile::new(
        has.then(|| {
            format!(
                "{} · {} m",
                units::metres(r.pose[0]),
                units::metres(r.pose[1])
            )
        }),
        if has {
            s::telemetry_yaw(&units::degrees(r.pose[2]))
        } else {
            s::telemetry_pose_note()
        },
    );
    let mut velocity = Tile::new(
        has.then(|| {
            format!(
                "{} · {}",
                units::millimetres_per_second(r.velocity[0]),
                units::radians_per_second(r.velocity[1])
            )
        }),
        "mm/s · rad/s".into(),
    );
    velocity.help = Some(s::telemetry_physics_truth());
    let pwm = Tile::new(
        has.then(|| {
            format!(
                "{} / {}",
                units::percent(r.duty[0]),
                units::percent(r.duty[1])
            )
        }),
        s::telemetry_left_right(),
    );
    let encoders = Tile::new(has.then(|| pair_of_counts(r.pulses)), s::telemetry_pulses());

    let sense = if has {
        imu(r, &signals)
    } else {
        Reading::no_signal()
    };
    let note = match (bench_edges, &sense.rate) {
        (Some(edges), _) => format!("Z rad/s · DRDY {edges}"),
        (None, Some(rate)) if signals.sil == 1 => format!("Z rad/s · {rate}"),
        (None, Some(rate)) => format!("Z rad/s · DRDY {rate}"),
        (None, None) if data_ready => "Z rad/s · DRDY".into(),
        (None, None) => "Z rad/s".into(),
    };
    let mut inertial = Tile::new(
        (has && signals.imu != 0).then(|| units::radians_per_second(signals.gyro[2])),
        note,
    );
    inertial.help = Some(match drdy {
        0 => sense.detail,
        n => format!("{}\n{}", sense.detail, s::sensor_value_edges(n)),
    });

    let scanner = (has && signals.lidar != 0).then(|| lidar(r, &signals).text);
    let mut scan = Tile::new(
        scanner.is_some().then(|| s::telemetry_rays(signals.rays)),
        scanner.unwrap_or_else(s::telemetry_rpm_state),
    );
    if has && signals.lidar == 0 {
        scan.unavailable = s::sensor_value_not_modelled();
    }
    let mut all = vec![position, velocity, pwm, encoders, inertial];
    if lidar_fitted {
        all.push(scan);
    }
    all
}

/// One line of the joints: a value, or a left and a right one.
#[derive(Clone, PartialEq, Debug)]
pub struct Joint {
    pub label: String,
    pub value: String,
    pub right: Option<String>,
}

/// The joints of one physics step, in the units of the plots. A robot without
/// a scanner has no lines for one.
pub fn joints(p: &PhysicsRow, lidar_fitted: bool) -> (Vec<Joint>, Vec<Joint>) {
    let has = |bit: u32| p.flags & bit != 0;
    let head = has(1);
    let single = |label: String, unit: &str, value: Option<String>| Joint {
        label: format!("{label} {unit}"),
        value: value.unwrap_or_else(s::sensor_value_not_modelled),
        right: None,
    };
    let angle = |radians: f64| units::degrees(radians);
    let tilt = |radians: f64| units::fixed(radians.to_degrees(), 2);
    // Inward is positive, as on the plots.
    let travel = |metres: f64| units::fixed(-metres * 1e3, 2);
    let mut singles = vec![
        single(s::inspector_label_pitch(), "°", Some(tilt(p.pitch))),
        single(s::inspector_label_roll(), "°", Some(tilt(p.roll))),
        single(
            s::inspector_label_yaw_rate(),
            "rad/s",
            Some(units::radians_per_second(p.yaw_rate)),
        ),
        single(s::inspector_label_bumper(), "mm", Some(travel(p.bumper))),
        single(s::inspector_label_castor(), "°", Some(angle(p.swivel))),
        single(
            s::inspector_label_roller(),
            "°",
            has(32).then(|| angle(p.roller)),
        ),
    ];
    if lidar_fitted {
        let cap = single(
            s::inspector_label_scanner_cap(),
            "mm",
            has(16).then(|| travel(p.cap)),
        );
        // It stands on the bumper's side of the list.
        singles.insert(4, cap);
        singles.push(single(
            s::inspector_label_lidar(),
            "rpm",
            head.then(|| units::rpm(p.rpm)),
        ));
        singles.push(single(
            s::inspector_label_bearing(),
            "°",
            head.then(|| angle(p.head)),
        ));
    }
    let pair = |label: String, unit: &str, [l, r]: [String; 2]| Joint {
        label: format!("{label} {unit}"),
        value: l,
        right: Some(r),
    };
    let pairs = vec![
        pair(s::inspector_label_angle(), "°", p.angle.map(angle)),
        pair(
            s::inspector_label_speed(),
            "rpm",
            p.speed
                .map(|w| units::fixed(w * 30. / std::f64::consts::PI, 1)),
        ),
        pair(
            s::inspector_label_load(),
            "N",
            p.load.map(|n| units::fixed(n, 2)),
        ),
        pair(
            s::inspector_label_springs(),
            "mm",
            p.suspension.map(|m| units::fixed(m * 1e3, 2)),
        ),
    ];
    (singles, pairs)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use serde_json::Value;

    fn number(v: &Value, key: &str) -> f64 {
        v[key].as_f64().unwrap_or(0.)
    }
    fn pair(v: &Value, key: &str) -> [f64; 2] {
        std::array::from_fn(|i| v[key][i].as_f64().unwrap_or(0.))
    }
    fn whole<const N: usize>(v: &Value, key: &str) -> [i64; N] {
        std::array::from_fn(|i| v[key][i].as_i64().unwrap_or(0))
    }
    pub(crate) fn live(v: &Value) -> LiveRow {
        let pose = [number(v, "x"), number(v, "y"), number(v, "yaw")];
        LiveRow {
            sequence: number(v, "sequence") as u64,
            flags: number(v, "flags") as u32,
            pose,
            velocity: [number(v, "forward"), number(v, "yaw_rate")],
            rim: pair(v, "rim"),
            duty: pair(v, "duty"),
            pulses: whole::<2>(v, "pulses").map(|n| n as u64),
            travel_mm: number(v, "travel_mm"),
            rpm: number(v, "rpm"),
            bumper: number(v, "bumper") as u32,
            cliff: number(v, "cliff") as u32,
            wall: number(v, "wall") as u32,
            cliff_adc: whole::<4>(v, "cliff_adc").map(|n| n as u16),
            raw_gyro: whole::<3>(v, "raw_gyro").map(|n| n as i16),
            raw_accel: whole::<3>(v, "raw_accel").map(|n| n as i16),
            imu_hz: number(v, "imu_hz") as u32,
            rays: number(v, "rays") as u64,
            ..LiveRow::default()
        }
    }

    pub(crate) fn sample() -> Value {
        serde_json::from_str(include_str!("../data/column-sample.json")).unwrap()
    }

    fn part(id: &str) -> Part {
        let found = Part::NAMED.iter().find(|n| n.0 == id);
        found.unwrap_or_else(|| panic!("no part {id}")).1
    }

    #[test]
    fn the_sample_rows_read_as_written() {
        for case in sample()["rows"].as_array().unwrap() {
            let name = case["name"].as_str().unwrap();
            let row = live(&case["live"]);
            for (id, want) in case["parts"].as_object().unwrap() {
                let got = reading(row, part(id));
                let state = match got.state {
                    State::Normal => "normal",
                    State::Alert => "alert",
                    State::NoSignal => "no signal",
                    State::NotModelled => "not modelled",
                };
                assert_eq!(got.text, want[0].as_str().unwrap(), "{name} {id}");
                assert_eq!(state, want[1].as_str().unwrap(), "{name} {id}");
            }
            let got = tiles(row, true, None, 0, case["lidar"] != false);
            assert_eq!(got.len() == 6, case["lidar"] != false, "{name}");
            for (i, want) in case["tiles"].as_array().unwrap().iter().enumerate() {
                assert_eq!(got[i].shown(), want[0].as_str().unwrap(), "{name} tile {i}");
                assert_eq!(got[i].note, want[1].as_str().unwrap(), "{name} tile {i}");
            }
        }
    }

    #[test]
    fn the_sample_heads_the_keys() {
        for (robot, want) in sample()["keys_titles"].as_object().unwrap() {
            let config = crate::next_session::Settings {
                robot: robot.into(),
                ..Default::default()
            };
            let parts = crate::parts::Parts::of(&crate::catalog::robot(robot).unwrap(), &config);
            assert_eq!(parts.keys_title(), want.as_str().unwrap(), "{robot}");
        }
    }

    #[test]
    fn the_sample_joints_read_as_written() {
        for case in sample()["joints"].as_array().unwrap() {
            let name = case["name"].as_str().unwrap();
            let v = &case["physics"];
            let row = PhysicsRow {
                pitch: number(v, "pitch"),
                roll: number(v, "roll"),
                yaw_rate: number(v, "yaw_rate"),
                bumper: number(v, "bumper"),
                cap: number(v, "cap"),
                swivel: number(v, "swivel"),
                roller: number(v, "roller"),
                rpm: number(v, "rpm"),
                head: number(v, "head"),
                angle: pair(v, "angle"),
                speed: pair(v, "speed"),
                load: pair(v, "load"),
                suspension: pair(v, "suspension"),
                flags: number(v, "flags") as u32,
                ..PhysicsRow::default()
            };
            let (singles, pairs) = joints(&row, case["lidar"] != false);
            let got: Vec<Vec<String>> = singles
                .into_iter()
                .chain(pairs)
                .map(|j| [j.label, j.value].into_iter().chain(j.right).collect())
                .collect();
            let want: Vec<Vec<String>> = serde_json::from_value(case["rows"].clone()).unwrap();
            assert_eq!(got, want, "{name}");
        }
    }

    /// A row with every sensor the S50 has.
    fn fitted() -> LiveRow {
        LiveRow {
            sequence: 1,
            flags: 0xf00 | 1 | 2 | 4 | 8 | 16 | 32 | 64,
            cliff: 0b1010,
            raw_gyro: [i16::MIN; 3],
            raw_accel: [-2048, 1024, 16384],
            duty: [-1.; 2],
            pulses: [1_234_567, 7_654_321],
            ..LiveRow::default()
        }
    }

    #[test]
    fn the_station_is_told_by_its_receivers_and_its_contacts() {
        let dock = |flags| {
            let row = LiveRow { flags, ..fitted() };
            reading(row, Part::Dock)
        };
        assert_eq!(dock(0).state, State::NotModelled);
        let aligned = dock(0x0231_1000);
        assert_eq!(aligned.text, "L 1 · T 3 · R 2");
        assert!(aligned.detail.contains("Top inner left, inner right"));
        assert!(aligned.detail.contains("Pad contact: unknown"));
        assert!(dock(0x1000).detail.contains("dark"));
        assert_eq!(dock(0x0fa4_1000).text, "L 4 · T A · R F");
        assert!(dock(0x0231_f000)
            .detail
            .contains("Pad contact: yes. Pilot: yes."));
        assert!(dock(0x1000_7000)
            .detail
            .contains("Rated voltage: yes. Battery charging: no."));
        assert!(dock(0x3000_7000).detail.contains("Battery charging: yes."));
    }

    #[test]
    fn what_a_robot_lacks_is_not_modelled_and_a_library_tells_bits() {
        let row = LiveRow {
            flags: 0xf00 | 4 | 64,
            ..fitted()
        };
        assert_eq!(reading(row, Part::Lidar).state, State::NotModelled);
        assert_eq!(reading(row, Part::Imu).state, State::NoSignal);
        assert_eq!(reading(row, Part::Wall).state, State::NoSignal);
        let scan = tiles(row, true, None, 0, true).remove(5);
        assert_eq!(scan.shown(), s::sensor_value_not_modelled());
        let library = LiveRow {
            flags: 0xb00 | 128,
            ..fitted()
        };
        assert_eq!(reading(library, Part::Cliff(1)).text, "drop · bit 1");
        assert_eq!(reading(library, Part::Cliff(0)).text, "floor · bit 0");
        assert_eq!(reading(library, Part::Cliff(2)).state, State::NotModelled);
        assert_eq!(reading(library, Part::Wall).state, State::NotModelled);
    }

    #[test]
    fn the_longest_values_fit_the_narrowest_column() {
        // 18 characters fit a callout's line and 15 a tile.
        for (_, part) in Part::NAMED {
            let text = reading(fitted(), part).text;
            assert!(text.lines().all(|l| l.chars().count() <= 18), "{text}");
        }
        let all = tiles(fitted(), true, None, 0, true);
        assert_eq!(all[2].shown(), "-100.0 / -100.0");
        assert_eq!(all[3].shown(), "1234567/7654321");
        assert!(all.iter().all(|t| t.shown().chars().count() <= 15));
    }

    #[test]
    fn a_wheel_at_rest_names_no_direction() {
        let mut row = live(&sample()["rows"][0]["live"]);
        // Both print as +0 mm/s.
        for rim in [-0.0001, 0.0001] {
            row.rim = [rim; 2];
            let detail = reading(row, Part::Wheel(1)).detail;
            assert!(detail.contains(&s::sensor_value_stopped()), "{detail}");
        }
    }

    #[test]
    fn the_long_form_says_what_the_short_one_cannot() {
        let row = live(&sample()["rows"][0]["live"]);
        assert!(reading(row, Part::Wheel(1)).detail.contains("reverse"));
        assert!(reading(row, Part::Imu).detail.contains("m/s²"));
        let tile = &tiles(row, true, None, 3, true)[4];
        assert!(tile.help.as_ref().unwrap().ends_with("3 DRDY edges"));
        assert_eq!(
            tiles(row, true, Some(7), 0, true)[4].note,
            "Z rad/s · DRDY 7",
            "a bench counts the edges"
        );
    }
}
