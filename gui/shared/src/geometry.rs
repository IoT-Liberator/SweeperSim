// SPDX-License-Identifier: Apache-2.0
//! What a drawing of a robot takes from its description, as the engine's
//! catalog gives it: metres and radians, +X forward, +Y left, origin at the
//! centre of the shell at floor level.
use crate::strings as s;
use crate::units;
use crate::Result;
use std::path::PathBuf;
use sweepersim_engine::host::{EngineHost, HostSettings};
use sweepersim_engine::session::SessionHost;
pub use sweepersim_engine::session::{Geometry, Lidar, Ranger, RangerKind, Wheel};

/// Every robot the engine lists, the descriptions at `extra` after its own,
/// with its geometry. No firmware library is loaded for it.
pub fn all(extra: &[PathBuf]) -> Result<Vec<(String, Geometry)>> {
    let listed = EngineHost::new(HostSettings::default())
        .catalog(extra)
        .map_err(|e| e.to_string())?;
    Ok(listed
        .into_iter()
        .map(|r| (r.model.id, r.geometry))
        .collect())
}

/// The sensor channels are bound by the order of the description: floor
/// sensors left front, right front, left side, right side; wheels left, right.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Part {
    Cliff(usize),
    Dock,
    Bumper,
    Imu,
    Wheel(usize),
    Wall,
    Proximity,
    Lidar,
}

impl Part {
    /// Every part a robot may have, by the name the apps and the samples use.
    pub const NAMED: [(&'static str, Part); 12] = [
        ("cliff0", Part::Cliff(0)),
        ("cliff1", Part::Cliff(1)),
        ("cliff2", Part::Cliff(2)),
        ("cliff3", Part::Cliff(3)),
        ("dock", Part::Dock),
        ("wall", Part::Wall),
        ("bumper", Part::Bumper),
        ("imu", Part::Imu),
        ("wheel0", Part::Wheel(0)),
        ("wheel1", Part::Wheel(1)),
        ("proximity", Part::Proximity),
        ("lidar", Part::Lidar),
    ];

    /// The part's name in [`Part::NAMED`].
    pub fn name(self) -> &'static str {
        // A fifth floor sensor reads as no other does: not modelled.
        let found = Self::NAMED.iter().find(|n| n.1 == self);
        found.map_or("", |n| n.0)
    }
}

/// One label of the sensor drawing with the point its line ends at.
pub struct Callout {
    pub name: String,
    pub part: Part,
    pub at: (f64, f64),
    pub left: bool,
    /// The description's name and figure, for hovering.
    pub detail: String,
}

/// The geometry of the robot that `--robot value` selects.
pub fn read(value: &str) -> Result<Geometry> {
    Ok(crate::catalog::robot(value)?.geometry)
}

/// What the drawings work out from the geometry.
pub trait Drawn {
    /// Where the shell's centre is for a pose, which is the drive axle's.
    fn shell_centre(&self, x: f64, y: f64, yaw: f64) -> (f64, f64);
    /// One callout per part the robot has: left column, then right, each from
    /// the front to the back.
    fn callouts(&self) -> Vec<Callout>;
}

impl Drawn for Geometry {
    fn shell_centre(&self, x: f64, y: f64, yaw: f64) -> (f64, f64) {
        let axle = self.wheels[0].position[0];
        (x - axle * yaw.cos(), y - axle * yaw.sin())
    }

    fn callouts(&self) -> Vec<Callout> {
        let mut all = Vec::new();
        // A part on the centre line goes left, the scanner right.
        let mut add = |name: String, part: Part, at: [f64; 2], detail: String| {
            let left = at[1] > 0. || (at[1] == 0. && part != Part::Lidar);
            all.push(Callout {
                name,
                part,
                at: (at[0], at[1]),
                left,
                detail,
            });
        };
        let mut floors = 0;
        for sensor in &self.rangers {
            // "cliff_front_left" reads "Cliff front-left".
            let (first, place) = sensor.name.split_once('_').unwrap_or((&sensor.name, ""));
            let mut name = first.to_string();
            if let Some(c) = name.get_mut(..1) {
                c.make_ascii_uppercase();
            }
            if !place.is_empty() {
                name = format!("{name} {}", place.replace('_', "-"));
            }
            let part = match sensor.kind {
                RangerKind::Floor => {
                    floors += 1;
                    Part::Cliff(floors - 1)
                }
                RangerKind::Wall => {
                    name = s::sensor_wall_follow();
                    Part::Wall
                }
                RangerKind::Proximity => Part::Proximity,
            };
            let detail = sensor.trigger.map_or_else(
                || sensor.name.clone(),
                |m| s::sensor_detail_trigger(&sensor.name, &units::figure(m * 1000.)),
            );
            add(name, part, [sensor.position[0], sensor.position[1]], detail);
        }
        // One label stands for all the receivers: its line goes to the leftmost.
        if let Some(r) = self
            .dock_receivers
            .iter()
            .max_by(|a, b| a[1].total_cmp(&b[1]))
        {
            let n = self.dock_receivers.len() as u64;
            add(
                s::sensor_dock_ir(n),
                Part::Dock,
                [r[0], r[1]],
                s::sensor_detail_receivers(n),
            );
        }
        // The middle of the left switch's half of the arc that moves.
        let (side, ahead) = (self.bumper_coverage / 4.).sin_cos();
        add(
            s::sensor_bumper(),
            Part::Bumper,
            [self.radius * ahead, self.radius * side],
            s::sensor_detail_bumper(
                &units::fixed(self.bumper_coverage.to_degrees(), 0),
                &units::figure(self.bumper_trigger * 1000.),
            ),
        );
        if let Some(imu) = self.imu {
            add(s::sensor_imu(), Part::Imu, [imu[0], imu[1]], "imu".into());
        }
        for (i, wheel) in self.wheels.iter().enumerate() {
            let name = if i == 0 {
                &s::sensor_left_wheel()
            } else {
                &s::sensor_right_wheel()
            };
            add(
                name.into(),
                Part::Wheel(i),
                [wheel.position[0], wheel.position[1]],
                s::sensor_detail_pulses_per_turn(wheel.ticks_per_rev.round() as u64),
            );
        }
        if let Some(lidar) = &self.lidar {
            add(
                s::sensor_lidar(),
                Part::Lidar,
                [lidar.position[0], lidar.position[1]],
                "lds".into(),
            );
        }
        all.sort_by(|a, b| b.left.cmp(&a.left).then(b.at.0.total_cmp(&a.at.0)));
        all
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_moved_axle_moves_the_drawn_shell() {
        let mut robot = crate::robot_model::ROBOTS[0].sdf.to_string();
        for side in ["0.1195", "-0.1195"] {
            robot = robot.replace(
                &format!("<pose>0 {side} 0.035"),
                &format!("<pose>0.015 {side} 0.035"),
            );
        }
        let file = std::env::temp_dir().join(format!("sweepersim-axle-{}.sdf", std::process::id()));
        std::fs::write(&file, robot).unwrap();
        let geometry = read(file.to_str().unwrap()).unwrap();
        std::fs::remove_file(file).unwrap();
        // Heading +Y: the axle is 15 mm ahead of the shell's centre.
        let (x, y) = geometry.shell_centre(1., 2., std::f64::consts::FRAC_PI_2);
        assert!((x - 1.).abs() < 1e-9 && (y - 1.985).abs() < 1e-9, "{x} {y}");
    }

    #[test]
    fn a_renamed_wall_sensor_is_still_the_wall_sensor() {
        let robot = crate::robot_model::ROBOTS[0]
            .sdf
            .replace("name=\"wall_follow\"", "name=\"side_eye\"");
        let file = std::env::temp_dir().join(format!("sweepersim-eye-{}.sdf", std::process::id()));
        std::fs::write(&file, robot).unwrap();
        let callouts = read(file.to_str().unwrap()).unwrap().callouts();
        std::fs::remove_file(file).unwrap();
        let wall = callouts
            .iter()
            .find(|c| c.at == (0.03918, -0.16021))
            .unwrap();
        assert_eq!(
            (wall.part, wall.name.as_str()),
            (Part::Wall, s::sensor_wall_follow().as_str())
        );
    }
    #[test]
    fn a_drawing_takes_its_figures_from_the_catalog() {
        let s50 = read("roborock_s50").unwrap();
        assert!(s50.main_brush.is_some_and(|b| b.rpm > 0.));
        assert!(!s50.side_brushes.is_empty() && s50.drive_limits.is_some());
        assert!(s50.height > 0.05 && s50.height < 0.15, "{}", s50.height);
        let samples = |name| read(name).unwrap().lidar.map(|l| l.samples);
        assert_eq!(samples("roborock_s50"), Some(360));
        assert_eq!(samples("xiaomi_mijia_g1_mjstg1"), None);
    }

    #[test]
    fn drawn_sensors_are_where_the_sdf_puts_them() {
        for robot in crate::robot_model::ROBOTS {
            let sdf = roxmltree::Document::parse(robot.sdf).unwrap();
            let numbers = |node: roxmltree::Node| {
                let text = node.text().unwrap();
                let mut v = text.split_whitespace().map(|v| v.parse::<f64>().unwrap());
                (v.next().unwrap(), v.next().unwrap())
            };
            let pose = |tag: &str, name: &dyn Fn(&str) -> bool| {
                sdf.descendants()
                    .filter(|n| n.has_tag_name(tag) && n.attribute("name").is_some_and(name))
                    .filter_map(|n| n.children().find(|c| c.has_tag_name("pose")))
                    .map(numbers)
                    .collect::<Vec<_>>()
            };
            let receivers: Vec<_> = sdf
                .descendants()
                .filter(|n| n.tag_name().name() == "receivers")
                .flat_map(|n| n.descendants())
                .filter(|n| n.tag_name().name() == "position")
                .map(numbers)
                .collect();
            let geometry = read(robot.name).unwrap();
            let callouts = geometry.callouts();
            for c in &callouts {
                let allowed = match c.part {
                    Part::Cliff(_) => pose("sensor", &|n| n.starts_with("cliff_")),
                    Part::Proximity => pose("sensor", &|n| n.starts_with("proximity_")),
                    Part::Wall => pose("sensor", &|n| n == "wall_follow"),
                    Part::Imu => pose("sensor", &|n| n == "imu"),
                    Part::Lidar => pose("sensor", &|n| n == "lds"),
                    Part::Wheel(_) => pose("link", &|n| n.starts_with("wheel_")),
                    Part::Dock => receivers.clone(),
                    Part::Bumper => continue,
                };
                assert!(
                    allowed.contains(&c.at),
                    "{}: {} at {:?}, SDF {allowed:?}",
                    robot.name,
                    c.name,
                    c.at
                );
            }
            let cliffs = callouts
                .iter()
                .filter(|c| matches!(c.part, Part::Cliff(_)))
                .count();
            assert_eq!(
                cliffs,
                pose("sensor", &|n| n.starts_with("cliff_")).len(),
                "{}",
                robot.name
            );
        }
    }
}
