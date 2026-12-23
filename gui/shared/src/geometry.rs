// SPDX-License-Identifier: Apache-2.0
//! What a drawing of a robot takes from its description, as the engine's
//! catalog gives it: metres and radians, +X forward, +Y left, origin at the
//! centre of the shell at floor level.
use crate::{collect, ffi, Result};
use serde::Deserialize;
use std::{f64::consts::FRAC_PI_4, ffi::CString};

#[derive(Clone, Deserialize)]
pub struct Geometry {
    pub radius: f64,
    pub bumper_coverage: f64,
    pub bumper_trigger: f64,
    /// Left, right.
    pub wheels: [Wheel; 2],
    pub rangers: Vec<Ranger>,
    pub lidar: Option<Lidar>,
    pub imu: Option<[f64; 3]>,
    pub dock_receivers: Vec<[f64; 3]>,
}
#[derive(Clone, Deserialize)]
pub struct Wheel {
    pub position: [f64; 3],
    pub radius: f64,
    pub width: f64,
    pub ticks_per_rev: f64,
    pub sample_hz: Option<f64>,
}
/// A floor, wall or proximity sensor.
#[derive(Clone, Deserialize)]
pub struct Ranger {
    pub name: String,
    pub position: [f64; 3],
    pub yaw: f64,
}
#[derive(Clone, Deserialize)]
pub struct Lidar {
    pub position: [f64; 3],
    pub turret_radius: Option<f64>,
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

/// One label of the sensor drawing with the point its line ends at.
pub struct Callout {
    pub name: String,
    pub part: Part,
    pub at: (f64, f64),
    pub left: bool,
}

#[derive(Deserialize)]
struct Robot {
    geometry: Geometry,
}

/// The geometry of the robot that `--robot value` selects.
pub fn read(value: &str) -> Result<Geometry> {
    let extra = CString::new(serde_json::json!([value]).to_string()).map_err(|e| e.to_string())?;
    let mut reply = Vec::<u8>::new();
    if unsafe {
        ffi::catalog(
            extra.as_ptr(),
            collect,
            (&mut reply as *mut Vec<u8>) as usize,
        )
    } != 0
    {
        return Err(String::from_utf8_lossy(&reply).into_owned());
    }
    let mut robots: Vec<Robot> = serde_json::from_slice(&reply).map_err(|e| e.to_string())?;
    Ok(robots.pop().ok_or("The engine lists no robot.")?.geometry)
}

impl Geometry {
    /// One callout per part the robot has: left column, then right, each from
    /// the front to the back.
    pub fn callouts(&self) -> Vec<Callout> {
        let mut all = Vec::new();
        // A part on the centre line goes left, the scanner right.
        let mut add = |name: String, part: Part, at: [f64; 2]| {
            let left = at[1] > 0. || (at[1] == 0. && part != Part::Lidar);
            all.push(Callout {
                name,
                part,
                at: (at[0], at[1]),
                left,
            });
        };
        let mut cliffs = 0;
        for sensor in &self.rangers {
            // "cliff_front_left" reads "Cliff front-left".
            let (kind, place) = sensor.name.split_once('_').unwrap_or((&sensor.name, ""));
            let (name, part) = if sensor.name == "wall_follow" {
                ("Wall follow".into(), Part::Wall)
            } else {
                let mut name = kind.to_string();
                name[..1].make_ascii_uppercase();
                let part = if kind == "cliff" {
                    cliffs += 1;
                    Part::Cliff(cliffs - 1)
                } else {
                    Part::Proximity
                };
                (format!("{name} {}", place.replace('_', "-")), part)
            };
            add(name, part, [sensor.position[0], sensor.position[1]]);
        }
        // One label stands for all the receivers: its line goes to the leftmost.
        if let Some(r) = self
            .dock_receivers
            .iter()
            .max_by(|a, b| a[1].total_cmp(&b[1]))
        {
            add(
                format!("Dock IR ×{}", self.dock_receivers.len()),
                Part::Dock,
                [r[0], r[1]],
            );
        }
        let shell = self.radius * FRAC_PI_4.cos();
        add("Bumper".into(), Part::Bumper, [shell, shell]);
        if let Some(imu) = self.imu {
            add("IMU".into(), Part::Imu, [imu[0], imu[1]]);
        }
        for (i, wheel) in self.wheels.iter().enumerate() {
            let name = if i == 0 { "Left wheel" } else { "Right wheel" };
            add(
                name.into(),
                Part::Wheel(i),
                [wheel.position[0], wheel.position[1]],
            );
        }
        if let Some(lidar) = &self.lidar {
            add(
                "LiDAR".into(),
                Part::Lidar,
                [lidar.position[0], lidar.position[1]],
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
    fn drawn_sensors_are_where_the_sdf_puts_them() {
        for robot in crate::assets::ROBOTS {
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
