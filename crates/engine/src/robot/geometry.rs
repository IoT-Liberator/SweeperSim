// SPDX-License-Identifier: Apache-2.0
//! The figures a drawing of the robot takes from its description.

use super::*;
use crate::session::{Geometry, Lidar, Ranger, RangerKind, Wheel};

impl Robot {
    pub(crate) fn geometry(&self) -> Geometry {
        let model = &self.model;
        let at = |link: &Link, pose: &[f64; 6]| {
            let offset = rotate(&rotation(link.pose), [pose[0], pose[1], pose[2]]);
            std::array::from_fn(|i| link.pose[i] + offset[i])
        };
        let placed = |sensor: &Sensor| at(&model.links[sensor.link], &sensor.pose);
        let cylinder = |link: &Link, name: &str| {
            link.collisions.iter().find_map(|c| match c.shape {
                Shape::Cylinder { radius, length } if c.name == name => Some((radius, length)),
                _ => None,
            })
        };
        let sensor = |name: &str| model.sensors.iter().find(|s| s.name == name);
        Geometry {
            radius: self.radius,
            bumper_coverage: model.bumper_coverage,
            bumper_trigger: model.bumper_trigger,
            wheels: std::array::from_fn(|i| {
                // `Model::parse` has checked the two drives and their tyres.
                let name = ["drive_left", "drive_right"][i];
                let joint = model.joints.iter().find(|j| j.name == name).expect("a drive joint");
                let link = &model.links[joint.child];
                let (radius, width) = cylinder(link, "tyre").expect("a tyre");
                Wheel {
                    position: [link.pose[0], link.pose[1], link.pose[2]],
                    radius,
                    width,
                    ticks_per_rev: model.encoder_ticks[i],
                    sample_hz: model.encoder_rate[i],
                }
            }),
            rangers: model
                .sensors
                .iter()
                .filter(|s| s.kind == "lidar" && s.name != "lds")
                .map(|s| Ranger {
                    name: s.name.clone(),
                    // As the readings are taken: physics/readings.rs and the
                    // wall input of the MCU.
                    kind: if s.name.starts_with("cliff_") {
                        RangerKind::Floor
                    } else if s.name == "wall_follow" || s.wall.is_some() {
                        RangerKind::Wall
                    } else {
                        RangerKind::Proximity
                    },
                    position: placed(s),
                    yaw: model.links[s.link].pose[5] + s.pose[5],
                    trigger: s.threshold,
                })
                .collect(),
            lidar: sensor("lds").map(|s| Lidar {
                position: placed(s),
                turret_radius: cylinder(&model.links[s.link], "turret").map(|(radius, _)| radius),
            }),
            imu: sensor("imu").map(placed),
            dock_receivers: model.dock_receivers.clone(),
            side_brushes: model.side_brushes,
        }
    }
}
