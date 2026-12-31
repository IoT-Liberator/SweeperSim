// SPDX-License-Identifier: Apache-2.0
//! The figures a drawing of the robot takes from its description.

use super::*;
use crate::session::{Geometry, Lidar, Ranger, RangerKind, Wheel};

impl Robot {
    /// How high the body reaches above the floor, m.
    pub(crate) fn height(&self) -> f64 {
        let model = &self.model;
        let shapes = model
            .links
            .iter()
            .flat_map(|link| link.collisions.iter().map(move |shape| (link, shape)));
        shapes
            .map(|(link, shape)| {
                let (of_link, of_shape) = (rotation(link.pose), rotation(shape.pose));
                let turned: [[f64; 3]; 3] = std::array::from_fn(|i| {
                    std::array::from_fn(|k| (0..3).map(|j| of_link[i][j] * of_shape[j][k]).sum())
                });
                let centre = link.pose[2]
                    + rotate(&of_link, [shape.pose[0], shape.pose[1], shape.pose[2]])[2];
                let up = turned[2];
                let above = match shape.shape {
                    Shape::Cylinder { radius, length } => {
                        up[2].abs() * length / 2.0 + radius * (1.0 - up[2] * up[2]).max(0.0).sqrt()
                    }
                    Shape::Box { size } => (0..3).map(|i| up[i].abs() * size[i] / 2.0).sum(),
                    Shape::Sphere { radius } => radius,
                };
                centre + above
            })
            .fold(0.0, f64::max)
    }

    /// How high the scanner's plane is, m, on a robot with a scanner.
    pub(crate) fn scan_height(&self) -> Option<f64> {
        let sensor = self.model.sensors.iter().find(|s| s.name == "lds")?;
        let link = &self.model.links[sensor.link];
        Some(
            link.pose[2]
                + rotate(
                    &rotation(link.pose),
                    [sensor.pose[0], sensor.pose[1], sensor.pose[2]],
                )[2],
        )
    }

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
            height: self.height(),
            radius: self.radius,
            bumper_coverage: model.bumper_coverage,
            bumper_trigger: model.bumper_trigger,
            wheels: std::array::from_fn(|i| {
                // `Model::parse` has checked the two drives and their tyres.
                let name = ["drive_left", "drive_right"][i];
                let joint = model
                    .joints
                    .iter()
                    .find(|j| j.name == name)
                    .expect("a drive joint");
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
            lidar: sensor("lds").zip(self.lidar).map(|(s, scanner)| Lidar {
                samples: scanner.bins as usize,
                position: placed(s),
                turret_radius: cylinder(&model.links[s.link], "turret").map(|(radius, _)| radius),
            }),
            imu: sensor("imu").map(placed),
            dock_receivers: model.dock_receivers.clone(),
            main_brush: model.main_brush,
            side_brushes: model.side_brushes.clone(),
            drive_limits: self.drive_limits,
        }
    }
}
