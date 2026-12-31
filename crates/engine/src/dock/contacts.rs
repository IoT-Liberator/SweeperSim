// SPDX-License-Identifier: Apache-2.0
//! The charging contacts: what they are and when the robot is seated.
//!
//! A contact is a rectangle: flat, facing down on the robot and up on the
//! station, or upright, facing the way its description says. A station's spring
//! gives way against the direction it faces.

use super::*;

/// One contact, in its robot's or station's frame.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Contact {
    /// The middle of its face, at a spring's free height.
    pub at: [f64; 3],
    /// Where an upright face looks, radians from +X; none for a flat one.
    pub facing: Option<f64>,
}

impl Contact {
    /// `x y z` for a flat contact, `x y z yaw` for an upright one.
    pub(crate) fn parse(text: &str) -> Option<Self> {
        let values: Option<Vec<f64>> = text
            .split_ascii_whitespace()
            .map(|w| w.parse().ok().filter(|n: &f64| n.is_finite()))
            .collect();
        match values?[..] {
            [x, y, z] => Some(Self {
                at: [x, y, z],
                facing: None,
            }),
            [x, y, z, yaw] => Some(Self {
                at: [x, y, z],
                facing: Some(yaw),
            }),
            _ => None,
        }
    }

    /// The directions of its width and height: x and y of a flat face, across
    /// and up of an upright one.
    fn sides(&self) -> [Vector; 2] {
        match self.facing {
            None => [Vector::X, Vector::Y],
            Some(yaw) => [Vector::new(-yaw.sin(), yaw.cos(), 0.), Vector::Z],
        }
    }

    /// The way a station's face looks.
    fn normal(&self) -> Vector {
        self.facing
            .map_or(Vector::Z, |yaw| Vector::new(yaw.cos(), yaw.sin(), 0.))
    }

    /// How far back from a station's origin along +X a robot's contact stands
    /// when this spring is pressed by `depth`.
    pub(super) fn pressed_x(&self, depth: f64) -> f64 {
        self.at[0] - self.facing.map_or(0., |yaw| depth / yaw.cos())
    }
}

impl Dock {
    pub fn seated(&self, body: &Body) -> bool {
        let Some(robot) = &self.board else {
            return false;
        };
        let relative = self.base.inverse() * chassis(body, self.shell_x);
        let [w, h] = robot.pad_size.map(|s| s * 0.5);
        let [a, b] = self.size.map(|s| s * 0.5);
        // Clip each tilted pad to its spring face and to the useful part
        // of the stroke. Along the normal, 0 is the free height, and the
        // face goes below it under load.
        robot.pads.iter().zip(&self.springs).all(|(pad, spring)| {
            let d = relative * Vector::from(pad.at) - Vector::from(spring.at);
            let [across, up] = pad.sides().map(|side| relative.rotation * side);
            let u = w * across;
            let v = h * up;
            let [right, top] = spring.sides();
            let out = spring.normal();
            let mut poly = vec![d - u - v, d + u - v, d + u + v, d - u + v];
            let mut clipped = Vec::new();
            for (normal, limit) in [
                (right, a),
                (-right, a),
                (top, b),
                (-top, b),
                (out, -self.min_compression),
                (-out, self.travel),
            ] {
                clipped.clear();
                let mut prev = *poly.last().unwrap();
                let mut dp = normal.dot(prev) - limit;
                for &pt in &poly {
                    let dt = normal.dot(pt) - limit;
                    if (dp <= 0.) != (dt <= 0.) {
                        clipped.push(prev + (pt - prev) * (dp / (dp - dt)));
                    }
                    if dt <= 0. {
                        clipped.push(pt);
                    }
                    (prev, dp) = (pt, dt);
                }
                if clipped.len() < 3 {
                    return false;
                }
                std::mem::swap(&mut poly, &mut clipped);
            }
            // Area projected onto the spring, in square metres.
            let mut prev = *poly.last().unwrap();
            let mut twice = 0.;
            for pt in poly {
                twice += right.dot(prev) * top.dot(pt) - top.dot(prev) * right.dot(pt);
                prev = pt;
            }
            twice.abs() >= 2. * self.min_overlap_m2
        })
    }
}
