// SPDX-License-Identifier: Apache-2.0
//! The charging contacts: when the robot is seated.

use super::*;

impl Dock {
    pub fn seated(&self, body: &Body) -> bool {
        let Some(robot) = &self.board else {
            return false;
        };
        let relative = self.base.inverse() * chassis(body, self.beacon.shell_x);
        let x = relative.rotation * Vector::X;
        let y = relative.rotation * Vector::Y;
        let [w, h] = robot.pad_size.map(|s| s * 0.5);
        let [a, b] = self.size.map(|s| s * 0.5);
        // Clip each tilted pad to its spring face and to the useful part
        // of the stroke. z=0 here is the free height, z decreases under load.
        robot.pads.iter().zip(self.springs).all(|(&pad, spring)| {
            let d = relative * Vector::from(pad) - Vector::from(spring);
            let u = w * x;
            let v = h * y;
            let mut poly = vec![d - u - v, d + u - v, d + u + v, d - u + v];
            let mut clipped = Vec::new();
            for (normal, limit) in [
                (Vector::X, a),
                (-Vector::X, a),
                (Vector::Y, b),
                (-Vector::Y, b),
                (Vector::Z, -self.min_compression),
                (-Vector::Z, self.travel),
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
                twice += prev.x * pt.y - prev.y * pt.x;
                prev = pt;
            }
            twice.abs() >= 2. * self.min_overlap_m2
        })
    }
}
