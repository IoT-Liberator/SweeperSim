// SPDX-License-Identifier: Apache-2.0
use core::f32::consts::{PI, TAU};
pub use libm::{atan2f, ceilf, cosf, expf, fabsf, floorf, hypotf, sinf, sqrtf};

#[derive(Clone, Copy, Default)]
pub struct Pose {
    pub x: f32,
    pub y: f32,
    pub th: f32,
}

pub fn wrap(mut a: f32) -> f32 {
    while a > PI {
        a -= TAU;
    }
    while a < -PI {
        a += TAU;
    }
    a
}

impl Pose {
    /// Robot-frame point to world frame.
    pub fn apply(&self, x: f32, y: f32) -> (f32, f32) {
        let (s, c) = (sinf(self.th), cosf(self.th));
        (self.x + c * x - s * y, self.y + s * x + c * y)
    }
    /// World point to robot frame.
    pub fn inverse(&self, x: f32, y: f32) -> (f32, f32) {
        let (s, c) = (sinf(self.th), cosf(self.th));
        let (dx, dy) = (x - self.x, y - self.y);
        (c * dx + s * dy, -s * dx + c * dy)
    }
    pub fn dist(&self, x: f32, y: f32) -> f32 {
        hypotf(x - self.x, y - self.y)
    }
}
