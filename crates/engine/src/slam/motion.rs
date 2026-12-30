// SPDX-License-Identifier: Apache-2.0
//! Odometry from the wheels' counts and the gyro, with slip, standstill and
//! gyro bias.

use super::{Geometry, Motion, Pose, AP_HZ, MS};
use std::collections::VecDeque;

#[derive(Clone, Copy, Default)]
pub(super) struct MotionExtent {
    pub driven: [f64; 2],
    pub unknown: [f64; 2],
}

#[derive(Clone, Copy)]
struct Knot {
    tick: u64,
    pose: Pose,
    segment: u64,
    ds: f64,
    dyaw: f64,
    slip: bool,
    extent: MotionExtent,
    quiet_since: Option<u64>,
    gyro_integral: f64,
    elapsed: f64,
    merged: bool,
}

#[derive(Default)]
pub(super) struct Odometry {
    knots: VecDeque<Knot>,
    previous: Option<Motion>,
    bias: Option<f64>,
    still: bool,
    slip_until: u64,
    bumper_since: Option<u64>,
    bumper_ranges: VecDeque<(u64, u64)>,
}

impl Odometry {
    pub fn push(&mut self, tick: u64, report: Motion, g: Geometry) {
        let (Some(last), Some(prev)) = (self.knots.back().copied(), self.previous) else {
            self.knots.push_back(Knot {
                tick,
                pose: Pose::default(),
                segment: 0,
                ds: 0.0,
                dyaw: 0.0,
                slip: false,
                extent: MotionExtent::default(),
                quiet_since: None,
                gyro_integral: 0.0,
                elapsed: 0.0,
                merged: false,
            });
            self.previous = Some(report);
            return;
        };
        let dt = report.mcu_ms.saturating_sub(prev.mcu_ms);
        let counts =
            std::array::from_fn::<_, 2, _>(|i| report.wheels[i].wrapping_sub(prev.wheels[i]));
        let [dl, dr] = std::array::from_fn(|i| f64::from(counts[i]) * g.metres_per_count[i]);
        let seconds = dt as f64 / 1000.0;
        // The extra count covers encoder quantization at the interval ends.
        let gyro_limit = (g.max_wheel_m_s[0] + g.max_wheel_m_s[1]) / g.track;
        let continuous = tick - last.tick <= 60 * MS
            && (1..=60).contains(&dt)
            && dl.abs() <= seconds * g.max_wheel_m_s[0] + g.metres_per_count[0].abs()
            && dr.abs() <= seconds * g.max_wheel_m_s[1] + g.metres_per_count[1].abs()
            && report.gyro_z.abs() <= gyro_limit
            && prev.gyro_z.abs() <= gyro_limit;
        if !continuous {
            self.still = false;
            if tick == last.tick {
                self.knots.pop_back();
            }
            // A discontinuity holds the pose. Accumulate the missing
            // motion's full physical envelope separately from driven motion.
            let previous_tick = if tick == last.tick {
                self.knots.back().map_or(last.tick, |k| k.tick)
            } else {
                last.tick
            };
            let gap = (tick - previous_tick) as f64 / AP_HZ as f64;
            let max_speed = (g.max_wheel_m_s[0] + g.max_wheel_m_s[1]) / 2.0;
            let mut extent = last.extent;
            extent.unknown[0] += max_speed * gap;
            extent.unknown[1] += gyro_limit * gap;
            self.knots.push_back(Knot {
                tick,
                segment: last.segment + 1,
                ds: 0.0,
                dyaw: 0.0,
                slip: false,
                extent,
                quiet_since: None,
                merged: false,
                ..last
            });
        } else {
            let gyro = (report.gyro_z + prev.gyro_z) / 2.0;
            let quiet_since = (counts == [0, 0] && self.bumper_since.is_none())
                .then(|| last.quiet_since.unwrap_or(last.tick));
            let corrected = gyro - self.bias.unwrap_or(0.0);
            self.still = quiet_since.is_some_and(|start| tick - start >= 100 * MS)
                && corrected.abs() + 1e-12 < 0.1_f64.to_radians();
            let dg = corrected * seconds;
            let dw = (dr - dl) / g.track;
            if (dg - dw).abs() > 2.0_f64.to_radians() {
                self.slip_until = tick.saturating_add(200 * MS);
            }
            let slip = last.tick < self.slip_until || self.bumper_since.is_some();
            let ds = (dl + dr) / 2.0;
            let dyaw = if self.still {
                0.0
            } else if slip {
                dg
            } else {
                0.8 * dg + 0.2 * dw
            };
            let pose = last.pose.compose(Pose::arc(ds, dyaw));
            let mut extent = last.extent;
            extent.driven[0] += ds.abs();
            extent.driven[1] += dyaw.abs();
            let merged = tick == last.tick;
            if merged {
                self.knots.pop_back();
            }
            self.knots.push_back(Knot {
                tick,
                pose,
                ds,
                dyaw,
                slip: slip || (merged && last.slip),
                extent,
                quiet_since,
                gyro_integral: last.gyro_integral + gyro * seconds,
                elapsed: last.elapsed + seconds,
                merged,
                ..last
            });
        }
        self.previous = Some(report);
        let cutoff = tick.saturating_sub(2 * AP_HZ);
        while self.knots.get(1).is_some_and(|k| k.tick < cutoff) {
            self.knots.pop_front();
        }
        while self.bumper_ranges.front().is_some_and(|r| r.1 < cutoff) {
            self.bumper_ranges.pop_front();
        }
    }

    pub fn bumper(&mut self, tick: u64, pressed: bool) {
        if pressed {
            self.bumper_since.get_or_insert(tick);
        } else if let Some(start) = self.bumper_since.take() {
            let end = tick.saturating_add(200 * MS);
            self.bumper_ranges.push_back((start, end));
            self.slip_until = self.slip_until.max(end);
        }
    }

    pub fn slip_between(&self, start: u64, end: u64) -> bool {
        self.bumper_since.is_some_and(|t| t <= end)
            || self
                .bumper_ranges
                .iter()
                .any(|&(a, b)| a <= end && b >= start)
            || self
                .knots
                .iter()
                .skip(self.knots.partition_point(|k| k.tick < start))
                .take_while(|k| k.tick <= end)
                .any(|k| k.slip)
            || self
                .knots
                .get(self.knots.partition_point(|k| k.tick <= end))
                .is_some_and(|k| k.slip)
    }

    pub fn bracket_end(&self, tick: u64) -> Option<u64> {
        self.knots
            .get(self.knots.partition_point(|k| k.tick < tick))
            .map(|k| k.tick)
    }

    fn interpolated(&self, tick: u64) -> Option<Knot> {
        let at = self.knots.partition_point(|k| k.tick < tick);
        let b = *self.knots.get(at)?;
        if b.tick == tick {
            return Some(b);
        }
        let a = *self.knots.get(at.checked_sub(1)?)?;
        if a.segment != b.segment {
            return None;
        }
        let f = (tick - a.tick) as f64 / (b.tick - a.tick) as f64;
        let pose = if b.merged {
            // Co-delivered reports each advance the endpoint. Their AP times
            // cannot be separated, so interpolate between the two AP knots.
            Pose {
                x: a.pose.x + f * (b.pose.x - a.pose.x),
                y: a.pose.y + f * (b.pose.y - a.pose.y),
                yaw: super::wrap(a.pose.yaw + f * super::wrap(b.pose.yaw - a.pose.yaw)),
            }
        } else {
            a.pose.compose(Pose::arc(f * b.ds, f * b.dyaw))
        };
        let extent = MotionExtent {
            driven: std::array::from_fn(|i| {
                a.extent.driven[i] + f * (b.extent.driven[i] - a.extent.driven[i])
            }),
            unknown: b.extent.unknown,
        };
        Some(Knot {
            tick,
            pose,
            extent,
            gyro_integral: a.gyro_integral + f * (b.gyro_integral - a.gyro_integral),
            elapsed: a.elapsed + f * (b.elapsed - a.elapsed),
            ..b
        })
    }

    pub fn at(&self, tick: u64) -> Option<(Pose, u64)> {
        let k = self.interpolated(tick)?;
        Some((k.pose, k.segment))
    }

    pub fn distance(&self, tick: u64) -> Option<MotionExtent> {
        self.interpolated(tick).map(|k| k.extent)
    }

    /// The caller confirms unchanged LDS ranges on accepted turns.
    pub fn confirm_stationary(&mut self, since: u64, tick: u64) {
        const MAX_BIAS_RAD_S: f64 = 0.035;
        let (Some(first), Some(knot)) = (self.interpolated(since), self.interpolated(tick)) else {
            return;
        };
        let seconds = knot.elapsed - first.elapsed;
        if seconds > 0.0
            && first.segment == knot.segment
            && knot.quiet_since.is_some_and(|quiet| quiet <= since)
            && !self.slip_between(since, tick)
        {
            let mean = (knot.gyro_integral - first.gyro_integral) / seconds;
            let sample = mean.clamp(-MAX_BIAS_RAD_S, MAX_BIAS_RAD_S);
            let bias = self.bias.get_or_insert(sample);
            *bias += (sample - *bias) * (seconds / 0.5).min(1.0);
        }
    }

    pub fn latest_tick(&self) -> Option<u64> {
        self.knots.back().map(|k| k.tick)
    }

    pub fn latest(&self) -> Option<(u64, Pose, f64, bool)> {
        self.knots
            .back()
            .map(|k| (k.tick, k.pose, self.bias.unwrap_or(0.0), self.still))
    }
}
