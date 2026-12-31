// SPDX-License-Identifier: Apache-2.0
//! What one robot's scanner is: its geometry and timing, where its beams
//! point and how far its range errs.

use super::*;

/// [`Sensor::phase`] of a description that does not say it: 98.4 degrees, the
/// S50's laser convention as assumed from interoperability analysis, not
/// measured.
pub const DEFAULT_PHASE: f64 = 98.4_f64.to_radians();

/// Geometry and timing of one robot's scanner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sensor {
    /// A robot without a scanner still uses the grid as its floor plan.
    pub enabled: bool,
    /// Optical origin ahead of the axle midpoint, m.
    pub forward: f64,
    /// The angle, clockwise, from the scanner's zero direction (the robot's
    /// heading) to bin 0, in radians.
    pub phase: f64,
    /// How much farther clockwise this robot's beams leave than `phase`, which
    /// stays what its software counts with, radians.
    pub zero_error: f64,
    /// Farthest and nearest distance that yields an echo, m.
    pub range: f64,
    pub range_min: f64,
    /// Rotations per second and samples per rotation.
    pub hz: f64,
    pub bins: u64,
    /// The emitting lens on the rotating head: its distance from the
    /// turntable axis in metres, and the angle in radians by which the
    /// direction from the axis to the lens is turned off the direction
    /// opposite to the beam, towards the side the head turns to (clockwise).
    /// Zero radius puts the lens on the axis.
    pub lens: [f64; 2],
    /// Time in seconds the robot's software assumes between two steps
    /// within a sector of a frame (interoperability analysis). Zero applies no sector timing.
    pub sector_time: f64,
    /// The angle in radians by which the beam leaves upwards of the scanner's
    /// own plane, the same all round the turn.
    pub elevation: f64,
    /// The width of the laser's beam. None: a line.
    pub beam: Option<Beam>,
    /// Zero: the ranges are exact.
    pub noise: RangeNoise,
}

/// The scanner's range error: two gaussian parts, each a standard deviation
/// of `[at no distance, for each metre of distance]`, in metres.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct RangeNoise {
    /// Drawn for every ray.
    pub ray: [f64; 2],
    /// Drawn once a turn and shared by all its rays.
    pub turn: [f64; 2],
}

impl Sensor {
    /// The geometry used until a robot's own scanner is attached.
    pub const REFERENCE: Self = Self {
        enabled: true,
        forward: 0.031,
        phase: DEFAULT_PHASE,
        zero_error: 0.0,
        range: 6.0,
        range_min: 0.0,
        hz: 5.0,
        bins: 360,
        lens: [0.0; 2],
        sector_time: 0.0,
        elevation: 0.0,
        beam: None,
        noise: RangeNoise {
            ray: [0.0; 2],
            turn: [0.0; 2],
        },
    };
    /// Board tick of sample `n` after the scene's epoch. The sample rate
    /// need not divide the board clock.
    pub(super) fn due(&self, n: u64) -> u64 {
        (n as f64 * crate::tick::PER_SECOND as f64 / (self.hz * self.bins as f64)).round() as u64
    }

    /// Position of a sample within its sector of the frame, as the robot
    /// software's angle correction counts it (interoperability analysis): sectors of 12 samples from sample 30 to
    /// 353, of 18 across the wrap. Only the 360-sample frame has them; with
    /// any other `bins` the result is 0. [`Sensor::beam_angle`] multiplies
    /// it by the per-step correction when `sector_time` is not 0.
    pub fn sector_step(&self, bin: u64) -> u64 {
        if self.bins != 360 {
            0
        } else if (30..354).contains(&bin) {
            (bin - 6) % 12
        } else {
            (bin + 6) % 360 % 18
        }
    }

    /// Direction of the beam for `bin`, in radians, relative to the
    /// scanner's zero direction (the robot's heading): counterclockwise
    /// positive, so the values are negative and decrease with `bin`, since
    /// the head turns clockwise. It is `-phase - TAU * bin / bins`, plus,
    /// when `sector_time` is not 0, `sector_step(bin) * (TAU / bins - spin *
    /// sector_time)`; that term vanishes when `sector_time` is 0. `spin` is
    /// the head's rotation rate in rad/s (rpm * TAU / 60, where the
    /// packet's speed field is rpm * 64). Not wrapped.
    ///
    /// To get the beam's direction in the world frame use
    /// [`Sensor::beam_angle_at`], which gives exactly the angle that
    /// `Lidar` casts with; `yaw + beam_angle(..)` may differ from it by rounding
    /// (a few ulps of the angle: under 2e-15 rad for headings within a turn) because the additions come in another order.
    pub fn beam_angle(&self, bin: u64, spin: f64) -> f64 {
        self.beam_angle_at(0.0, bin, spin)
    }

    /// [`Sensor::beam_angle`] for a scanner whose zero direction points
    /// along `yaw` (counterclockwise from +X, radians): the beam's world
    /// direction, bit-identical to the one `Lidar` casts. The operations run
    /// in the order `((yaw - (phase + zero_error)) - TAU * bin / bins) +
    /// sector_term`.
    pub fn beam_angle_at(&self, yaw: f64, bin: u64, spin: f64) -> f64 {
        let mut angle = yaw - (self.phase + self.zero_error) - TAU * bin as f64 / self.bins as f64;
        if self.sector_time != 0.0 {
            // The robot software's per-sector correction: each step into the
            // sector turns the head by the nominal bin angle less what it
            // turns in the time that software assumes for a step.
            let step = TAU / self.bins as f64 - spin * self.sector_time;
            angle += self.sector_step(bin) as f64 * step;
        }
        angle
    }

    /// Position of the emitting lens relative to the turntable axis, for a
    /// beam travelling in direction `angle` (radians, in whatever frame the
    /// result is wanted in: pass a world-frame beam angle to get a
    /// world-frame offset). The lens lies `lens[0]` metres from the axis,
    /// `lens[1]` radians off the direction opposite to the beam, towards the
    /// side the head turns to (for a beam along +X: at `(-r cos t, -r sin
    /// t)`). `[0.0, 0.0]` when the radius is 0. Ranges are measured from this
    /// point, not from the axis.
    pub fn lens_offset(&self, angle: f64) -> [f64; 2] {
        let (dy, dx) = angle.sin_cos();
        let [radius, tilt] = self.lens;
        if radius == 0.0 {
            [0.0, 0.0]
        } else {
            let (sin, cos) = tilt.sin_cos();
            [
                radius * (-cos * dx + sin * dy),
                radius * (-cos * dy - sin * dx),
            ]
        }
    }
}
