// SPDX-License-Identifier: Apache-2.0
//! S50 simulation frame: +X forward, +Y left, +Z up. The alignment between
//! this body frame and the physical PCB remains an assumption. Independent
//! axis sweeps through the OEM image preserve XYZ order and signs from the
//! Bosch registers to the decoded UART2 type-7 accelerometer and gyro fields.

pub const GRAVITY: f64 = 9.80665;
use super::noise::gaussian;
pub(crate) use sweepersim_parts::bmi160::{ACCEL_PER_COUNT, GYRO_PER_COUNT};
pub use sweepersim_parts::bmi160::counts as bosch_raw;

/// Rim speed of a drive wheel, m/s, above which it counts as turning for
/// the vibration. About one encoder pitch (0.84 mm) per second: a wheel
/// slower than that gives the firmware no encoder edge within a second,
/// so it is not running in any sense the firmware can see.
pub const DRIVE_TURNING: f64 = 0.001;

/// Actuator activity that shakes the chassis. The engine derives activity
/// from the drive wheels. [`Activity::any`] combines all actuator flags.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Activity {
    pub drive: bool,
    pub brush: bool,
    pub fan: bool,
}

impl Activity {
    /// The drive wheels, from the duty commanded over the span and the rim
    /// speeds in it: running when either wheel is commanded or turning.
    pub fn of_drive(duty: [f64; 2], rim_speed: [f64; 2]) -> Self {
        let drive = duty.iter().any(|d| *d != 0.0) || rim_speed.iter().any(|v| v.abs() > DRIVE_TURNING);
        Self { drive, ..Self::default() }
    }

    pub fn any(self) -> bool {
        self.drive || self.brush || self.fan
    }
}

/// Measurement noise, bias with its drift, and vibration of one IMU, drawn from the robot
/// model's figures. Every random value is a function of a fixed seed, the
/// sample's tick and the axis, never of a running generator: the same
/// sample gives the same bits whatever was asked before, after a pause or
/// a snapshot, in any run.
///
/// Set `sim:noise_enabled` and `sim:vibration/sim:enabled` in a model file to
/// configure noise (with bias) and vibration independently.
pub struct Noise {
    /// The gaussian noise and bias figures apply.
    pub enabled: bool,
    /// The vibration applies.
    pub vibration: bool,
    figures: crate::description::ImuNoise,
    /// Per-axis bias drawn once, accelerometer then gyroscope.
    bias: [[f64; 3]; 2],
    seed: u64,
}

/// Which stream of random values a draw belongs to.
const NOISE: u64 = 0;
const VIBRATION: u64 = 1;
const BIAS: u64 = 2;
const DRIFT: u64 = 3;

impl Noise {
    pub fn new(figures: Option<crate::description::ImuNoise>, seed: u64) -> Self {
        let figures = figures.unwrap_or(crate::description::ImuNoise { seed, ..Default::default() });
        let mut noise = Self {
            enabled: figures.noise_enabled,
            vibration: figures.vibration.enabled,
            figures,
            bias: [[0.0; 3]; 2],
            seed,
        };
        let bias = |sigma: [f64; 3], group: u64| -> [f64; 3] {
            std::array::from_fn(|i| sigma[i] * gaussian(seed, BIAS, 0, group * 3 + i as u64))
        };
        noise.bias = [bias(figures.accel_bias_stddev, 0), bias(figures.gyro_bias_stddev, 1)];
        noise
    }

    /// The same figures drawn from another seed; `mix` 0 changes nothing.
    pub(crate) fn reseeded(&self, mix: u64) -> Self {
        let mut other = Self::new(Some(self.figures), self.seed ^ mix);
        other.enabled = self.enabled;
        other.vibration = self.vibration;
        other
    }

    /// White noise of the given RMS on every axis, without bias.
    pub(crate) fn white(gyro_rms: f64, accel_rms: f64, seed: u64) -> Self {
        let figures = crate::description::ImuNoise {
            gyro_stddev: [gyro_rms; 3],
            accel_stddev: [accel_rms; 3],
            noise_enabled: true,
            seed,
            ..Default::default()
        };
        Self::new(Some(figures), seed)
    }

    /// The sample taken at `tick` as the sensor reports it: unchanged while
    /// both noise and vibration are off. Vibration is accelerometer only,
    /// white and independent per axis, with the RMS of the moment's
    /// activity.
    pub fn apply(&self, tick: u64, activity: Activity, accel: [f64; 3], gyro: [f64; 3]) -> ([f64; 3], [f64; 3]) {
        if !self.enabled && !self.vibration {
            return (accel, gyro);
        }
        let f = self.figures;
        let (mut accel, mut gyro) = (accel, gyro);
        if self.enabled {
            for i in 0..3 {
                accel[i] += self.bias[0][i] + f.accel_stddev[i] * gaussian(self.seed, NOISE, tick, i as u64)
                    + self.drift(tick, i as u64, f.accel_drift[i], f.accel_drift_time[i]);
                gyro[i] += self.bias[1][i] + f.gyro_stddev[i] * gaussian(self.seed, NOISE, tick, 3 + i as u64)
                    + self.drift(tick, 3 + i as u64, f.gyro_drift[i], f.gyro_drift_time[i]);
            }
        }
        if self.vibration {
            let rms = if activity.any() { f.vibration.active_rms } else { f.vibration.rest_rms };
            for (i, a) in accel.iter_mut().enumerate() {
                *a += rms * gaussian(self.seed, VIBRATION, tick, i as u64);
            }
        }
        (accel, gyro)
    }

    /// The part of the bias that wanders: a new value each `time` seconds,
    /// turned into the next one so that its spread stays `sigma` between.
    fn drift(&self, tick: u64, channel: u64, sigma: f64, time: f64) -> f64 {
        if sigma == 0.0 || time == 0.0 {
            return 0.0;
        }
        let at = tick as f64 / (time * crate::tick::PER_SECOND as f64);
        let (sin, cos) = (at.fract() * std::f64::consts::FRAC_PI_2).sin_cos();
        let value = |k| gaussian(self.seed, DRIFT, k, channel);
        sigma * (value(at as u64) * cos + value(at as u64 + 1) * sin)
    }
}

#[cfg(test)]
mod tests;
