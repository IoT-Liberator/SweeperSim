// SPDX-License-Identifier: Apache-2.0
//! Closed loop: a synthetic controller talks to the stock MCU via USART2.
//! Only observed TIM3/GPIO outputs enter the physics. Reports originate in
//! the firmware UART, and are decoded after wire framing and CRC validation.
//!
//! Physics computation (dynamics, contact, encoder edges, IMU sampling,
//! LiDAR ray-casting) runs on the persistent `sweepersim-physics` worker thread.
//! This module keeps the MCU-side bookkeeping: sequence numbers, TLV
//! reports, and the queue of input changes the worker has computed ahead.
//! All `s50_stm32` peripheral writes happen here on the MCU thread, never
//! on the worker.
//!
//! At each 2.5 ms boundary the worker integrates the span that starts there
//! with the duties held, which are the time-weighted means of the drive
//! outputs over the span that ended at that boundary (see
//! [`motors::DutyMean`]): a pulse shorter than a span acts through its
//! length, wherever it falls, and the actuation stays one span behind the
//! MCU. Every input change it returns carries its own tick
//! inside that span; the queue applies it exactly at that tick, the bench
//! making that tick a batch deadline.
use crate::{
    sensors::floor,
    sensors::lidar,
    sensors::motors,
    s50_wiring,
    physics,
    robot,
    observe::latest_io,
    Bench,
    tick::PER_MS,
};
use s50_stm32::Mcu;
use sweepersim_s50_serial_link::Tlv7;
use std::collections::VecDeque;
use std::fmt::Write as _;
use std::io::Write as _;

#[cfg(test)]
mod wall_tests;

mod duty_trace;
mod speed_command;
mod wall;
mod drive;
mod interventions;
mod publish;
pub(crate) use duty_trace::*;
pub use wall::*;

pub struct Motion {
    pub command: [f32; 2],
    /// The robot as the latest snapshot saw it.
    pub body: physics::Body,
    /// Duties applied over the current span: the means of the previous one.
    pub duty: [f64; 2],
    /// The drive outputs sampled between boundaries.
    mean: motors::DutyMean,
    trace: Option<DutyTrace>,
    /// Rim speeds at the latest snapshot, m/s.
    pub wheels: [f64; 2],
    /// Rising encoder edges applied, and the encoder levels.
    pub pulses: [u64; 2],
    pub levels: [bool; 2],
    #[cfg(test)]
    pub(crate) unplug_encoder: [bool; 2],
    floor: floor::Floor,
    feedback: motors::Feedback,
    pub wall: Wall,
    pub inputs: crate::bench::switch_inputs::Inputs,
    /// Input changes computed ahead, in tick order, not yet applied. This
    /// is state: it outlives the end of any interval the bench runs.
    pub pending: VecDeque<physics::Event>,
    /// Next physics boundary, and the first one: the span grid.
    pub next: Option<u64>,
    pub started: Option<u64>,
    /// First boundary at or after the firmware reported ready: the origin
    /// of the synthetic controller's schedule.
    controller: Option<u64>,
    seq: u8,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    /// Last pair returned for the SPI2 latch. None before the first DRDY
    /// after startup or a board reset, even if the body is at rest.
    pub(crate) imu_sample: Option<([i16; 3], [i16; 3])>,
    /// Only the mechanical half is known when the step returns. Finish it
    /// after the board applies all input changes due at this tick.
    live: Option<latest_io::RobotLiveV1>,
    captured: Option<Box<physics::Captured>>,
    pub reports: Vec<(u64, Tlv7)>,
    pub received: u64,
}

impl Motion {
    fn new(trace: Option<DutyTrace>, feedback: motors::Feedback, wall: Wall) -> Self {
        Self {
            command: Default::default(),
            body: Default::default(),
            duty: Default::default(),
            mean: Default::default(),
            trace,
            wheels: Default::default(),
            pulses: Default::default(),
            levels: Default::default(),
            #[cfg(test)]
            unplug_encoder: Default::default(),
            floor: Default::default(),
            feedback,
            wall,
            inputs: Default::default(),
            pending: Default::default(),
            next: Default::default(),
            started: Default::default(),
            controller: Default::default(),
            seq: Default::default(),
            accel: Default::default(),
            gyro: Default::default(),
            imu_sample: Default::default(),
            live: Default::default(),
            captured: Default::default(),
            reports: Default::default(),
            received: Default::default(),
        }
    }

    fn seq(&mut self) -> u8 {
        self.seq = if self.seq == 255 { 1 } else { self.seq + 1 };
        self.seq
    }
    pub(crate) fn message(&mut self, kind: u8, payload: &[u8]) -> Vec<u8> {
        let mut bytes = vec![0xd0, 2, 0, self.seq(), kind, payload.len() as u8];
        bytes.extend(payload);
        sweepersim_s50_serial_link::encode(&bytes)
    }
    pub fn acknowledge(&mut self, sequence: u8) -> Vec<u8> {
        self.message(0xd1, &[sequence])
    }
    pub fn record(&mut self, tick: u64, report: Tlv7) {
        self.received += 1;
        self.reports.push((tick, report));
    }
    /// Request an IMU sample from the physics worker.
    pub fn sensors(&mut self, phy: &physics::PhysicsHandle) -> ([i16; 3], [i16; 3]) {
        match phy.send(physics::Request::Imu) {
            physics::Reply::Imu { raw, accel, gyro } => {
                self.accel = accel;
                self.gyro = gyro;
                self.imu_sample = Some(raw);
                raw
            }
            _ => unreachable!(),
        }
    }
    /// Take the robot's state from a worker snapshot for the next report.
    pub fn observe(&mut self, snap: &physics::Snapshot) {
        self.body = physics::Body {
            pose: snap.pose,
            z: snap.z,
            roll: snap.roll,
            pitch: snap.pitch,
            ..self.body
        };
        self.wheels = snap.wheels;
        self.inputs.set_compression(snap.compression);
    }
    /// Queue input changes, keeping tick order; changes at the same tick
    /// keep the order they arrived in.
    pub fn queue(&mut self, events: impl IntoIterator<Item = physics::Event>) {
        self.pending.extend(events);
        self.pending.make_contiguous().sort_by_key(|e| e.tick);
    }
    pub fn describe(&self, out: &mut String) {
        let b = &self.body;
        write!(out,",\"motion\":{{\"command\":{:?},\"duty\":{:?},\"wheels\":{:?},\"pose\":{:?},\"z\":{:?},\"roll\":{:?},\"pitch\":{:?},\"pulses\":{:?},\"imuA\":{:?},\"imuG\":{:?},\"received\":{},\"reports\":[",
            self.command,self.duty,self.wheels,b.pose,b.z,b.roll,b.pitch,self.pulses,self.accel,self.gyro,self.received).unwrap();
        for (i, (tick, r)) in self.reports.iter().enumerate() {
            if i > 0 {
                out.push(',')
            }
            write!(
                out,
                "{{\"tick\":{tick},\"ms\":{},\"wheels\":{:?},\"values\":[",
                r.mcu_ms, r.wheels
            )
            .unwrap();
            for (n, v) in r
                .accel_xyz
                .iter()
                .chain(&r.gyro_xyz)
                .chain(&r.quaternion_xyzw)
                .chain([&r.filtered_mean_counts])
                .enumerate()
            {
                if n > 0 {
                    out.push(',')
                }
                if v.is_finite() {
                    write!(out, "{v}").unwrap();
                } else {
                    out.push_str("null")
                }
            }
            out.push_str("]}");
        }
        out.push_str("]}");
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod firmware_reference;
