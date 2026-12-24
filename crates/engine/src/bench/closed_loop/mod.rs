// SPDX-License-Identifier: Apache-2.0
//! Closed loop: a synthetic controller talks to the stock MCU via USART2.
//! Only observed TIM3/GPIO outputs enter the physics. Reports originate in
//! the firmware UART, and are decoded after wire framing and CRC validation.
//!
//! Physics computation (dynamics, contact, encoder edges, IMU sampling,
//! LiDAR ray-casting) runs on the persistent `sweepersim-physics` worker thread.
//! This module keeps the MCU-side bookkeeping: sequence numbers, TLV
//! reports, and the queue of input changes the worker has computed ahead.
//! The chip is written only on the MCU thread, by `s50_wiring`, never by the
//! worker.
//!
//! At each 2.5 ms boundary the worker integrates the span that starts there
//! with the duties held, which are the time-weighted means of the drive
//! outputs over the span that ended at that boundary (see
//! [`motors::DutyMean`]): a pulse shorter than a span acts through its
//! length, wherever it falls, and the actuation stays one span behind the
//! MCU. Every input change it returns carries its own tick
//! inside that span; the queue applies it exactly at that tick, the bench
//! making that tick a batch deadline.
#[cfg(test)]
use crate::physics;
use crate::{
    observe::latest_io,
    processor::stm32f103::F103,
    s50_wiring,
    world::World,
    Bench,
    tick::PER_MS,
};
use sweepersim_s50_serial_link::Tlv7;
use std::fmt::Write as _;

#[cfg(test)]
mod wall_tests;

mod speed_command;
mod drive;
mod interventions;
mod publish;
pub use crate::s50_wiring::wall::Wall;

pub struct Motion {
    pub command: [f32; 2],
    /// Rising encoder edges applied, and the encoder levels.
    pub pulses: [u64; 2],
    pub levels: [bool; 2],
    #[cfg(test)]
    pub(crate) unplug_encoder: [bool; 2],
    floor: s50_wiring::floor::Floor,
    pub wall: Wall,
    pub inputs: crate::bench::switch_inputs::Inputs,
    /// First boundary at or after the firmware reported ready: the origin
    /// of the synthetic controller's schedule.
    controller: Option<u64>,
    seq: u8,
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    pub reports: Vec<(u64, Tlv7)>,
    pub received: u64,
}

impl Motion {
    fn new(wall: Wall) -> Self {
        Self {
            command: Default::default(),
            pulses: Default::default(),
            levels: Default::default(),
            #[cfg(test)]
            unplug_encoder: Default::default(),
            floor: Default::default(),
            wall,
            inputs: Default::default(),
            controller: Default::default(),
            seq: Default::default(),
            accel: Default::default(),
            gyro: Default::default(),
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
    pub fn describe(&self, world: &World, out: &mut String) {
        let body = world.body.as_ref().expect("a moving body");
        let b = &body.pose;
        write!(out,",\"motion\":{{\"command\":{:?},\"duty\":{:?},\"wheels\":{:?},\"pose\":{:?},\"z\":{:?},\"roll\":{:?},\"pitch\":{:?},\"pulses\":{:?},\"imuA\":{:?},\"imuG\":{:?},\"received\":{},\"reports\":[",
            self.command,body.duty,body.wheels,b.pose,b.z,b.roll,b.pitch,self.pulses,self.accel,self.gyro,self.received).unwrap();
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
