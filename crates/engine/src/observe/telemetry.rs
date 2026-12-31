// SPDX-License-Identifier: Apache-2.0
//! Private per-run telemetry. The producer owns the timeline, the file
//! thread owns the descriptor. Only shutdown can wait for the writer.

use crate::library_runner::stuck_library;
use crate::{
    observe::latest_io::RobotLiveV1, observe::physics_history::PhysicsV1,
    observe::true_pose::TruthV1,
};
use std::fs::File;
use std::io::{self, Write};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::{self, JoinHandle};
use sweepersim_error::{Context, Error};

const HZ: u32 = crate::tick::PER_SECOND as u32;
const BLOCK: usize = 32 * 1024;
const SAMPLE: u16 = 232 + 144 + 184;
const DIGITAL: u32 = 0x0fff_ffff;
const POWER: u16 = 4 + 18 * 4;

// Kind 5 flags for the optional electrical stream in RSimTLM2.
const FEEDBACK: u32 = 1;
const CURRENTS: u32 = 1 << 1;
const WINDING: u32 = 1 << 2;
const PACK: u32 = 1 << 3;
const SEATED: u32 = 1 << 4;
const RATED: u32 = 1 << 5;
const GATE: u32 = 1 << 6;
const PILOT: u32 = 1 << 7;
const DETECTOR: u32 = 1 << 8;
const CUT: u32 = 1 << 9;

// Encode each numeric field explicitly. Never serialize padding or pointers.
macro_rules! le {
    ($out:expr; $($n:expr),+ $(,)?) => {
        $(($out).extend_from_slice(&($n).to_le_bytes());)+
    };
}

enum Batch {
    Data(Vec<u8>),
    Finish(Result<Vec<u8>, &'static str>),
}

/// What a board's power section sees of the station's supply.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Supply {
    /// Rated voltage stands at the robot's contacts.
    pub rated: bool,
    /// The switch in front of the charger lets it through.
    pub gate: bool,
}

#[derive(Debug)]
pub(crate) struct Recorder {
    tx: SyncSender<Batch>,
    power_enabled: bool,
    /// Each compass: bus, address and gains; address 0 for none.
    qmc: [(u8, u8, [f64; 4]); 2],
    bytes: Vec<u8>,
    sent: u64,
    index: Vec<(u64, u64)>,
    last: u64,
    epoch: u32,
    levels: Option<u32>,
    failure: Option<&'static str>,
}

#[derive(Debug)]
pub(crate) struct Writer(JoinHandle<io::Result<()>>);

pub(crate) fn start(file: File, power: bool) -> Result<(Recorder, Writer), Error> {
    let (tx, rx) = mpsc::sync_channel(16);
    let builder = thread::Builder::new().name("sweepersim-telemetry".into());
    let handle = stuck_library::spawn_beside_load(builder, move || write_stream(file, rx, power))
        .context("Could not start telemetry writer")?;
    Ok((Recorder::new(tx, power), Writer(handle)))
}

impl Writer {
    /// Call after dropping the sole producer, including on an early stop.
    pub(crate) fn finish(self) -> Result<(), Error> {
        let written = stuck_library::join(self.0)
            .ok_or_else(|| Error::fault("a library that does not answer leaves it unknown whether the telemetry was written"))?;
        written
            .map_err(|_| Error::fault("Telemetry writer panicked"))?
            .context("Incomplete telemetry")
    }
}

fn write_stream(mut out: impl Write, rx: Receiver<Batch>, power: bool) -> io::Result<()> {
    out.write_all(if power { b"RSimTLM2" } else { b"RSimTLM1" })?;
    out.write_all(&HZ.to_le_bytes())?;
    out.write_all(&60u32.to_le_bytes())?;
    for batch in rx {
        match batch {
            Batch::Data(bytes) => out.write_all(&bytes)?,
            Batch::Finish(tail) => {
                out.write_all(&tail.map_err(io::Error::other)?)?;
                return out.flush();
            }
        }
    }
    Err(io::Error::other("producer interrupted"))
}

impl Recorder {
    fn new(tx: SyncSender<Batch>, power_enabled: bool) -> Self {
        Self {
            tx,
            power_enabled,
            qmc: [(0, 0, [0.; 4]); 2],
            bytes: Vec::with_capacity(BLOCK),
            sent: 16,
            index: Vec::new(),
            last: 0,
            epoch: 0,
            levels: None,
            failure: None,
        }
    }

    fn begin(&mut self, kind: u16, len: u16, tick: u64) -> Option<&mut Vec<u8>> {
        if self.failure.is_some() {
            return None;
        }
        if tick < self.last {
            self.failure = Some("simulation clock moved backwards");
            return None;
        }
        if self.bytes.len() + 16 + usize::from(len) > BLOCK {
            let batch = std::mem::replace(&mut self.bytes, Vec::with_capacity(BLOCK));
            self.sent += batch.len() as u64;
            if self.tx.try_send(Batch::Data(batch)).is_err() {
                // Preserve a readable prefix. Never resume after a hole.
                self.failure = Some("writer queue overrun");
                return None;
            }
        }
        if self.index.is_empty() || tick / u64::from(HZ) != self.last / u64::from(HZ) {
            self.index.push((tick, self.sent + self.bytes.len() as u64));
        }
        self.last = tick;
        le!(self.bytes; kind, len, self.epoch, tick);
        Some(&mut self.bytes)
    }

    pub(crate) fn sample(&mut self, p: &PhysicsV1, t: &TruthV1, l: &RobotLiveV1) {
        self.epoch = p.epoch;
        // SIL may latch the live row just after the physics boundary.
        let Some(out) = self.begin(1, SAMPLE, l.ticks) else {
            return;
        };
        let start = out.len();
        le!(out; p.abi, p.size, p.run, p.epoch, p.sequence, p.ticks, p.roll, p.pitch);
        for n in p.accel {
            le!(out; n);
        }
        le!(out; p.yaw_rate);
        for [a, b] in [p.suspension, p.compression, p.angle, p.speed, p.rim, p.load] {
            le!(out; a, b);
        }
        le!(out; p.swivel, p.roller, p.bumper, p.cap, p.head, p.rpm, p.flags, p.model);
        le!(out; t.abi, t.size, t.run, t.epoch, t.sequence, t.ticks);
        for n in t.pose {
            le!(out; n);
        }
        le!(out; t.z, t.roll, t.pitch, t.scanner[0], t.scanner[1], t.head, t.rpm,
            t.bin, t.scanner_z, t.floor_z, t.flags, t.bins);
        le!(out; l.abi, l.size, l.run, l.epoch, l.sequence, l.ticks);
        for [a, b] in [l.velocity, l.rim, l.duty] {
            le!(out; a, b);
        }
        le!(out; l.pulses[0], l.pulses[1], l.travel_mm);
        for n in l.pose {
            le!(out; n);
        }
        le!(out; l.rpm, l.flags, l.bumper, l.cliff, l.wall);
        for n in l.cliff_adc {
            le!(out; n);
        }
        for n in l.raw_gyro.into_iter().chain(l.raw_accel) {
            le!(out; n);
        }
        le!(out; l.imu_hz, l.rays);
        debug_assert_eq!(out.len() - start, usize::from(SAMPLE));
    }

    pub(crate) fn imu(&mut self, ticks: u64, gyro: [i16; 3], accel: [i16; 3]) {
        let Some(out) = self.begin(2, 12, ticks) else {
            return;
        };
        for n in gyro.into_iter().chain(accel) {
            le!(out; n);
        }
    }

    /// Board-only companion to the selected live row. `sense_codes` are the motor
    /// currents as the board's converter reads them. Use the same model
    /// inputs that fed the motor and battery solvers, with no new conversion.
    pub(crate) fn power(
        &mut self,
        ticks: u64,
        duty: [f64; 2],
        motors: &crate::sensors::motors::Feedback,
        sense_codes: [u16; 5],
        board: Option<(Supply, &crate::dock::Charging)>,
    ) {
        if !self.power_enabled || self.failure.is_some() {
            return;
        }
        let mut flags = 0;
        let mut values = [0.; 18];
        // Signed applied wheel duties, then fan, main and side magnitudes.
        values[..2].copy_from_slice(&duty);
        if let Some(model) = &motors.robot.motor_feedback {
            flags |= FEEDBACK;
            values[2..5].copy_from_slice(&motors.auxiliary);
            values[10] = f64::from(motors.fan_hz);
            if let Some(scales) = model.current_ma {
                flags |= CURRENTS;
                for i in 0..5 {
                    values[5 + i] = f64::from(sense_codes[i]) * scales[i] / 4096. / 1000.;
                }
                if let Some(amps) = motors.winding_a {
                    flags |= WINDING;
                    values[5..7].copy_from_slice(&amps);
                }
                values[11] = motors.load_ma / 1000.;
            }
        }
        if let Some((supply, charging)) = board {
            let b = &charging.battery;
            flags |= PACK
                | u32::from(charging.seated) * SEATED
                | u32::from(supply.rated) * RATED
                | u32::from(supply.gate) * GATE
                | u32::from(charging.pilot_active) * PILOT
                | u32::from(b.detector_v.is_some()) * DETECTOR
                | u32::from(b.cut) * CUT;
            values[12..].copy_from_slice(&[
                b.terminal_v,
                b.cell_a,
                b.soc,
                b.input_v,
                b.input_a,
                b.detector_v.unwrap_or_default(),
            ]);
        }
        let values = values.map(|v| v as f32);
        if !values.iter().all(|v| v.is_finite()) {
            self.failure = Some("nonfinite power reading");
            return;
        }
        let Some(out) = self.begin(5, POWER, ticks) else {
            return;
        };
        le!(out; flags);
        for value in values {
            le!(out; value);
        }
    }

    pub(crate) fn extended(&self) -> bool {
        self.power_enabled
    }

    pub(crate) fn qmc_sources(&mut self, circuits: &[sweepersim_worker_link::circuit::Circuit]) {
        self.qmc = std::array::from_fn(|i| {
            let compass = circuits
                .get(i)
                .and_then(|c| sweepersim_chip_allwinner_r16::compass::Compass::read(c).ok());
            compass.map_or((0, 0, [0.; 4]), |c| {
                (c.bus, c.address, c.part.counts_per_ut)
            })
        });
    }

    /// A completed read of the compass at `address` on `bus`: `record` is its mode,
    /// range and status in one byte, then X, Y and Z. The frame timestamp is
    /// MCU delivery time; the AP clock has a different origin and phase, so
    /// retain its exact tick `at` in the payload.
    pub(crate) fn qmc_read(&mut self, ticks: u64, at: u64, bus: u8, address: u8, record: &[u8]) {
        if !self.extended() || self.failure.is_some() {
            return;
        }
        let slot = self
            .qmc
            .iter()
            .position(|&(b, a, _)| (b, a) == (bus, address) && a != 0);
        let read = slot
            .zip(<[u8; 7]>::try_from(record).ok())
            .filter(|(_, [meta, ..])| meta >> 5 <= 2);
        let Some((slot, [meta, xyz @ ..])) = read else {
            self.failure = Some("invalid QMC source, mode or gain");
            return;
        };
        let gain = self.qmc[slot].2[usize::from((meta >> 3) & 3)];
        if !(gain > 0. && gain.is_finite()) {
            self.failure = Some("invalid QMC source, mode or gain");
            return;
        }
        if let Some(out) = self.begin(6 + slot as u16, 24, ticks) {
            le!(out; at);
            out.extend_from_slice(&xyz);
            le!(out; address, meta, gain);
        }
    }

    pub(crate) fn digital(&mut self, ticks: u64, levels: u32) {
        let levels = levels & DIGITAL;
        let changed = self
            .levels
            .replace(levels)
            .map_or(DIGITAL, |old| old ^ levels);
        if changed != 0 {
            if let Some(out) = self.begin(3, 8, ticks) {
                le!(out; changed, levels);
            }
        }
    }

    pub(crate) fn reset(&mut self, ticks: u64) {
        self.levels = None;
        let _ = self.begin(4, 0, ticks);
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        if thread::panicking() {
            return;
        }
        let tail = match self.failure {
            Some(reason) => Err(reason),
            None => {
                le!(self.bytes; 255u16, 0u16, self.epoch, self.last);
                for &(tick, offset) in &self.index {
                    le!(self.bytes; tick, offset);
                }
                le!(self.bytes; self.index.len() as u64);
                self.bytes.extend_from_slice(b"RSimIDX1");
                Ok(std::mem::take(&mut self.bytes))
            }
        };
        // The producer has stopped. Let the writer consume every queued batch.
        let _ = self.tx.send(Batch::Finish(tail));
    }
}

#[cfg(test)]
mod tests;
