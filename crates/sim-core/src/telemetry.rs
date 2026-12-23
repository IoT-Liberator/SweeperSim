// SPDX-License-Identifier: Apache-2.0
//! Private per-run telemetry. The producer owns the timeline, the file
//! thread owns the descriptor. Only shutdown can wait for the writer.

use crate::{physics_history::PhysicsV1, robot_live::RobotLiveV1, truth::TruthV1};
use std::fs::File;
use std::io::{self, Write};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::{self, JoinHandle};

const HZ: u32 = 72_000_000;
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

#[derive(Debug)]
pub(crate) struct Recorder {
    tx: SyncSender<Batch>,
    power_enabled: bool,
    qmc: [(u8, [f64; 4]); 2],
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

pub(crate) fn start(file: File, power: bool) -> Result<(Recorder, Writer), String> {
    let (tx, rx) = mpsc::sync_channel(16);
    let handle = thread::Builder::new()
        .name("s50-telemetry".into())
        .spawn(move || write_stream(file, rx, power))
        .map_err(|e| format!("Could not start telemetry writer: {e}"))?;
    Ok((Recorder::new(tx, power), Writer(handle)))
}

impl Writer {
    /// Call after dropping the sole producer, including on an early stop.
    pub(crate) fn finish(self) -> Result<(), String> {
        self.0.join().map_err(|_| "Telemetry writer panicked")?.map_err(|e| format!("Incomplete telemetry: {e}"))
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
            qmc: [(0, [0.; 4]); 2],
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
        let Some(out) = self.begin(1, SAMPLE, l.ticks) else { return };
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
        let Some(out) = self.begin(2, 12, ticks) else { return };
        for n in gyro.into_iter().chain(accel) {
            le!(out; n);
        }
    }

    /// Board-only companion to the selected live row. Use the same model
    /// inputs that fed the motor and battery solvers, with no new conversion.
    pub(crate) fn power(
        &mut self,
        ticks: u64,
        duty: [f64; 2],
        motors: &crate::motors::Feedback,
        board: Option<&crate::dock::Board>,
        mcu: &s50_stm32::Mcu,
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
                    values[5 + i] = f64::from(motors.shunts[i]) * scales[i] / 4096. / 1000.;
                }
                if let Some(amps) = motors.winding_a {
                    flags |= WINDING;
                    values[5..7].copy_from_slice(&amps);
                }
                values[11] = motors.load_ma / 1000.;
            }
        }
        if let Some(board) = board {
            let b = &board.battery;
            let [port, pin] = b.cfg.contact;
            let [g, p] = b.cfg.gate;
            flags |= PACK
                | u32::from(board.seated) * SEATED
                | u32::from(mcu.gpio_read_input(port, pin)) * RATED
                | u32::from(mcu.gpio_read_output(g, p)) * GATE
                | u32::from(board.pilot_active) * PILOT
                | u32::from(b.detector_v.is_some()) * DETECTOR
                | u32::from(b.cut) * CUT;
            values[12..].copy_from_slice(&[
                b.terminal_v, b.cell_a, b.soc, b.input_v, b.input_a, b.detector_v.unwrap_or_default(),
            ]);
        }
        let values = values.map(|v| v as f32);
        if !values.iter().all(|v| v.is_finite()) {
            self.failure = Some("nonfinite power reading");
            return;
        }
        let Some(out) = self.begin(5, POWER, ticks) else { return };
        le!(out; flags);
        for value in values {
            le!(out; value);
        }
    }

    pub(crate) fn extended(&self) -> bool {
        self.power_enabled
    }

    pub(crate) fn qmc_sources(&mut self, init: &sim_ipc_proto::proto::InitRequest) {
        self.qmc = std::array::from_fn(|i| {
            (init.compass_addr[i], init.compass_params[i].gains_bits.map(f64::from_bits))
        });
    }

    /// The frame timestamp is MCU delivery time. The AP clock has a
    /// different origin and phase, so retain its exact tick in the payload.
    pub(crate) fn qmc_read(&mut self, ticks: u64, event: sim_ipc_proto::Event) {
        if !self.extended() || self.failure.is_some() {
            return;
        }
        let slot = event.port >> 7;
        let meta = event.port & 0x7f;
        let (addr, gains) = self.qmc[usize::from(slot)];
        let gain = gains[usize::from((meta >> 3) & 3)];
        if event.kind != sim_ipc_proto::ring::QMC_READ || !(1..128).contains(&addr)
            || meta >> 5 > 2 || !(gain > 0. && gain.is_finite())
        {
            self.failure = Some("invalid QMC source, mode or gain");
            return;
        }
        if let Some(out) = self.begin(6 + u16::from(slot), 24, ticks) {
            le!(out; event.tick, event.value, event._pad, addr, meta, gain);
        }
    }

    pub(crate) fn digital(&mut self, ticks: u64, levels: u32) {
        let levels = levels & DIGITAL;
        let changed = self.levels.replace(levels).map_or(DIGITAL, |old| old ^ levels);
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
mod tests {
    use super::*;

    fn word(bytes: &[u8], offset: usize) -> u64 {
        u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap())
    }

    fn power_row(record: &[u8]) -> (u32, [f32; 18]) {
        assert_eq!(&record[..4], &[5, 0, 76, 0]);
        let flags = u32::from_le_bytes(record[16..20].try_into().unwrap());
        let values = std::array::from_fn(|i| {
            let p = 20 + 4 * i;
            f32::from_le_bytes(record[p..p + 4].try_into().unwrap())
        });
        assert!(values.iter().all(|n| n.is_finite()));
        (flags, values)
    }

    #[test]
    fn qmc_events_use_init_scales_and_both_clocks_across_reset() {
        use sim_ipc_proto::{proto::InitRequest, Event};
        let mut init = InitRequest { compass_addr: [44, 45], ..InitRequest::default() };
        init.compass_params[0].gains_bits = [100., 25., 16.66, 10.].map(f64::to_bits);
        init.compass_params[1].gains_bits = [51., 23., 14., 9.].map(f64::to_bits);
        let a = Event::qmc_read(1 << 33, 0, 0x2d, [1, 2, 0, 128, 255, 255]);
        let b = Event::qmc_read(1 << 34, 1, 0x51, [255, 255, 0, 127, 3, 5]);
        for enabled in [false, true] {
            let (tx, _rx) = mpsc::sync_channel(4);
            let mut r = Recorder::new(tx, enabled);
            r.qmc_sources(&init);
            r.qmc_read(10, a);
            r.reset(10);
            r.qmc_read(10, b);
            assert_eq!(r.failure, None);
            if !enabled {
                assert_eq!(&r.bytes[..4], &[4, 0, 0, 0]);
                assert_eq!(r.bytes.len(), 16);
                continue;
            }
            assert_eq!(&r.bytes[..4], &[6, 0, 24, 0]);
            assert_eq!(word(&r.bytes, 8), 10);
            assert_eq!(word(&r.bytes, 16), 1 << 33);
            assert_eq!(&r.bytes[24..32], &[1, 2, 0, 128, 255, 255, 44, 0x2d]);
            assert_eq!(f64::from_bits(word(&r.bytes, 32)), 25.);
            assert_eq!(&r.bytes[40..44], &[4, 0, 0, 0]);
            assert_eq!(&r.bytes[56..60], &[7, 0, 24, 0]);
            assert_eq!(word(&r.bytes, 72), 1 << 34);
            assert_eq!(&r.bytes[80..88], &[255, 255, 0, 127, 3, 5, 45, 0x51]);
            assert_eq!(f64::from_bits(word(&r.bytes, 88)), 14.);
            assert_eq!(r.bytes.len(), 96);
        }
    }

    #[test]
    fn board_pairs_actual_ticks_with_power_only_when_requested() {
        for enabled in [false, true] {
            let mut b = crate::Bench::default();
            b.mcu.init();
            b.drive(0., 0.);
            b.physics.as_ref().unwrap().send(crate::physics::Request::Record);
            let (tx, rx) = mpsc::sync_channel(4);
            b.recording = Some(Recorder::new(tx, enabled));
            let end = u64::from(HZ) / 4;
            while b.ticks < end {
                b.advance_motion(true);
                b.publish_robot_live();
                b.ticks = b.deadline(end);
            }
            drop(b.recording.take());
            let mut data = Vec::new();
            write_stream(&mut data, rx, enabled).unwrap();
            assert_eq!(&data[..8], if enabled { b"RSimTLM2" } else { b"RSimTLM1" });
            let mut pos = 16;
            for i in 0..15 {
                let expected = (i / 3 * 20 + (i % 3) * 7) * crate::physics::SPAN;
                assert_eq!(data[pos], 1);
                assert_eq!(word(&data, pos + 8), expected);
                pos += 576;
                if enabled {
                    let (flags, v) = power_row(&data[pos..]);
                    assert_eq!(word(&data, pos + 8), expected);
                    assert_eq!(flags & (PACK | SEATED), PACK);
                    assert!(v[12] > 0. && v[13] < 0. && (0.0..=1.0).contains(&v[14]));
                    pos += 92;
                }
            }
            assert_eq!(data[pos], 255);
            assert_eq!(word(&data, pos + 24), 16);
            assert!(data.ends_with(b"RSimIDX1"));
        }
    }

    #[test]
    fn signed_windings_shunts_and_reset_order_are_preserved() {
        let mut mcu = s50_stm32::Mcu::default();
        mcu.init();
        let mut feedback = crate::motors::Feedback::new(&mcu, 0);
        mcu.periph_write(0x4002_1018, 4, 1 << 6);
        mcu.periph_write(0x4001_180c, 4, 4);
        mcu.periph_write(0x4002_101c, 4, 1 << 3);
        mcu.periph_write(0x4000_0c2c, 4, 99);
        mcu.periph_write(0x4000_0c20, 4, 0x10);
        mcu.periph_write(0x4000_0c38, 4, 50);
        mcu.periph_write(0x4000_0c00, 4, 1);
        let duty = [-0.5, 0.25];
        feedback.sample(&mcu, duty, Some([-0.8, 0.3]));
        let (tx, rx) = mpsc::sync_channel(1);
        let mut r = Recorder::new(tx, true);
        r.reset(3);
        r.power(3, duty, &feedback, None, &mcu);
        r.digital(3, 0);
        drop(r);
        let mut data = Vec::new();
        write_stream(&mut data, rx, true).unwrap();
        assert_eq!(data[16], 4);
        let (flags, v) = power_row(&data[32..]);
        assert_eq!(flags, FEEDBACK | CURRENTS | WINDING);
        assert_eq!(&v[..7], &[-0.5, 0.25, 0.5, 0., 0., -0.8, 0.3]);
        assert_eq!(v[7], (f64::from(feedback.shunts[2]) * 2.64 / 4096.) as f32);
        assert_eq!(v[10], feedback.fan_hz as f32);
        assert!(v[10] > 0. && v[10] < 900.);
        // The shunt sees winding magnitude, while the rail sees PWM draw.
        assert!((v[11] - (0.475 + 0.5 * v[7])).abs() < 0.5 * 2.64 / 4096.);
        assert_eq!(data[124], 3);
    }

    #[test]
    fn dock_contact_pilot_rated_and_gated_input_are_distinct() {
        let mut b = crate::Bench::default();
        b.mcu.init();
        b.attach_scene((60, 60, 0.05), &".".repeat(3600),
            [1.232, 1.5, std::f64::consts::PI], None, &crate::dock::fixture([1., 1.5, 0.])).unwrap();
        b.advance_motion(true);
        let board = b.power.as_mut().unwrap();
        let feedback = crate::motors::Feedback::default();
        let (tx, _rx) = mpsc::sync_channel(1);
        let mut r = Recorder::new(tx, true);
        let mut at = |ms| {
            let tick = ms * crate::MS;
            board.sample(&b.mcu, tick, 0.);
            let pos = r.bytes.len();
            r.power(tick, [0.; 2], &feedback, Some(board), &b.mcu);
            power_row(&r.bytes[pos..])
        };
        let (flags, v) = at(149);
        assert_eq!(flags & (SEATED | PILOT | DETECTOR | RATED | GATE), SEATED | PILOT | DETECTOR);
        assert_eq!(&v[15..], &[0., 0., 4.2]);
        let (flags, v) = at(150);
        assert_eq!(flags & (SEATED | PILOT | DETECTOR | RATED | GATE), SEATED | RATED | DETECTOR);
        assert!(v[17] > 4.2 && v[15] == 0.);
        b.mcu.periph_write(0x4002_1018, 4, 1 << 6);
        b.mcu.periph_write(0x4001_1804, 4, 0x4442_4444);
        b.mcu.periph_write(0x4001_1810, 4, 1 << 12);
        let (flags, v) = at(153);
        assert_eq!(flags & (SEATED | PILOT | DETECTOR | RATED | GATE), SEATED | RATED | GATE);
        assert!(v[15] > 4.2 && v[16] > 0.);
    }

    #[test]
    fn captures_keep_actual_ticks_and_index_across_batches() {
        let (tx, rx) = mpsc::sync_channel(4);
        let mut r = Recorder::new(tx, false);
        let p = PhysicsV1 { epoch: 7, ticks: 200, model: 3, ..Default::default() };
        let t = TruthV1 { ticks: 200, z: -0.02, ..Default::default() };
        let l = RobotLiveV1 { ticks: 230, rays: 359, ..Default::default() };
        r.sample(&p, &t, &l);
        for i in 0..2000 {
            r.imu(230 + i, [-3, 1, 0], [1, 2, 16384]);
        }
        let tick = u64::from(HZ) * 2 + 5;
        r.digital(tick, 1);
        r.digital(tick, 1);
        r.digital(tick, 3);
        r.reset(tick);
        r.digital(tick, 3);
        drop(r);
        let mut data = Vec::new();
        write_stream(&mut data, rx, false).unwrap();
        assert_eq!(&data[..8], b"RSimTLM1");
        assert_eq!(&data[16..24], &[1, 0, 48, 2, 7, 0, 0, 0]);
        assert_eq!(word(&data, 24), 230);
        assert_eq!(word(&data, 32 + 24), 200);
        assert_eq!(data[32 + 228], 3);
        assert_eq!(f64::from_bits(word(&data, 32 + 232 + 56)), t.z);
        assert_eq!(word(&data, 32 + 560 - 8), 359);
        assert_eq!(&data[608..620], &[253, 255, 1, 0, 0, 0, 1, 0, 2, 0, 0, 64]);
        let i = 592 + 2000 * 28;
        assert_eq!(word(&data, i + 16), (1 << 32) | u64::from(DIGITAL));
        assert_eq!(word(&data, i + 24 + 16), (3 << 32) | 2);
        assert_eq!(data[i + 48], 4);
        assert_eq!(word(&data, i + 64 + 16), (3 << 32) | u64::from(DIGITAL));
        assert_eq!(data[i + 88], 255);
        let index = i + 104;
        assert_eq!(word(&data, index), 230);
        assert_eq!(word(&data, index + 8), 16);
        assert_eq!(word(&data, index + 16), tick);
        assert_eq!(word(&data, index + 24), i as u64);
        assert_eq!(word(&data, index + 32), 2);
        assert_eq!(&data[index + 40..], b"RSimIDX1");
    }

    #[test]
    fn overrun_cannot_seal_a_truncated_stream() {
        let (tx, rx) = mpsc::sync_channel(1);
        let mut r = Recorder::new(tx, false);
        for tick in 0..3000 {
            r.imu(tick, [0; 3], [0; 3]);
        }
        let reader = thread::spawn(move || {
            let mut data = Vec::new();
            let error = write_stream(&mut data, rx, false).unwrap_err();
            assert!(error.to_string().contains("overrun"));
            assert!(data.len() > 16 && !data.ends_with(b"RSimIDX1"));
        });
        drop(r);
        reader.join().unwrap();
    }
}
