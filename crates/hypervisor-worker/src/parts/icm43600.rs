// SPDX-License-Identifier: Apache-2.0
//! TDK InvenSense ICM-43600, a six axis IMU on I2C, as far as InvenSense's
//! Linux driver for it (`inv_mpu`, `icm43600`) uses it: reset, the indirect
//! register banks, the data registers, the FIFO's 16 byte packets and its
//! interrupt. Samples are ideal: no noise, no filter delay, 25 degrees.
//!
//! Unconfirmed: the identity byte (the driver takes any) and the unit of the
//! packets' timestamps. Axes are the part's own.

use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::{I2cDevice, Signal};

const SIGNAL_PATH_RESET: u8 = 0x02;
const INTERRUPT_CONFIG: u8 = 0x06;
const DATA: u8 = 0x09;
const DATA_END: u8 = DATA + 14;
const POWER: u8 = 0x1f;
const GYRO_CONFIG: u8 = 0x20;
const ACCEL_CONFIG: u8 = 0x21;
const FIFO_CONFIG: u8 = 0x28;
const WATERMARK_LOW: u8 = 0x29;
const WATERMARK_HIGH: u8 = 0x2a;
const INTERRUPT_SOURCE: u8 = 0x2b;
const INTERFACE_CONFIG: u8 = 0x35;
const DATA_READY_STATUS: u8 = 0x39;
const INTERRUPT_STATUS: u8 = 0x3a;
const FIFO_COUNT_HIGH: u8 = 0x3d;
const FIFO_COUNT_LOW: u8 = 0x3e;
const FIFO_DATA: u8 = 0x3f;
const WHO_AM_I: u8 = 0x75;
const BANK_WRITE: u8 = 0x79;
const ADDRESS_WRITE: u8 = 0x7a;
const DATA_WRITE: u8 = 0x7b;
const BANK_READ: u8 = 0x7c;
const ADDRESS_READ: u8 = 0x7d;
const DATA_READ: u8 = 0x7e;
/// Which sensors go to the FIFO, in bank 0 of the indirect registers.
const FIFO_SENSORS: u16 = 0x01;

const SOFT_RESET: u8 = 0x10;
const FIFO_FLUSH: u8 = 0x04;
const BYPASS: u8 = 0x01;
const WATERMARK_REACHED: u8 = 0x04;
const FIFO_FULL: u8 = 0x02;
const RESET_DONE: u8 = 0x10;
const READY_ROUTE: u8 = 0x08;
const COUNT_IN_PACKETS: u8 = 0x40;
const ACTIVE_HIGH: u8 = 0x01;
const PACKET: usize = 16;
const FIFO_BYTES: usize = 1024;
const PULSE: u64 = 100_000;
const GRAVITY: f64 = 9.806_65;

struct State {
    registers: [u8; 128],
    banked: BTreeMap<u16, u8>,
    pointer: u8,
    addressing: bool,
    accel: [f64; 3],
    gyro: [f64; 3],
    now: u64,
    due: Option<u64>,
    /// When the interrupt line was last raised.
    raised: Option<u64>,
    status: u8,
    ready: u8,
    fifo: VecDeque<u8>,
}

impl State {
    fn new() -> Self {
        let mut registers = [0; 128];
        registers[usize::from(WHO_AM_I)] = 0x4e;
        registers[usize::from(FIFO_CONFIG)] = BYPASS;
        Self {
            registers,
            banked: BTreeMap::new(),
            pointer: 0,
            addressing: false,
            accel: [0.0, 0.0, GRAVITY],
            gyro: [0.0; 3],
            now: 0,
            due: None,
            raised: None,
            status: 0,
            ready: 0,
            fifo: VecDeque::new(),
        }
    }

    fn register(&self, at: u8) -> u8 {
        self.registers[usize::from(at & 0x7f)]
    }

    /// Between two samples, from the faster of the two sensors that are on.
    fn period(&self) -> Option<u64> {
        let power = self.register(POWER);
        let rate = |config: u8| {
            // Code 5 is 1.6 kHz and each further code halves it; 9 is 100 Hz.
            625_000_u64 << (self.register(config) & 0x0f).saturating_sub(5)
        };
        let accel = (power & 0x02 != 0).then(|| rate(ACCEL_CONFIG));
        let gyro = (power & 0x08 != 0).then(|| rate(GYRO_CONFIG));
        accel.into_iter().chain(gyro).min()
    }

    /// Temperature, accelerometer and gyroscope, high bytes first.
    fn sample(&self) -> [u8; 14] {
        let range = |config| self.register(config) >> 5 & 3;
        // Full scales of 16, 8, 4 and 2 g; 2000, 1000, 500 and 250 degrees a
        // second.
        let accel_counts = f64::from(2048 << range(ACCEL_CONFIG)) / GRAVITY;
        let gyro_counts = [16.4, 32.8, 65.5, 131.0][usize::from(range(GYRO_CONFIG))];
        let mut bytes = [0; 14];
        let values = [0.0]
            .into_iter()
            .chain(self.accel.map(|a| a * accel_counts))
            .chain(self.gyro.map(|w| w.to_degrees() * gyro_counts));
        for (to, value) in bytes.chunks_mut(2).zip(values) {
            to.copy_from_slice(&(value.round() as i16).to_be_bytes());
        }
        bytes
    }

    fn take_sample(&mut self, at: u64) {
        self.ready = 1;
        let mut pulse = self.register(INTERRUPT_SOURCE) & READY_ROUTE != 0;
        let sensors = self.banked.get(&FIFO_SENSORS).copied().unwrap_or(0) & 3;
        if self.register(FIFO_CONFIG) & BYPASS == 0 && sensors != 0 {
            let sample = self.sample();
            // Header: accelerometer, gyroscope, timestamp; then the values, a
            // byte of temperature and the time in units of 16 us.
            self.fifo.push_back(0x68);
            self.fifo.extend(&sample[2..14]);
            self.fifo.push_back(0);
            self.fifo.extend(((at / 16_000) as u16).to_be_bytes());
            while self.fifo.len() > FIFO_BYTES {
                self.fifo.drain(..PACKET);
                self.status |= FIFO_FULL;
            }
            let watermark = usize::from(self.register(WATERMARK_LOW))
                | usize::from(self.register(WATERMARK_HIGH) & 0x0f) << 8;
            let held = if self.register(INTERFACE_CONFIG) & COUNT_IN_PACKETS != 0 {
                self.fifo.len() / PACKET
            } else {
                self.fifo.len()
            };
            if held >= watermark.max(1) {
                self.status |= WATERMARK_REACHED;
                pulse |= self.register(INTERRUPT_SOURCE) & WATERMARK_REACHED != 0;
            }
        }
        if pulse {
            self.raised = Some(at);
        }
    }

    fn advance(&mut self, now: u64) {
        self.now = self.now.max(now);
        while let (Some(due), Some(period)) = (self.due, self.period()) {
            if due > self.now {
                break;
            }
            // Older samples than the FIFO holds would only be dropped again.
            let behind = (self.now - due) / period;
            let due = due + period * behind.saturating_sub((FIFO_BYTES / PACKET) as u64);
            self.take_sample(due);
            self.due = Some(due + period);
        }
    }

    fn write_register(&mut self, at: u8, value: u8) {
        match at {
            SIGNAL_PATH_RESET if value & SOFT_RESET != 0 => {
                let (accel, gyro, now) = (self.accel, self.gyro, self.now);
                *self = Self {
                    accel,
                    gyro,
                    now,
                    status: RESET_DONE,
                    ..Self::new()
                };
                return;
            }
            SIGNAL_PATH_RESET if value & FIFO_FLUSH != 0 => self.fifo.clear(),
            WHO_AM_I | INTERRUPT_STATUS | DATA_READY_STATUS => return,
            DATA_WRITE => {
                let at = u16::from(self.register(BANK_WRITE)) << 8
                    | u16::from(self.register(ADDRESS_WRITE));
                self.banked.insert(at, value);
            }
            _ => {}
        }
        self.registers[usize::from(at & 0x7f)] = value;
        if matches!(at, POWER | GYRO_CONFIG | ACCEL_CONFIG) {
            self.due = self.period().map(|period| self.now + period);
        }
    }

    fn read_register(&mut self, at: u8) -> u8 {
        match at {
            INTERRUPT_STATUS => {
                self.raised = None;
                std::mem::take(&mut self.status)
            }
            DATA_READY_STATUS => std::mem::take(&mut self.ready),
            DATA..DATA_END => self.sample()[usize::from(at - DATA)],
            FIFO_COUNT_HIGH | FIFO_COUNT_LOW => {
                let count = if self.register(INTERFACE_CONFIG) & COUNT_IN_PACKETS != 0 {
                    self.fifo.len() / PACKET
                } else {
                    self.fifo.len()
                };
                (count as u16).to_be_bytes()[usize::from(at - FIFO_COUNT_HIGH)]
            }
            FIFO_DATA => self.fifo.pop_front().unwrap_or(0xff),
            DATA_READ => {
                let at = u16::from(self.register(BANK_READ)) << 8
                    | u16::from(self.register(ADDRESS_READ));
                self.banked.get(&at).copied().unwrap_or(0)
            }
            _ => self.register(at),
        }
    }

    fn step(&mut self) {
        if self.pointer != FIFO_DATA {
            self.pointer = (self.pointer + 1) & 0x7f;
        }
    }
}

/// One part. Clones are the same part: one goes on the bus, the board keeps
/// another to move it, and wires a third to its interrupt pin.
#[derive(Clone)]
pub struct Icm43600(Arc<Mutex<State>>);

impl Default for Icm43600 {
    fn default() -> Self {
        Self::new()
    }
}

impl Icm43600 {
    pub fn new() -> Self {
        Self(Arc::new(Mutex::new(State::new())))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Specific force in m/s^2 (+g upward at rest) and angular rate in rad/s,
    /// from the time of the last [`Signal::advance`] on. A real part's
    /// readings never stand still and firmware may wait until they move: the
    /// noise is the caller's to give.
    pub fn set_motion(&self, accel: [f64; 3], gyro: [f64; 3]) {
        let mut state = self.state();
        state.accel = accel;
        state.gyro = gyro;
    }
}

/// The INT1 pin: a pulse for each interrupting sample.
impl Signal for Icm43600 {
    fn advance(&mut self, now: u64) {
        self.state().advance(now);
    }

    fn due(&self) -> Option<u64> {
        let state = self.state();
        let end = state
            .raised
            .map(|at| at + PULSE)
            .filter(|&end| end > state.now);
        state.due.into_iter().chain(end).min()
    }

    fn level(&self) -> Option<bool> {
        let state = self.state();
        let raised = state.raised.is_some_and(|at| state.now < at + PULSE);
        let high = state.register(INTERRUPT_CONFIG) & ACTIVE_HIGH != 0;
        Some(raised == high)
    }
}

impl I2cDevice for Icm43600 {
    fn start(&mut self, read: bool) {
        self.state().addressing = !read;
    }

    fn write(&mut self, byte: u8, now: u64) -> bool {
        let mut state = self.state();
        state.advance(now);
        if std::mem::take(&mut state.addressing) {
            state.pointer = byte & 0x7f;
        } else {
            let at = state.pointer;
            state.write_register(at, byte);
            state.step();
        }
        true
    }

    fn read(&mut self, now: u64) -> u8 {
        let mut state = self.state();
        state.advance(now);
        let at = state.pointer;
        let byte = state.read_register(at);
        state.step();
        byte
    }

    fn stop(&mut self) {}
}
