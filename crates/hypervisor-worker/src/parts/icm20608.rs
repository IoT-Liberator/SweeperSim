// SPDX-License-Identifier: Apache-2.0
//! TDK InvenSense ICM-20608, a six axis IMU on I2C, after its register map
//! (RM-000030) and `drivers/iio/imu/inv_mpu6050` of Linux: registers, the data
//! registers, the FIFO and the data ready interrupt. Samples are ideal: no
//! noise, no filter delay, the temperature stays at 25 degrees. Trim and self
//! test registers only hold what is written.
//!
//! Axes are the part's own; how it sits on a board is the caller's business.

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::{I2cDevice, Signal};

const SAMPLE_RATE_DIVIDER: u8 = 0x19;
const CONFIG: u8 = 0x1a;
const GYRO_CONFIG: u8 = 0x1b;
const ACCEL_CONFIG: u8 = 0x1c;
const FIFO_ENABLE: u8 = 0x23;
const INTERRUPT_PIN: u8 = 0x37;
const INTERRUPT_ENABLE: u8 = 0x38;
const INTERRUPT_STATUS: u8 = 0x3a;
const DATA: u8 = 0x3b;
const DATA_END: u8 = DATA + 14;
const USER_CONTROL: u8 = 0x6a;
const POWER_1: u8 = 0x6b;
const FIFO_COUNT_HIGH: u8 = 0x72;
const FIFO_COUNT_LOW: u8 = 0x73;
const FIFO_DATA: u8 = 0x74;
const WHO_AM_I: u8 = 0x75;

const DEVICE_RESET: u8 = 0x80;
const SLEEP: u8 = 0x40;
const DATA_READY: u8 = 0x01;
const OVERFLOW: u8 = 0x10;
const LATCH: u8 = 0x20;
const FIFO_RUN: u8 = 0x40;
const FIFO_RESET: u8 = 0x04;
const FIFO_BYTES: usize = 512;
/// The interrupt pin's pulse, when it is not latched.
const PULSE: u64 = 50_000;
const GRAVITY: f64 = 9.806_65;

struct State {
    registers: [u8; 128],
    pointer: u8,
    /// The next byte written is the register address.
    addressing: bool,
    accel: [f64; 3],
    gyro: [f64; 3],
    now: u64,
    /// When the next sample is taken; `None` while asleep.
    due: Option<u64>,
    taken: Option<u64>,
    status: u8,
    fifo: VecDeque<u8>,
}

impl State {
    fn new() -> Self {
        let mut registers = [0; 128];
        registers[usize::from(POWER_1)] = SLEEP;
        registers[usize::from(WHO_AM_I)] = 0xaf;
        Self {
            registers,
            pointer: 0,
            addressing: false,
            accel: [0.0, 0.0, GRAVITY],
            gyro: [0.0; 3],
            now: 0,
            due: None,
            taken: None,
            status: 0,
            fifo: VecDeque::new(),
        }
    }

    fn pulse_end(&self) -> Option<u64> {
        self.taken.map(|at| at + PULSE)
    }

    fn register(&self, at: u8) -> u8 {
        self.registers[usize::from(at & 0x7f)]
    }

    /// Between two samples: the internal rate over the divider plus one.
    fn period(&self) -> u64 {
        // Without the low pass filter the part runs at 8 kHz, with it at 1.
        let base = if matches!(self.register(CONFIG) & 7, 0 | 7) {
            125_000
        } else {
            1_000_000
        };
        base * (u64::from(self.register(SAMPLE_RATE_DIVIDER)) + 1)
    }

    /// Accelerometer, temperature and gyroscope as the data registers hold
    /// them.
    fn sample(&self) -> [u8; 14] {
        let range = |config| self.register(config) >> 3 & 3;
        let accel_counts = f64::from(16_384 >> range(ACCEL_CONFIG)) / GRAVITY;
        // The datasheet's sensitivities, counts a degree a second.
        let gyro_counts = [131.0, 65.5, 32.8, 16.4][usize::from(range(GYRO_CONFIG))];
        let mut bytes = [0; 14];
        let values = self
            .accel
            .map(|a| a * accel_counts)
            .into_iter()
            .chain([0.0])
            .chain(self.gyro.map(|w| w.to_degrees() * gyro_counts));
        for (to, value) in bytes.chunks_mut(2).zip(values) {
            // A float cast saturates at the register's limits.
            to.copy_from_slice(&(value.round() as i16).to_be_bytes());
        }
        bytes
    }

    fn queue(&mut self) {
        let enabled = self.register(FIFO_ENABLE);
        if self.register(USER_CONTROL) & FIFO_RUN == 0 {
            return;
        }
        let sample = self.sample();
        // In register order: accel, temperature, then each gyroscope axis.
        let chosen = [
            (0x08, 0..6),
            (0x80, 6..8),
            (0x40, 8..10),
            (0x20, 10..12),
            (0x10, 12..14),
        ];
        for (bit, bytes) in chosen {
            if enabled & bit != 0 {
                self.fifo.extend(&sample[bytes]);
            }
        }
        let excess = self.fifo.len().saturating_sub(FIFO_BYTES);
        if excess > 0 {
            self.fifo.drain(..excess);
            self.status |= OVERFLOW;
        }
    }

    fn advance(&mut self, now: u64) {
        self.now = self.now.max(now);
        while let Some(due) = self.due.filter(|&due| due <= self.now) {
            let period = self.period();
            // Older samples than the FIFO holds would only be dropped again.
            let behind = (self.now - due) / period;
            let due = due + period * behind.saturating_sub(FIFO_BYTES as u64);
            self.queue();
            self.status |= DATA_READY;
            self.taken = Some(due);
            self.due = Some(due + period);
        }
    }

    fn write_register(&mut self, at: u8, value: u8) {
        if at == POWER_1 && value & DEVICE_RESET != 0 {
            let (accel, gyro, now) = (self.accel, self.gyro, self.now);
            *self = Self {
                accel,
                gyro,
                now,
                ..Self::new()
            };
            return;
        }
        if matches!(at, INTERRUPT_STATUS | WHO_AM_I | DATA..DATA_END | FIFO_COUNT_HIGH..=FIFO_DATA)
        {
            return;
        }
        if at == USER_CONTROL && value & FIFO_RESET != 0 {
            self.fifo.clear();
        }
        let kept = if at == USER_CONTROL {
            value & !FIFO_RESET
        } else {
            value
        };
        self.registers[usize::from(at & 0x7f)] = kept;
        let awake = self.register(POWER_1) & SLEEP == 0;
        if !awake {
            self.due = None;
        } else if self.due.is_none() || matches!(at, CONFIG | SAMPLE_RATE_DIVIDER) {
            self.due = Some(self.now + self.period());
        }
    }

    fn read_register(&mut self, at: u8) -> u8 {
        match at {
            INTERRUPT_STATUS => std::mem::take(&mut self.status),
            DATA..DATA_END => self.sample()[usize::from(at - DATA)],
            FIFO_COUNT_HIGH => (self.fifo.len() >> 8) as u8,
            FIFO_COUNT_LOW => self.fifo.len() as u8,
            FIFO_DATA => self.fifo.pop_front().unwrap_or(0xff),
            _ => self.register(at),
        }
    }

    /// The FIFO's data register gives the next byte of the queue each time;
    /// any other is followed by the next register.
    fn step(&mut self) {
        if self.pointer != FIFO_DATA {
            self.pointer = (self.pointer + 1) & 0x7f;
        }
    }
}

/// One part. Clones are the same part: one goes on the bus, the board keeps
/// another to move it, and wires a third to its interrupt pin.
#[derive(Clone)]
pub struct Icm20608(Arc<Mutex<State>>);

impl Default for Icm20608 {
    fn default() -> Self {
        Self::new()
    }
}

impl Icm20608 {
    pub fn new() -> Self {
        Self(Arc::new(Mutex::new(State::new())))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// Specific force in m/s^2 (+g upward at rest) and angular rate in rad/s,
    /// from the time of the last [`Icm20608::advance`] on.
    pub fn set_motion(&self, accel: [f64; 3], gyro: [f64; 3]) {
        let mut state = self.state();
        state.accel = accel;
        state.gyro = gyro;
    }
}

/// The INT pin, active high as after reset.
impl Signal for Icm20608 {
    fn advance(&mut self, now: u64) {
        self.state().advance(now);
    }

    /// The next sample, or the end of its pulse.
    fn due(&self) -> Option<u64> {
        let state = self.state();
        let end = state.pulse_end().filter(|&end| end > state.now);
        state.due.into_iter().chain(end).min()
    }

    fn level(&self) -> Option<bool> {
        let state = self.state();
        let enabled = state.register(INTERRUPT_ENABLE) & state.status != 0;
        let latched = state.register(INTERRUPT_PIN) & LATCH != 0;
        let pulsing = state.pulse_end().is_some_and(|end| state.now < end);
        Some(enabled && (latched || pulsing))
    }
}

impl I2cDevice for Icm20608 {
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
