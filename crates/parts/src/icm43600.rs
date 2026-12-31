// SPDX-License-Identifier: MIT OR Apache-2.0
//! TDK InvenSense ICM-43600, a six axis IMU on I2C, as far as InvenSense's
//! Linux driver for it (`inv_mpu`, `icm43600`) uses it: reset, the indirect
//! register banks, the data registers, the FIFO's 16 byte packets and its
//! interrupt. Samples are late by the low-pass filter that GYRO_CONFIG1 and
//! ACCEL_CONFIG1 set, as TDK's data sheet of the ICM-42607-P (DS-000417 1.2,
//! pages 23, 58 and 59), a part with the same registers, has it: first order.
//! The fixed anti-alias filter in front of it has no published figures and is
//! left out. So is the accelerometer's low power mode, which averages instead,
//! over times the sheet does not give: it passes unfiltered. The part adds no
//! noise and reads 25 degrees. [`Icm43600::latency`] tells how late the
//! filters make it.
//!
//! Unconfirmed: the identity byte (the driver takes any) and the unit of the
//! packets' timestamps. Axes are the part's own.

use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::TAU;

const SIGNAL_PATH_RESET: u8 = 0x02;
const INTERRUPT_CONFIG: u8 = 0x06;
const DATA: u8 = 0x09;
const DATA_END: u8 = DATA + 14;
const POWER: u8 = 0x1f;
const GYRO_CONFIG: u8 = 0x20;
const ACCEL_CONFIG: u8 = 0x21;
const GYRO_FILTER: u8 = 0x23;
const ACCEL_FILTER: u8 = 0x24;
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
/// -3 dB points of the filters in Hz, by the low three bits of their
/// registers; 0 bypasses one.
const BANDWIDTHS: [f64; 8] = [0.0, 180.0, 121.0, 73.0, 53.0, 34.0, 25.0, 16.0];

/// One part, as its bus, its interrupt line and the body that moves it see it.
/// Times are nanoseconds.
#[derive(Clone, Debug)]
pub struct Icm43600 {
    registers: [u8; 128],
    banked: BTreeMap<u16, u8>,
    pointer: u8,
    addressing: bool,
    accel: [f64; 3],
    gyro: [f64; 3],
    /// What the filters gave at `since`, when their input or their setting
    /// last changed: accelerometer, then gyroscope.
    held: [[f64; 3]; 2],
    since: u64,
    /// The data registers as the read under way found them.
    data: [u8; 14],
    now: u64,
    /// When the next sample is taken.
    next: Option<u64>,
    /// When the interrupt line was last raised.
    raised: Option<u64>,
    status: u8,
    ready: u8,
    fifo: VecDeque<u8>,
}

impl Icm43600 {
    pub fn new() -> Self {
        let mut registers = [0; 128];
        registers[usize::from(WHO_AM_I)] = 0x4e;
        registers[usize::from(FIFO_CONFIG)] = BYPASS;
        // Both filters at 180 Hz.
        registers[usize::from(GYRO_FILTER)] = 0x31;
        registers[usize::from(ACCEL_FILTER)] = 0x41;
        Self {
            registers,
            banked: BTreeMap::new(),
            pointer: 0,
            addressing: false,
            accel: [0.0, 0.0, GRAVITY],
            gyro: [0.0; 3],
            held: [[0.0, 0.0, GRAVITY], [0.0; 3]],
            since: 0,
            data: [0; 14],
            now: 0,
            next: None,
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

    /// What the FIFO holds, in the unit the host asked for.
    fn fifo_count(&self) -> usize {
        if self.register(INTERFACE_CONFIG) & COUNT_IN_PACKETS != 0 {
            self.fifo.len() / PACKET
        } else {
            self.fifo.len()
        }
    }

    /// The -3 dB point of a sensor's filter in Hz, 0 where it filters nothing:
    /// 0 the accelerometer, 1 the gyroscope.
    fn cutoff(&self, sensor: usize) -> f64 {
        // The accelerometer goes through its filter in low noise mode only.
        if sensor == 0 && self.register(POWER) & 0x03 != 0x03 {
            return 0.0;
        }
        let config = [ACCEL_FILTER, GYRO_FILTER][sensor];
        BANDWIDTHS[usize::from(self.register(config) & 7)]
    }

    /// How late the filters make the samples at the present setting: their
    /// group delay in seconds, gyroscope then accelerometer.
    pub fn latency(&self) -> [f64; 2] {
        [1, 0].map(|sensor| match self.cutoff(sensor) {
            hz if hz > 0.0 => 1.0 / (TAU * hz),
            _ => 0.0,
        })
    }

    /// What the filters give at `at`, accelerometer then gyroscope. The input
    /// has stood since `since`, so this is the filter's exact answer however
    /// often the part was advanced in between.
    fn filtered(&self, at: u64) -> [[f64; 3]; 2] {
        let seconds = at.saturating_sub(self.since) as f64 * 1e-9;
        let inputs = [self.accel, self.gyro];
        std::array::from_fn(|sensor| {
            let (input, hz) = (inputs[sensor], self.cutoff(sensor));
            let left = if hz > 0.0 {
                (-seconds * TAU * hz).exp()
            } else {
                0.0
            };
            std::array::from_fn(|i| input[i] + (self.held[sensor][i] - input[i]) * left)
        })
    }

    /// Before an input or a filter changes: note where the filters stand.
    fn hold(&mut self) {
        self.held = self.filtered(self.now);
        self.since = self.now;
    }

    /// Temperature, accelerometer and gyroscope at `at`, high bytes first.
    fn sample(&self, at: u64) -> [u8; 14] {
        let range = |config| self.register(config) >> 5 & 3;
        // Full scales of 16, 8, 4 and 2 g; 2000, 1000, 500 and 250 degrees a
        // second.
        let accel_counts = f64::from(2048 << range(ACCEL_CONFIG)) / GRAVITY;
        let gyro_counts = [16.4, 32.8, 65.5, 131.0][usize::from(range(GYRO_CONFIG))];
        let mut bytes = [0; 14];
        let [accel, gyro] = self.filtered(at);
        let values = [0.0]
            .into_iter()
            .chain(accel.map(|a| a * accel_counts))
            .chain(gyro.map(|w| w.to_degrees() * gyro_counts));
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
            let sample = self.sample(at);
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
            let held = self.fifo_count();
            if held >= watermark.max(1) {
                self.status |= WATERMARK_REACHED;
                pulse |= self.register(INTERRUPT_SOURCE) & WATERMARK_REACHED != 0;
            }
        }
        if pulse {
            self.raised = Some(at);
        }
    }

    /// Take the samples due by `now`.
    pub fn advance(&mut self, now: u64) {
        self.now = self.now.max(now);
        while let (Some(due), Some(period)) = (self.next, self.period()) {
            if due > self.now {
                break;
            }
            // Older samples than the FIFO holds would only be dropped again.
            let behind = (self.now - due) / period;
            let due = due + period * behind.saturating_sub((FIFO_BYTES / PACKET) as u64);
            self.take_sample(due);
            self.next = Some(due + period);
        }
    }

    fn write_register(&mut self, at: u8, value: u8) {
        match at {
            SIGNAL_PATH_RESET if value & SOFT_RESET != 0 => {
                self.hold();
                let (accel, gyro, held) = (self.accel, self.gyro, self.held);
                let now = self.now;
                *self = Self {
                    accel,
                    gyro,
                    held,
                    since: now,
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
            POWER | GYRO_FILTER | ACCEL_FILTER => self.hold(),
            _ => {}
        }
        self.registers[usize::from(at & 0x7f)] = value;
        if matches!(at, POWER | GYRO_CONFIG | ACCEL_CONFIG) {
            self.next = self.period().map(|period| self.now + period);
        }
    }

    fn read_register(&mut self, at: u8) -> u8 {
        match at {
            INTERRUPT_STATUS => {
                self.raised = None;
                std::mem::take(&mut self.status)
            }
            DATA_READY_STATUS => std::mem::take(&mut self.ready),
            DATA..DATA_END => self.data[usize::from(at - DATA)],
            FIFO_COUNT_HIGH | FIFO_COUNT_LOW => {
                let count = self.fifo_count();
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

    /// Specific force in m/s^2 (+g upward at rest) and angular rate in rad/s,
    /// from the time of the last [`Icm43600::advance`] on. A real part's
    /// readings never stand still and firmware may wait until they move: the
    /// noise is the caller's to give.
    pub fn set_motion(&mut self, accel: [f64; 3], gyro: [f64; 3]) {
        self.hold();
        self.accel = accel;
        self.gyro = gyro;
    }

    /// When the next sample is taken or an interrupt pulse ends.
    pub fn due(&self) -> Option<u64> {
        let end = self
            .raised
            .map(|at| at + PULSE)
            .filter(|&end| end > self.now);
        self.next.into_iter().chain(end).min()
    }

    /// The INT1 pin: a pulse for each interrupting sample.
    pub fn interrupt(&self) -> bool {
        let raised = self.raised.is_some_and(|at| self.now < at + PULSE);
        let high = self.register(INTERRUPT_CONFIG) & ACTIVE_HIGH != 0;
        raised == high
    }

    pub fn start(&mut self, read: bool) {
        self.addressing = !read;
        // One moment for a whole read: a value that is still settling must not
        // change between its two bytes.
        if read && self.pointer < DATA_END {
            self.data = self.sample(self.now);
        }
    }

    /// `true`: acknowledged.
    pub fn write(&mut self, byte: u8, now: u64) -> bool {
        self.advance(now);
        if std::mem::take(&mut self.addressing) {
            self.pointer = byte & 0x7f;
        } else {
            let at = self.pointer;
            self.write_register(at, byte);
            self.step();
        }
        true
    }

    pub fn read(&mut self, now: u64) -> u8 {
        self.advance(now);
        let at = self.pointer;
        let byte = self.read_register(at);
        self.step();
        byte
    }
}

impl Default for Icm43600 {
    fn default() -> Self {
        Self::new()
    }
}
