// SPDX-License-Identifier: MIT OR Apache-2.0
//! The timer of `drivers/clocksource/timer-rockchip.c` in its RK3288 layout:
//! a 24 MHz down counter that stops at zero or reloads.

const LOAD: u32 = 0x00;
const LOAD_HIGH: u32 = 0x04;
const CURRENT: u32 = 0x08;
const CURRENT_HIGH: u32 = 0x0c;
const CONTROL: u32 = 0x10;
const STATUS: u32 = 0x18;
const ENABLE: u32 = 1;
const ONE_SHOT: u32 = 1 << 1;
const UNMASK: u32 = 1 << 2;
const HZ: u128 = 24_000_000;
const NS: u128 = 1_000_000_000;

#[derive(Default)]
pub struct Timer {
    load: u64,
    control: u32,
    /// The counter reached zero and nobody cleared it.
    expired: bool,
    /// When it was enabled, while it runs.
    start: Option<u64>,
    /// The expiry waited for, counted from the start.
    next: u64,
}

impl Timer {
    fn period(&self) -> u128 {
        u128::from(self.load) + 1
    }

    pub fn due(&self) -> Option<u64> {
        let cycles = self.period() * u128::from(self.next);
        let ns = u128::from(self.start?) + (cycles * NS).div_ceil(HZ);
        u64::try_from(ns).ok()
    }

    pub fn advance(&mut self, now: u64) {
        if self.due().is_none_or(|at| at > now) {
            return;
        }
        self.expired = true;
        if self.control & ONE_SHOT != 0 {
            self.start = None;
        } else if let Some(start) = self.start {
            let cycles = u128::from(now - start) * HZ / NS;
            self.next = (cycles / self.period()) as u64 + 1;
        }
    }

    pub fn irq(&self) -> bool {
        self.expired && self.control & UNMASK != 0
    }

    fn current(&self, now: u64) -> u64 {
        let Some(start) = self.start else {
            return 0;
        };
        let into = u128::from(now - start) * HZ / NS % self.period();
        self.load - into as u64
    }

    pub fn read(&self, offset: u32, now: u64) -> u32 {
        match offset {
            LOAD => self.load as u32,
            LOAD_HIGH => (self.load >> 32) as u32,
            CURRENT => self.current(now) as u32,
            CURRENT_HIGH => (self.current(now) >> 32) as u32,
            CONTROL => self.control,
            STATUS => u32::from(self.expired),
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64) {
        match offset {
            LOAD => self.load = self.load & !0xffff_ffff | u64::from(value),
            LOAD_HIGH => self.load = self.load & 0xffff_ffff | u64::from(value) << 32,
            CONTROL => {
                if value & ENABLE == 0 {
                    self.start = None;
                } else if self.start.is_none() {
                    self.start = Some(now);
                    self.next = 1;
                }
                self.control = value;
            }
            STATUS if value & 1 != 0 => self.expired = false,
            _ => {}
        }
    }
}
