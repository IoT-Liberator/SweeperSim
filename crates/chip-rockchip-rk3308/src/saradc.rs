// SPDX-License-Identifier: MIT OR Apache-2.0
//! Successive approximation ADC, the first controller version of
//! `drivers/iio/adc/rockchip_saradc.c` (the RK3399 data, which the RK3308 node
//! falls back to): one 10-bit conversion per write to the control register.
//!
//! The voltages come from outside the converter, from the sources that a host
//! connects with `Rk3308::connect_analog`. A K10+'s are the parts in
//! `crates/hypervisor-worker/src/wired.rs`.

const DATA: u32 = 0x00;
const STATUS: u32 = 0x04;
const CONTROL: u32 = 0x08;
const POWER_UP_DELAY: u32 = 0x0c;
const INTERRUPT: u32 = 1 << 6;
const INTERRUPT_ENABLE: u32 = 1 << 5;
const POWER: u32 = 1 << 3;
/// Clocks of one conversion after the power-up delay.
const CONVERSION_CLOCKS: u64 = 13;
/// The converter's reference: the voltage of a full scale reading.
pub const REFERENCE_MV: u32 = 1800;

#[derive(Default)]
pub struct Saradc {
    inputs: [u32; crate::ADC_INPUTS as usize],
    data: u32,
    control: u32,
    delay: u32,
    due: Option<u64>,
}

impl Saradc {
    pub fn set_input(&mut self, channel: usize, millivolts: u32) {
        self.inputs[channel] = millivolts;
    }

    /// Back to power-on, the voltages still applied.
    pub fn reset(&mut self) {
        *self = Self {
            inputs: self.inputs,
            ..Self::default()
        };
    }

    pub fn due(&self) -> Option<u64> {
        self.due
    }

    pub fn advance(&mut self, now: u64) {
        if self.due.is_some_and(|at| at <= now) {
            self.due = None;
            let mv = self.inputs[(self.control & 7) as usize].min(REFERENCE_MV);
            self.data = (mv * 1024 / REFERENCE_MV).min(1023);
            self.control |= INTERRUPT;
        }
    }

    pub fn irq(&self) -> bool {
        self.control & (INTERRUPT | INTERRUPT_ENABLE) == INTERRUPT | INTERRUPT_ENABLE
    }

    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            DATA => self.data,
            STATUS => u32::from(self.due.is_some()),
            CONTROL => self.control,
            POWER_UP_DELAY => self.delay,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, clock_hz: u64) {
        match offset {
            CONTROL => {
                // Writing clears the interrupt; power off abandons.
                self.control = value & !INTERRUPT;
                let clocks = u64::from(self.delay & 0x3f) + CONVERSION_CLOCKS;
                self.due = (value & POWER != 0)
                    .then(|| now + (clocks * 1_000_000_000).div_ceil(clock_hz.max(1)));
            }
            POWER_UP_DELAY => self.delay = value,
            _ => {}
        }
    }
}
