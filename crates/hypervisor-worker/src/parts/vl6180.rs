// SPDX-License-Identifier: Apache-2.0
//! ST VL6180, a time of flight range and light sensor on I2C, as far as its
//! datasheet and `drivers/iio/light/vl6180.c` of Linux use it for single shot
//! measurements. A measurement is ready at once, and the light level is zero.

use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_chip_rockchip_rk3308::I2cDevice;

const MODEL_ID: u16 = 0x000;
const INTERRUPT_CLEAR: u16 = 0x015;
const OUT_OF_RESET: u16 = 0x016;
const RANGE_START: u16 = 0x018;
const LIGHT_START: u16 = 0x038;
const RANGE_STATUS: u16 = 0x04d;
const INTERRUPT_STATUS: u16 = 0x04f;
const RANGE_VALUE: u16 = 0x062;
const RANGE_READY: u8 = 0x04;
const LIGHT_READY: u8 = 0x20;
/// The range status' error code for a target that gave no return.
const NO_TARGET: u8 = 11 << 4;
const DEVICE_READY: u8 = 0x01;
const REGISTERS: usize = 0x200;

struct State {
    registers: [u8; REGISTERS],
    pointer: u16,
    /// Address bytes still to come.
    addressing: u8,
    /// Millimetres to the target.
    range: Option<u8>,
}

impl State {
    fn write_register(&mut self, at: u16, value: u8) {
        match at {
            MODEL_ID | RANGE_STATUS | INTERRUPT_STATUS => {}
            INTERRUPT_CLEAR => {
                let status = &mut self.registers[usize::from(INTERRUPT_STATUS)];
                *status &= !(if value & 1 != 0 { 0x07 } else { 0 });
                *status &= !(if value & 2 != 0 { 0x38 } else { 0 });
            }
            RANGE_START if value & 1 != 0 => {
                self.registers[usize::from(RANGE_VALUE)] = self.range.unwrap_or(255);
                self.registers[usize::from(RANGE_STATUS)] =
                    DEVICE_READY | self.range.map_or(NO_TARGET, |_| 0);
                self.registers[usize::from(INTERRUPT_STATUS)] |= RANGE_READY;
            }
            LIGHT_START if value & 1 != 0 => {
                self.registers[usize::from(INTERRUPT_STATUS)] |= LIGHT_READY;
            }
            _ => {
                if let Some(register) = self.registers.get_mut(usize::from(at)) {
                    *register = value;
                }
            }
        }
    }
}

/// One sensor. Clones are the same part.
#[derive(Clone)]
pub struct Vl6180(Arc<Mutex<State>>);

impl Default for Vl6180 {
    fn default() -> Self {
        Self::new()
    }
}

impl Vl6180 {
    pub fn new() -> Self {
        let mut registers = [0; REGISTERS];
        registers[usize::from(MODEL_ID)] = 0xb4;
        registers[usize::from(OUT_OF_RESET)] = 1;
        registers[usize::from(RANGE_STATUS)] = DEVICE_READY;
        Self(Arc::new(Mutex::new(State {
            registers,
            pointer: 0,
            addressing: 0,
            range: None,
        })))
    }

    fn state(&self) -> MutexGuard<'_, State> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// What the next measurements see.
    pub fn set_range(&self, millimetres: Option<u8>) {
        self.state().range = millimetres;
    }
}

impl I2cDevice for Vl6180 {
    fn start(&mut self, read: bool) {
        self.state().addressing = if read { 0 } else { 2 };
    }

    fn write(&mut self, byte: u8, _now: u64) -> bool {
        let mut state = self.state();
        if state.addressing > 0 {
            state.pointer = state.pointer << 8 | u16::from(byte);
            state.addressing -= 1;
        } else {
            let at = state.pointer;
            state.write_register(at, byte);
            state.pointer = at.wrapping_add(1);
        }
        true
    }

    fn read(&mut self, _now: u64) -> u8 {
        let mut state = self.state();
        let at = state.pointer;
        state.pointer = at.wrapping_add(1);
        state.registers.get(usize::from(at)).copied().unwrap_or(0)
    }

    fn stop(&mut self) {}
}
