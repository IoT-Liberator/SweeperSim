// SPDX-License-Identifier: Apache-2.0
//! A register library in place of the S50's drive microcontroller: it answers
//! a version request on USART2 with a made-up presence field, reports Start
//! and the bumper, and turns a speed request into a fixed duty by its sign.
//! No feedback control.
use s50_driver::link;
use std::collections::VecDeque;
use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};
use sweepersim_firmware::registers::{
    Bus, RegisterBus, PROFILE_S50 as S50, READY, ROLE_MCU as MCU,
};
use sweepersim_s50_serial_link::{encode, Decoder};

#[path = "../../slow.rs"]
mod slow;

const RCC: u32 = 0x4002_1000;
const PA: u32 = 0x4001_0800;
const PB: u32 = 0x4001_0c00;
const PD: u32 = 0x4001_1400;
const PE: u32 = 0x4001_1800;
const TIM3: u32 = 0x4000_0400;
const USART2: u32 = 0x4000_4400;
const IDR: u32 = 8;
const BSRR: u32 = 16;
const RXNE: u32 = 1 << 5;
const TXE: u32 = 1 << 7;

#[derive(Default)]
struct F103 {
    slow: slow::Slow,
    configured: bool,
    idle: bool,
    decoder: Decoder,
    reply: VecDeque<u8>,
    /// Start has been seen released, so a low level now is a press.
    armed: bool,
    panel: (u8, u8),
}

impl F103 {
    fn configure(bus: &Bus) -> Result<(), i32> {
        // Modelled 8 MHz HSE × 9, PCLK1 = 36 MHz. Enable GPIO A/B/D/E, TIM3, USART2.
        bus.store(RCC, 4, (1 << 24) | (1 << 16) | 1)?;
        bus.store(RCC + 4, 4, (7 << 18) | (1 << 16) | (4 << 8) | 2)?;
        bus.store(RCC + 0x18, 4, bus.load(RCC + 0x18, 4)? | 0x6c)?;
        bus.store(RCC + 0x1c, 4, bus.load(RCC + 0x1c, 4)? | 0x20002)?;

        // PA2/3 serial, PA11 enable, PA12 idle request, PB0/1 PWM, PE4/7 direction.
        for (reg, mask, mode) in [
            (PA, 0xff00, 0x4b00),
            (PA + 4, 0xff000, 0x42000),
            (PB, 0xff, 0xbb),
            (PE, 0xf00f_0000, 0x2002_0000),
        ] {
            bus.store(reg, 4, (bus.load(reg, 4)? & !mask) | mode)?;
        }
        bus.store(USART2 + 8, 4, 31)?; // nearest divider to 36 MHz / 1.152 Mbaud
        bus.store(USART2 + 12, 4, 0x200c)?; // UE, TE, RE
        Self::drive(bus, 0, 0)?;
        bus.store(TIM3 + 0x2c, 4, 999)?;
        bus.store(TIM3 + 0x1c, 4, 0x6060)?; // PWM mode 1 on channels 3 and 4
        bus.store(TIM3 + 0x20, 4, 0x1100)?;
        bus.store(TIM3, 4, 1)
    }

    fn drive(bus: &Bus, left: i8, right: i8) -> Result<(), i32> {
        // Three demonstration levels per wheel. PE4 is active in reverse.
        let bit = |pin, set| 1u32 << if set { pin } else { pin + 16 };
        bus.store(PE + BSRR, 4, bit(7, left > 0) | bit(4, right < 0))?;
        bus.store(TIM3 + 0x40, 4, if left == 0 { 0 } else { 360 })?;
        bus.store(TIM3 + 0x3c, 4, if right == 0 { 0 } else { 360 })?;
        bus.store(PA + BSRR, 4, bit(11, left != 0 || right != 0))
    }

    fn receive(&mut self, bus: &Bus, byte: u8) -> Result<(), i32> {
        let Some(frame) = self.decoder.push(byte) else {
            return Ok(());
        };
        for field in frame.tlvs() {
            match (field.kind, field.value) {
                // A fixture-specific presence marker, never a device version.
                (0x80, []) => self.reply = encode(&[0xed, 1, 1]).into(),
                (0xc0, [a, b, c, d, e, f, g, h, 0, 0, 0, 0]) => {
                    let v = f32::from_le_bytes([*a, *b, *c, *d]);
                    let w = f32::from_le_bytes([*e, *f, *g, *h]);
                    if !v.is_finite() || !w.is_finite() {
                        Self::drive(bus, 0, 0)?;
                    } else if v != 0.0 {
                        Self::drive(bus, v.signum() as i8, v.signum() as i8)?;
                    } else if w != 0.0 {
                        Self::drive(bus, -w.signum() as i8, w.signum() as i8)?;
                    } else {
                        Self::drive(bus, 0, 0)?;
                    }
                }
                _ => {}
            }
        }
        Ok(())
    }

    /// Report the Start key (PD7, low while pressed) and the bumper switches
    /// (PD8 and PD10, high while closed) when they change.
    fn watch_panel(&mut self, bus: &Bus) -> Result<(), i32> {
        let pins = bus.load(PD + IDR, 4)?;
        let released = pins & (1 << 7) != 0;
        self.armed |= released;
        let now = (
            u8::from(self.armed && !released),
            (pins >> 8 & 1) as u8 | (pins >> 9 & 2) as u8,
        );
        if now != self.panel {
            self.panel = now;
            self.reply.extend(encode(&[link::PANEL, 2, now.0, now.1]));
        }
        Ok(())
    }

    fn step(&mut self, bus: &Bus) -> Result<(), i32> {
        self.slow.at(bus.ticks, bus.hz);
        if !self.configured {
            Self::configure(bus)?;
            self.configured = true;
        }
        let idle = bus.load(PA + IDR, 4)? & (1 << 12) != 0;
        if idle && !self.idle {
            Self::drive(bus, 0, 0)?;
            self.decoder.reset();
            self.reply.clear();
        }
        self.idle = idle;
        self.watch_panel(bus)?;
        let status = bus.load(USART2, 4)?;
        if status & RXNE != 0 {
            let byte = bus.load(USART2 + 4, 4)? as u8;
            if !idle {
                self.receive(bus, byte)?;
            }
        }
        if status & TXE != 0 {
            if let Some(byte) = self.reply.pop_front() {
                bus.store(USART2 + 4, 4, byte.into())?;
            }
        }
        Ok(())
    }
}

#[no_mangle]
pub extern "C" fn sweepersim_register_library_v1_supports(profile: u32, role: u32) -> u32 {
    u32::from((profile, role) == (S50, MCU))
}

#[no_mangle]
pub extern "C" fn sweepersim_register_library_v1_create(profile: u32, role: u32) -> *mut c_void {
    if sweepersim_register_library_v1_supports(profile, role) == 0 {
        return std::ptr::null_mut();
    }
    let slow = slow::Slow::from_env("SWEEPERSIM_TEST_MCU_DELAY_US");
    Box::into_raw(Box::new(F103 {
        slow,
        ..F103::default()
    }))
    .cast()
}

/// # Safety
/// The caller owns a valid node, exclusively borrowed for this call. The bus
/// and its callbacks must remain live for the duration of this call only.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_register_library_v1_step(
    ctx: *mut c_void,
    bus: *const RegisterBus,
) -> i32 {
    if ctx.is_null() {
        return -1;
    }
    // SAFETY: the bus of the running step.
    let Some(bus) = (unsafe { Bus::of(bus) }) else {
        return -1;
    };
    if sweepersim_register_library_v1_supports(bus.profile, bus.role) == 0
        || bus.hz != 72_000_000
        || bus.budget == 0
    {
        return -1;
    }
    match catch_unwind(AssertUnwindSafe(|| {
        // SAFETY: `ctx` is not null, so what create returned, lent to this step.
        unsafe { &mut *ctx.cast::<F103>() }.step(&bus)
    })) {
        Ok(Ok(())) => READY,
        Ok(Err(_)) => -2,
        Err(_) => -3,
    }
}

/// # Safety
/// Pass a live context exactly once, after its final step, or pass null.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_register_library_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        // SAFETY: not null, so from create's Box, destroyed once.
        unsafe { drop(Box::from_raw(ctx.cast::<F103>())) };
    }
}

#[cfg(test)]
mod tests;
