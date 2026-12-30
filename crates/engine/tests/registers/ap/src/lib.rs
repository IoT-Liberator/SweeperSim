// SPDX-License-Identifier: Apache-2.0
//! A register library in place of the S50's application processor, polling. No map, pose, wheel commands or navigation
//! logic from the host. A framed response triggers one short bench exercise.
use core::ffi::c_void;
use s50_driver::{lds, link};
use sweepersim_firmware::registers::{Bus, RegisterBus, PROFILE_S50 as S50, READY, ROLE_AP as AP};
use sweepersim_s50_serial_link::{Decoder, VERSION_REQUEST};

#[path = "../../slow.rs"]
mod slow;

const UART1: u32 = 0x01c2_8400;
const UART2: u32 = 0x01c2_8800;
const PG: u32 = 0x01c2_0800 + 6 * 0x24;
const PH: u32 = PG + 0x24;
const PWM: u32 = 0x01c2_1400;

#[derive(Default)]
struct Demo {
    slow: slow::Slow,
    rx: Decoder,
    started: Option<u64>,
    idle: bool,
    scanner: lds::Parser,
}

impl Demo {
    fn send(bus: &Bus, bytes: &[u8]) -> Result<(), i32> {
        for b in bytes {
            bus.store(UART2, 4, u32::from(*b))?;
        }
        Ok(())
    }

    fn step(&mut self, bus: &Bus) -> Result<(), i32> {
        self.slow.at(bus.ticks, bus.hz);
        if bus.ticks == 0 {
            // PG13 output low (active), PH0 PWM0, period 1000, 60% high.
            bus.store(PG + 4, 4, 1 << 20)?;
            bus.store(PG + 16, 4, 0)?;
            bus.store(PH, 4, 2)?;
            bus.store(PWM + 4, 4, (999 << 16) | 600)?;
            bus.store(PWM, 4, 0x70)?;
            for uart in [UART1, UART2] {
                bus.store(uart + 12, 4, 3)?; // 8N1
                bus.store(uart + 4, 4, 1)?; // enable receive
            }
            Self::send(bus, &VERSION_REQUEST)?;
        }
        while bus.load(UART1 + 20, 4)? & 1 != 0 {
            // The exercise reads the scanner; it does not steer by it.
            let _packet = self.scanner.push(bus.load(UART1, 4)? as u8);
        }
        while bus.load(UART2 + 20, 4)? & 1 != 0 {
            let b = bus.load(UART2, 4)? as u8;
            let Some(frame) = self.rx.push(b) else {
                continue;
            };
            if link::acknowledges(&frame) && self.started.is_none() {
                // One forward request of four encoder counts per 20 ms.
                Self::send(bus, &link::velocity(4.0, 0.0))?;
                self.started = Some(bus.ticks);
            }
        }
        // Only the MCU drives the bridges. Assert idle after 400 ms.
        if !self.idle
            && self
                .started
                .is_some_and(|start| bus.ticks - start >= u64::from(bus.hz) * 2 / 5)
        {
            bus.store(PG + 16, 4, 1 << 13)?;
            self.idle = true;
        }
        Ok(())
    }
}

#[no_mangle]
pub extern "C" fn sweepersim_register_library_v1_supports(profile: u32, role: u32) -> u32 {
    u32::from((profile, role) == (S50, AP))
}
#[no_mangle]
pub extern "C" fn sweepersim_register_library_v1_create(profile: u32, role: u32) -> *mut c_void {
    if sweepersim_register_library_v1_supports(profile, role) == 0 {
        return core::ptr::null_mut();
    }
    let slow = slow::Slow::from_env("SWEEPERSIM_TEST_AP_DELAY_US");
    Box::into_raw(Box::new(Demo {
        slow,
        ..Demo::default()
    }))
    .cast()
}
/// # Safety
/// Both pointers must be valid, the context exclusive and bus borrowed as sweepersim_registers.h says.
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
    if sweepersim_register_library_v1_supports(bus.profile, bus.role) == 0 {
        return -1;
    }
    // SAFETY: `ctx` is not null, so what create returned, lent to this step.
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        (&mut *ctx.cast::<Demo>()).step(&bus)
    })) {
        Ok(Ok(())) => READY,
        Ok(Err(code)) => code,
        Err(_) => -2,
    }
}
/// # Safety
/// ctx is the previously returned context, no longer in use.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_register_library_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        // SAFETY: not null, so from create's Box, destroyed once.
        unsafe { drop(Box::from_raw(ctx.cast::<Demo>())) }
    }
}
