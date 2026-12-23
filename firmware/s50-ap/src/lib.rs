// SPDX-License-Identifier: Apache-2.0
//! Minimal polling AP example. No map, pose, wheel commands or navigation
//! logic from the host. A framed response triggers one short bench exercise.
#[allow(dead_code)]
#[path = "../../../crates/sim-core/src/node_contract.rs"]
mod wire;
use core::ffi::c_void;
use s50_protocol::{Decoder, VERSION_REQUEST};
use sweepersim_fw_ap::{lds, link};
use wire::{NodeBusV1, AP, NODE_ABI, READY, S50};

const UART1: u32 = 0x01c2_8400;
const UART2: u32 = 0x01c2_8800;
const PG: u32 = 0x01c2_0800 + 6 * 0x24;
const PH: u32 = PG + 0x24;
const PWM: u32 = 0x01c2_1400;

#[derive(Default)]
struct Demo {
    rx: Decoder,
    started: Option<u64>,
    idle: bool,
    scanner: lds::Parser,
}

impl Demo {
    fn send(bus: &NodeBusV1, bytes: &[u8]) -> Result<(), i32> {
        for b in bytes {
            bus.store(UART2, 4, u32::from(*b))?;
        }
        Ok(())
    }

    fn step(&mut self, bus: &NodeBusV1) -> Result<(), i32> {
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
pub extern "C" fn sweepersim_node_v1_supports(profile: u32, role: u32) -> u32 {
    u32::from((profile, role) == (S50, AP))
}
#[no_mangle]
pub extern "C" fn sweepersim_node_v1_create(profile: u32, role: u32) -> *mut c_void {
    if sweepersim_node_v1_supports(profile, role) == 0 {
        return core::ptr::null_mut();
    }
    Box::into_raw(Box::new(Demo::default())).cast()
}
/// # Safety
/// Both pointers must be valid, the context exclusive and bus borrowed per node.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_node_v1_step(ctx: *mut c_void, bus: *const NodeBusV1) -> i32 {
    if ctx.is_null() || bus.is_null() {
        return -1;
    }
    let bus = unsafe { &*bus };
    if bus.abi != NODE_ABI
        || bus.size != core::mem::size_of::<NodeBusV1>() as u32
        || sweepersim_node_v1_supports(bus.profile, bus.role) == 0
    {
        return -1;
    }
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        (&mut *ctx.cast::<Demo>()).step(bus)
    })) {
        Ok(Ok(())) => READY,
        Ok(Err(code)) => code,
        Err(_) => -2,
    }
}
/// # Safety
/// ctx is the previously returned context, no longer in use.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_node_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        unsafe { drop(Box::from_raw(ctx.cast::<Demo>())) }
    }
}
