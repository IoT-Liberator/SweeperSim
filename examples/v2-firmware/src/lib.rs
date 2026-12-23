// SPDX-License-Identifier: Apache-2.0
//! A version 2 firmware over the `sweepersim-sil` types: one library for both
//! processors. The application processor drives ahead after Start and turns
//! away from what the bumper meets; the microcontroller turns the velocity it
//! is asked for into wheel duties. With the processor link the velocity
//! travels in a frame, otherwise in `request`.

use std::ffi::c_void;
use sweepersim_sil::{link, v2, DUTY, MCU, NAVIGATION, VELOCITY};

#[derive(Default)]
struct State {
    role: u32,
    track_m: f64,
    driving: bool,
    /// Steps left of backing off (first part) and turning.
    escape: u32,
    sender: link::Sender,
    /// The last velocity and turn rate received over the link.
    wanted: [f64; 2],
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_create(config: *const v2::Config) -> *mut c_void {
    let config = unsafe { &*config };
    if config.abi != v2::ABI || config.size as usize != std::mem::size_of::<v2::Config>() {
        return std::ptr::null_mut();
    }
    let state = State {
        role: config.role,
        track_m: config.track_m,
        ..State::default()
    };
    Box::into_raw(Box::new(state)).cast()
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_step(
    ctx: *mut c_void,
    input: *const v2::Input,
    output: *mut v2::Output,
) -> i32 {
    let (state, input, output) = unsafe { (&mut *ctx.cast::<State>(), &*input, &mut *output) };
    let sensors = &input.sensors;
    let linked = input.flags & v2::LINK != 0;
    match state.role {
        NAVIGATION => {
            // A strict application processor has no panel keys: it sets off at once.
            state.driving |= sensors.keys & 1 != 0 || input.flags & v2::STRICT != 0;
            if sensors.bumper != 0 {
                state.escape = 1500;
            }
            let (linear, angular) = if !state.driving {
                (0.0, 0.0)
            } else if state.escape > 900 {
                (-0.1, 0.0)
            } else if state.escape > 0 {
                (0.0, 1.2)
            } else {
                (0.2, 0.0)
            };
            state.escape = state.escape.saturating_sub(1);
            output.result.flags = VELOCITY;
            output.result.linear = linear;
            output.result.angular = angular;
            output.outputs.scanner = 0.7;
            if linked && sensors.tick % 1_440_000 == 0 {
                let mut payload = [0; 16];
                payload[..8].copy_from_slice(&f64::to_le_bytes(linear));
                payload[8..].copy_from_slice(&f64::to_le_bytes(angular));
                state.sender.send(input, output, &payload);
            }
        }
        MCU => {
            for frame in link::received(input) {
                if let Ok(payload) = <[u8; 16]>::try_from(frame.payload()) {
                    let value = |at: usize| {
                        f64::from_le_bytes(payload[at..at + 8].try_into().expect("8 bytes"))
                    };
                    state.wanted = [value(0), value(8)];
                }
            }
            let [linear, angular] = if linked {
                state.wanted
            } else {
                [input.request.linear, input.request.angular]
            };
            let half = state.track_m / 2.0;
            // About 3 duty per m/s of rim speed.
            output.result.flags = DUTY;
            output.result.duty = [linear - angular * half, linear + angular * half]
                .map(|speed| (speed * 3.0).clamp(-1.0, 1.0));
        }
        _ => {}
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_destroy(ctx: *mut c_void) {
    drop(unsafe { Box::from_raw(ctx.cast::<State>()) });
}
