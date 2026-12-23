//! A test library for every SIL role and interface, built on the types crate.
//! It speaks v2, and v1 with the board I/O extension (`--cfg v1only` leaves v2
//! out). After Start the AP asks for a slow forward drive: in direct mode
//! through its `Actuation`, in link mode in a frame, which is all the MCU sees
//! then; the MCU answers with its step count. Built with `--cfg changed` it is
//! "a new build" whose left duty differs from step 1500 on.
#![allow(dead_code, unexpected_cfgs)]

#[path = "../../../sweepersim-sil/src/lib.rs"]
mod sil;

use sil::io::{Board, Outputs};
use sil::{link, v2, Actuation, Sensors, DIRECT, DUTY, MCU, NAVIGATION, TICKS_PER_MS, VELOCITY};
use std::ffi::c_void;

#[derive(Default)]
struct State {
    role: u32,
    driving: bool,
    /// The last drive command the MCU received over the link.
    command: f64,
    heard: u32,
    linked: bool,
    tick: u64,
    told: bool,
    sender: link::Sender,
    /// What the AP last heard from the MCU.
    reply: u64,
    storage: usize,
}

fn new(role: u32) -> *mut c_void {
    Box::into_raw(Box::new(State { role, ..State::default() })).cast()
}

fn act(state: &mut State, s: &Sensors, request: &Actuation, out: &mut Actuation) {
    state.tick = s.tick / TICKS_PER_MS;
    if s.keys & 1 != 0 {
        state.driving = true;
    }
    // A strict AP has no keys: it drives from the start.
    let speed = if state.driving { 0.1 } else { 0.0 };
    match state.role {
        NAVIGATION => {
            out.flags = VELOCITY;
            out.linear = speed;
        }
        MCU => {
            let wanted = if state.linked { state.command } else { request.linear };
            out.flags = DUTY;
            out.duty = [wanted * 3.0; 2];
            if cfg!(changed) && state.tick >= 1500 {
                out.duty[0] += 0.01;
            }
        }
        DIRECT => {
            out.flags = DUTY;
            out.duty = [speed * 3.0; 2];
            if s.bumper != 0 {
                out.duty = [-0.3, -0.1];
            }
            if cfg!(changed) && state.tick >= 1500 {
                out.duty[0] += 0.01;
            }
        }
        _ => {}
    }
}

fn tell(state: &mut State, s: &Sensors, b: &Board) {
    if !state.told && state.role == DIRECT {
        state.told = true;
        eprintln!(
            "board flags={:#x} cliff={:?} wall={} battery={:?} current={:?}",
            b.flags, b.cliff_adc, b.wall_adc, b.battery_adc, b.wheel_current_a
        );
    }
    if state.role == DIRECT && state.heard == 0 && s.rays[..s.ray_count as usize].iter().any(|r| r.bin >= 360) {
        state.heard = 1;
        eprintln!("bin above 359");
    }
}

#[no_mangle]
pub extern "C" fn s50_sil_v1_create(_abi: u32, role: u32) -> *mut c_void {
    new(role)
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(
    ctx: *mut c_void, sensors: *const Sensors, request: *const Actuation, result: *mut Actuation,
) -> i32 {
    let (state, s) = unsafe { (&mut *ctx.cast::<State>(), &*sensors) };
    act(state, s, unsafe { &*request }, unsafe { &mut *result });
    0
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_io_v1_step(
    ctx: *mut c_void, sensors: *const Sensors, board: *const Board, request: *const Actuation,
    _requested: *const Outputs, result: *mut Actuation, _outputs: *mut Outputs,
) -> i32 {
    let (state, s, b) = unsafe { (&mut *ctx.cast::<State>(), &*sensors, &*board) };
    tell(state, s, b);
    act(state, s, unsafe { &*request }, unsafe { &mut *result });
    0
}

#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    drop(unsafe { Box::from_raw(ctx.cast::<State>()) });
}

#[cfg(not(v1only))]
mod two {
    use super::*;

    #[no_mangle]
    pub unsafe extern "C" fn sweepersim_sil_v2_create(config: *const v2::Config) -> *mut c_void {
        let c = unsafe { &*config };
        assert_eq!((c.abi, c.size as usize), (v2::ABI, std::mem::size_of::<v2::Config>()));
        eprintln!(
            "config role={} model={} track={:.4} radius={:.4} ppt={} lidar={:.3}x{} cliffs={} link={}",
            c.role, c.model(), c.track_m, c.wheel_radius_m, c.pulses_per_turn, c.lidar_pose[0], c.lidar_bins,
            c.cliff_count, c.link_baud
        );
        new(c.role)
    }

    #[no_mangle]
    pub unsafe extern "C" fn sweepersim_sil_v2_storage(ctx: *mut c_void, bytes: *mut u8, len: u32) -> i32 {
        let (state, store) = unsafe { (&mut *ctx.cast::<State>(), std::slice::from_raw_parts_mut(bytes, len as usize)) };
        state.storage = store.len();
        let slot = usize::from(state.role == MCU);
        store[slot] += 1;
        eprintln!("boot {} of role {}", store[slot], state.role);
        0
    }

    #[no_mangle]
    pub unsafe extern "C" fn sweepersim_sil_v2_step(
        ctx: *mut c_void, input: *const v2::Input, output: *mut v2::Output,
    ) -> i32 {
        let (state, input, out) = unsafe { (&mut *ctx.cast::<State>(), &*input, &mut *output) };
        state.linked = input.flags & v2::LINK != 0;
        let s = &input.sensors;
        for frame in link::received(input) {
            let p = frame.payload();
            if state.role == MCU && p.len() == 9 {
                // A checksum of the firmware's own, as on a real line.
                if p[..8].iter().fold(0u8, |a, b| a.wrapping_add(*b)) == p[8] {
                    state.command = f64::from_le_bytes(p[..8].try_into().unwrap());
                } else {
                    eprintln!("bad checksum seq {}", frame.seq);
                }
                if state.heard == 0 {
                    state.heard = 1;
                    eprintln!("first frame seq {} sent {} now {}", frame.seq, frame.sent_tick, s.tick);
                }
            }
            if state.role == NAVIGATION && p.len() == 8 {
                state.reply = u64::from_le_bytes(p.try_into().unwrap());
            }
        }
        tell(state, s, &input.board);
        if input.flags & v2::STRICT != 0 && state.role == NAVIGATION {
            state.driving = true;
        }
        act(state, s, &input.request, &mut out.result);
        if state.role == NAVIGATION {
            out.outputs.scanner = 0.7;
        }
        if state.tick == 1000 {
            eprintln!(
                "role {} sees pulses={:?} rays={} wheels={:?} keys={} soc={:.3} volts={:.1} board={} reply={}",
                state.role, s.pulses, s.ray_count, s.wheels, s.keys, input.board.battery_soc, input.board.battery_v,
                input.flags & v2::BOARD != 0, state.reply
            );
        }
        if state.linked && state.role == NAVIGATION && state.tick % 20 == 0 {
            let value: f64 = if state.driving { 0.1 } else { 0.0 };
            let mut payload = [0; 9];
            payload[..8].copy_from_slice(&value.to_le_bytes());
            payload[8] = payload[..8].iter().fold(0u8, |a, b| a.wrapping_add(*b));
            state.sender.send(input, out, &payload);
        }
        if state.linked && state.role == MCU && state.tick % 100 == 0 {
            let tick = state.tick;
            state.sender.send(input, out, &tick.to_le_bytes());
        }
        0
    }

    #[no_mangle]
    pub unsafe extern "C" fn sweepersim_sil_v2_destroy(ctx: *mut c_void) {
        drop(unsafe { Box::from_raw(ctx.cast::<State>()) });
    }
}
