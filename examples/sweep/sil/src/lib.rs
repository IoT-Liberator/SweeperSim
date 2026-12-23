// SPDX-License-Identifier: Apache-2.0
//! The only code that knows the simulator: it turns the version 2 structs of
//! `sil.h` into the inputs of `sweep-core` and back, and carries the bytes of
//! the two halves over the simulator's processor link.
//!
//! One library serves both slots. It needs a link (a strict session has one).
use std::alloc::{alloc_zeroed, Layout};
use std::ffi::c_void;
use std::fmt::Write as _;
use sweep_core::{map, proto::Frame, Ap, Body, IrEdge, Mcu, McuInput, Ray};
use sweepersim_sil::{link, v2, DUTY, MCU, NAVIGATION, TICKS_PER_MS};

pub mod replay;

/// One per processor.
enum Half {
    Ap(Box<Ap>, String),
    Mcu(Box<Mcu>),
}

struct Ctx {
    half: Half,
    sender: link::Sender,
}

fn body(c: &v2::Config) -> Body {
    let mut cliff = [(0.0, 0.0); 8];
    for (to, from) in cliff.iter_mut().zip(c.cliff_pose) {
        *to = (from[0] as f32, from[1] as f32);
    }
    Body {
        radius: c.body_radius_m as f32,
        track: c.track_m as f32,
        pulse_m: (std::f64::consts::TAU * c.wheel_radius_m / c.pulses_per_turn) as f32,
        lidar: (c.lidar_pose[0] as f32, c.lidar_pose[1] as f32),
        cliff,
        cliff_count: (c.cliff_count as usize).min(8),
    }
}

fn mcu_input(input: &v2::Input) -> McuInput {
    let (s, b) = (&input.sensors, &input.board);
    let mut i = McuInput {
        t_us: s.tick / (TICKS_PER_MS / 1000),
        dt: s.dt as f32,
        pulses: s.pulses,
        accel: s.accel.map(|v| v as f32),
        gyro_z: s.gyro[2] as f32,
        bumper: s.bumper,
        cliff: s.cliff,
        keys: s.keys,
        cap_pressed: s.lds_bumper != 0 || b.flags & 128 != 0,
        dock_present: b.flags & (2 | 4) != 0,
        charging: b.flags & 16 != 0,
        bin_removed: b.flags & 64 != 0,
        wheel_drop: [b.flags & 256 != 0, b.flags & 512 != 0],
        battery_adc: b.battery_adc[0],
        wheel_current: b.wheel_current_a.map(|v| v as f32),
        ir_count: (b.edge_count as usize).min(8),
        ..McuInput::default()
    };
    for (to, e) in i.ir.iter_mut().zip(&b.ir_edges[..i.ir_count]) {
        *to = IrEdge { t_us: e.tick / (TICKS_PER_MS / 1000), receiver: e.receiver as u8, level: e.level as u8 };
    }
    i
}

/// `@pose`, `@phase` and `@map` lines for the evaluation, and the events.
fn report(ap: &mut Ap, line: &mut String, ms: u64) {
    const PHASES: [&str; 13] = [
        "survey",
        "undock",
        "wall_follow",
        "coverage",
        "explore",
        "return",
        "dock",
        "charge",
        "lifted",
        "relocalize",
        "fault",
        "done",
        "paused",
    ];
    while let Some((what, v)) = ap.poll_event() {
        let p = ap.report_pose();
        if PHASES.contains(&what) {
            eprintln!("@phase {what}");
        } else if what != "select" {
            eprintln!("ev t={:.1} {what} {v:.3} at {:.2},{:.2} volts={:.2}", ms as f32 / 1000.0, p.x, p.y, ap.volts);
        }
    }
    if ap.state == sweep_core::nav::State::Idle {
        return;
    }
    if ms % 500 == 0 {
        let p = ap.report_pose();
        eprintln!("@pose {:.3} {:.3} {:.4}", p.x, p.y, p.th);
    }
    if ms % 20_000 == 0 || (ap.state == sweep_core::nav::State::Docked && ms % 5000 == 0) {
        map_line(ap, line);
        eprintln!("{line}");
    }
}

/// The grid resampled into the reporting frame.
fn map_line(ap: &Ap, line: &mut String) {
    let m = &ap.map;
    let (i0, j0, i1, j1) = m.bounds();
    let (mut x0, mut y0, mut x1, mut y1) = (f32::MAX, f32::MAX, f32::MIN, f32::MIN);
    for (i, j) in [(i0, j0), (i1, j0), (i0, j1), (i1, j1)] {
        let c = map::centre(map::idx(i, j));
        let (x, y) = ap.start.inverse(c.0, c.1);
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
    }
    let r = map::RES;
    let (w, h) = (((x1 - x0) / r) as usize + 1, ((y1 - y0) / r) as usize + 1);
    line.clear();
    let _ = write!(line, "@map {w} {h} {r} {x0:.3} {y0:.3} ");
    for j in 0..h {
        for i in 0..w {
            let (x, y) = ap.start.apply(x0 + (i as f32 + 0.5) * r, y0 + (j as f32 + 0.5) * r);
            let c = map::cell_at(x, y);
            line.push(if m.occupied(c) {
                '#'
            } else if m.lo[c] < -3 {
                '.'
            } else {
                '?'
            });
        }
    }
}

/// # Safety
/// `config` points to a valid configuration.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_create(config: *const v2::Config) -> *mut c_void {
    let config = unsafe { &*config };
    if config.flags & v2::LINK == 0 {
        eprintln!("sweep needs the processor link: create the session with \"strict\":true or \"link\":{{}}");
        return std::ptr::null_mut();
    }
    let half = match config.role {
        MCU => Half::Mcu(Box::new(Mcu::new(body(config)))),
        NAVIGATION => {
            // SAFETY: Ap is valid when zeroed (plain values, and enums whose
            // first variant is zero); init() then sets it up. It is too large
            // to build on the stack.
            let mut ap = unsafe {
                let p = alloc_zeroed(Layout::new::<Ap>()).cast::<Ap>();
                assert!(!p.is_null());
                Box::from_raw(p)
            };
            ap.init(body(config));
            Half::Ap(ap, String::with_capacity(1 << 19))
        }
        _ => return std::ptr::null_mut(),
    };
    Box::into_raw(Box::new(Ctx { half, sender: link::Sender::default() })).cast()
}

/// # Safety
/// `ctx` comes from create; the pointers are valid for this call.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_step(
    ctx: *mut c_void,
    input: *const v2::Input,
    output: *mut v2::Output,
) -> i32 {
    let (ctx, input, out) = unsafe { (&mut *ctx.cast::<Ctx>(), &*input, &mut *output) };
    let t_us = input.sensors.tick / (TICKS_PER_MS / 1000);
    let tx: Option<Frame> = match &mut ctx.half {
        Half::Ap(ap, line) => {
            for frame in link::received(input) {
                ap.receive(t_us, frame.payload());
            }
            let s = &input.sensors;
            let mut rays = [Ray::default(); 8];
            let count = (s.ray_count as usize).min(rays.len());
            for (to, from) in rays.iter_mut().zip(&s.rays[..count]) {
                *to = Ray { metres: from.metres as f32, angle: from.angle as f32 };
            }
            let o = ap.step(t_us, &rays[..count]);
            out.outputs.scanner = o.scanner as f64;
            report(ap, line, t_us / 1000);
            o.tx
        }
        Half::Mcu(mcu) => {
            if input.flags & v2::BOARD == 0 {
                return 1;
            }
            for frame in link::received(input) {
                mcu.receive(t_us, frame.payload());
            }
            let o = mcu.step(&mcu_input(input));
            out.result.flags = DUTY;
            out.result.duty = o.duty.map(f64::from);
            out.outputs.main_brush = o.main_brush as f64;
            out.outputs.side_brush = o.side_brush as f64;
            out.outputs.fan = o.fan as f64;
            if o.charge_a > 0.0 {
                out.outputs.flags = 1;
                out.outputs.charge_current_a = o.charge_a as f64;
            }
            out.outputs.led[0] = o.led as f64;
            o.tx
        }
    };
    if let Some(frame) = tx {
        // A full wire drops the message; the next one carries the same state.
        ctx.sender.send(input, out, frame.bytes());
    }
    0
}

/// # Safety
/// `ctx` comes from create and is not used again.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        drop(unsafe { Box::from_raw(ctx.cast::<Ctx>()) });
    }
}
