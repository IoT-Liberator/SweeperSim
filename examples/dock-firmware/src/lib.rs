//! Find the charging station by its infrared, cleaning on the way, seat on it
//! and charge: a complete library for both processor slots of the S50, using the board I/O
//! extension (`s50_sil_io_v1_step`, see `sil.h`). It steers only by what the
//! pins carry. Build it as a `cdylib`; it has no dependencies.
//!
//! The station sends one code per 40 ms slot: 129 and 130 are its inner left
//! and right beams, 132 and 136 the outer ones. A bit is a low pulse on the
//! receiver pin, about 1 ms for 0 and 2.5 ms for 1, most significant first.

#![allow(dead_code)] // the structs mirror the whole ABI

use std::ffi::c_void;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Ray {
    tick: u64,
    bin: u32,
    reserved: u32,
    metres: f64,
    angle: f64,
}

#[repr(C)]
pub struct Sensors {
    abi: u32,
    size: u32,
    tick: u64,
    dt: f64,
    pulses: [u64; 2],
    wheels: [f64; 2],
    accel: [f64; 3],
    gyro: [f64; 3],
    raw_gyro: [i16; 3],
    raw_accel: [i16; 3],
    bumper: u32,
    cliff: u32,
    keys: u32,
    lds_bumper: u32,
    ray_count: u32,
    reserved: u32,
    rays: [Ray; 8],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct IrEdge {
    tick: u64,
    receiver: u32,
    level: u32,
}

#[repr(C)]
pub struct Board {
    abi: u32,
    size: u32,
    tick: u64,
    flags: u32,
    ir_levels: u32,
    cliff_adc: [u16; 4],
    wall_adc: u16,
    battery_adc: [u16; 3],
    battery_v: f64,
    battery_a: f64,
    battery_c: f64,
    battery_soc: f64,
    adapter_v: f64,
    adapter_a: f64,
    wheel_current_a: [f64; 2],
    fan_tach_hz: u32,
    edge_count: u32,
    ir_edges: [IrEdge; 8],
}

#[repr(C)]
pub struct Actuation {
    abi: u32,
    size: u32,
    flags: u32,
    reserved: u32,
    duty: [f64; 2],
    linear: f64,
    angular: f64,
}

#[repr(C)]
pub struct Outputs {
    abi: u32,
    size: u32,
    flags: u32,
    reserved: u32,
    main_brush: f64,
    side_brush: f64,
    fan: f64,
    scanner: f64,
    charge_current_a: f64,
    led: [f64; 4],
}

const DOCK_PRESENT: u32 = 2;
const DOCK_PILOT: u32 = 4;
const CHARGING: u32 = 16;
const CHARGE_ENABLE: u32 = 1;
const DUTY: u32 = 1;
const VELOCITY: u32 = 2;
const MS: u64 = 72_000;
/// Charger current set point, A.
const CHARGE_A: f64 = 1.5;
/// Duty of the fan, main brush and side brush on the way to the station.
const CLEANING: (f64, f64, f64) = (0.4567, 0.6123, -0.3456);
/// Distance between the drive wheels, m.
const TRACK: f64 = 0.239;

#[derive(Default, Clone, Copy)]
struct Receiver {
    fell: u64,
    bits: u32,
    count: u32,
    /// Tick when each of the codes 129, 130, 132, 136 last arrived.
    heard: [Option<u64>; 4],
}

impl Receiver {
    fn edge(&mut self, tick: u64, level: u32) {
        if level == 0 {
            // A new frame starts after the gap between slots.
            if tick.saturating_sub(self.fell) > 6 * MS {
                (self.bits, self.count) = (0, 0);
            }
            self.fell = tick;
            return;
        }
        let one = tick.saturating_sub(self.fell) > 7 * MS / 4;
        self.bits = (self.bits << 1 | u32::from(one)) & 0xff;
        self.count += 1;
        if self.count == 8 {
            if let Some(i) = [129, 130, 132, 136].iter().position(|&c| c == self.bits) {
                self.heard[i] = Some(tick);
            }
        }
    }
}

struct Controller {
    role: u32,
    receivers: [Receiver; 3],
    reverse_until: u64,
    /// Accumulated wheel speed error, m.
    integral: [f64; 2],
    reported: Option<bool>,
}

impl Controller {
    /// The application processor's job: where to go.
    fn navigate(&mut self, s: &Sensors, board: &Board, out: &mut Actuation) {
        out.flags = VELOCITY;
        for edge in &board.ir_edges[..(board.edge_count as usize).min(8)] {
            if let Some(receiver) = self.receivers.get_mut(edge.receiver as usize) {
                receiver.edge(edge.tick, edge.level);
            }
        }
        // Seated: the station puts its pilot, then its supply, on the pads.
        if board.flags & (DOCK_PRESENT | DOCK_PILOT) != 0 {
            return;
        }
        if s.bumper != 0 {
            // Met something without contact: back off and come again.
            self.reverse_until = s.tick + 1500 * MS;
        }
        if s.tick < self.reverse_until {
            out.linear = -0.08;
            return;
        }
        let heard = |i: usize| {
            self.receivers
                .iter()
                .filter(|r| r.heard[i].is_some_and(|t| s.tick - t < 400 * MS))
                .count() as f64
        };
        let [left, right, far_left, far_right] = [heard(0), heard(1), heard(2), heard(3)];
        if left + right > 0.0 {
            // More of the left beam: the station's axis is to our right.
            out.linear = 0.04;
            out.angular = -0.15 * (left - right);
        } else if far_left + far_right > 0.0 {
            out.linear = 0.06;
            out.angular = if far_left > far_right { -0.6 } else { 0.6 };
        } else {
            out.angular = 0.5; // look around
        }
    }

    /// The microcontroller's job: wheels and charger.
    fn drive(
        &mut self,
        s: &Sensors,
        board: &Board,
        request: &Actuation,
        out: &mut Actuation,
        pins: &mut Outputs,
    ) {
        out.flags = DUTY;
        let docked = board.flags & (DOCK_PRESENT | DOCK_PILOT) != 0;
        if docked {
            pins.flags = CHARGE_ENABLE;
            pins.charge_current_a = CHARGE_A;
        } else {
            (pins.fan, pins.main_brush, pins.side_brush) = CLEANING;
        }
        if !docked && request.flags & VELOCITY != 0 {
            let half = TRACK / 2.0;
            let target = [
                request.linear - request.angular * half,
                request.linear + request.angular * half,
            ];
            for i in 0..2 {
                // Feed forward with a PI correction: at these low speeds the
                // feed forward alone does not overcome the gear friction.
                let error = target[i] - s.wheels[i];
                self.integral[i] = (self.integral[i] + error * s.dt).clamp(-0.08, 0.08);
                out.duty[i] =
                    (target[i] / 0.4 + 2.0 * error + 8.0 * self.integral[i]).clamp(-1.0, 1.0);
            }
        }
        let charging = board.flags & CHARGING != 0;
        pins.led[0] = if charging { 0.5 } else { 0.0 };
        if self.reported != Some(charging) || s.tick % (5000 * MS) == 0 {
            self.reported = Some(charging);
            eprintln!(
                "@phase {}\ncharging={} soc={:.4} battery={:.2} V {:.3} A",
                if charging { "charge" } else { "dock" },
                charging,
                board.battery_soc,
                board.battery_v,
                board.battery_a
            );
        }
    }
}

#[no_mangle]
pub extern "C" fn s50_sil_v1_create(abi: u32, role: u32) -> *mut c_void {
    if abi != 1 || !(role == 1 || role == 2) {
        return std::ptr::null_mut();
    }
    let controller = Controller {
        role,
        receivers: [Receiver::default(); 3],
        reverse_until: 0,
        integral: [0.0; 2],
        reported: None,
    };
    Box::into_raw(Box::new(controller)).cast()
}

/// The v1 call of a host without the extension: there is nothing to steer by,
/// so stand still.
///
/// # Safety
/// The host passes valid pointers.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(
    _: *mut c_void,
    _: *const Sensors,
    _: *const Actuation,
    _: *mut Actuation,
) -> i32 {
    0
}

/// # Safety
/// `ctx` comes from create; the pointers are valid for this call.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_io_v1_step(
    ctx: *mut c_void,
    sensors: *const Sensors,
    board: *const Board,
    request: *const Actuation,
    _requested: *const Outputs,
    result: *mut Actuation,
    outputs: *mut Outputs,
) -> i32 {
    let (controller, s, board) = unsafe { (&mut *ctx.cast::<Controller>(), &*sensors, &*board) };
    let (request, result, outputs) = unsafe { (&*request, &mut *result, &mut *outputs) };
    if board.abi != 1 || board.size as usize != std::mem::size_of::<Board>() {
        return 1;
    }
    if controller.role == 2 {
        controller.navigate(s, board, result);
    } else {
        controller.drive(s, board, request, result, outputs);
    }
    0
}

/// # Safety
/// `ctx` comes from create and is not used again.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        drop(unsafe { Box::from_raw(ctx.cast::<Controller>()) });
    }
}
