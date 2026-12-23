// SPDX-License-Identifier: Apache-2.0
//! Example firmware for the native (software-in-the-loop) run mode.
//!
//! In native mode the simulator runs no emulated processor. It loads one
//! host library per processor slot and calls it once per control tick
//! (1 ms of virtual time) with the sensor readings of the previous tick.
//! This crate implements both slots of the Roborock S50 model:
//!
//! * role 2, navigation (the application processor's job): decides where to
//!   go and asks for a body velocity. See [`navigation`].
//! * role 1, MCU: turns that velocity request into the two wheel duties that
//!   drive the motors, with a small speed controller per wheel. See [`mcu`].
//!
//! Each tick the runtime calls navigation first, then passes its result to
//! the MCU; only the MCU's duty reaches the motors. Both see the same sensor
//! batch: encoder pulses and wheel speeds, IMU, bumper and cliff bits, panel
//! keys and the lidar rays acquired during the tick. No map, pose or other
//! ground truth is passed in.
//!
//! The interface is `s50_sil_v1` (see `crates/sweepersim-sil/include/sil.h` for the
//! authoritative description). Rules a library must follow:
//!
//! * export `s50_sil_v1_create`, `s50_sil_v1_step` and `s50_sil_v1_destroy`
//!   with C linkage;
//! * keep all state in the context returned by create (the same library may
//!   be loaded for several slots and several sessions in one process);
//! * be deterministic: use only the inputs, the tick counter as the clock,
//!   and no wall time, threads or unseeded randomness, so that two runs with
//!   the same inputs give the same outputs;
//! * never unwind across the boundary and never write to stdout.
//!
//! Build: `cargo build --release -p native-firmware-example`, then run it
//! headless with `sweepersim run --mcu-library L --navigation-library L ...`
//! where `L` is the built `libnative_firmware_example.dylib` (both slots may
//! name the same file).

pub mod mcu;
pub mod navigation;

use std::ffi::c_void;
use std::panic::{catch_unwind, AssertUnwindSafe};

/// One lidar measurement acquired during the tick.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Ray {
    /// Board tick (72 MHz) at which the sample was taken.
    pub tick: u64,
    /// Bearing slot 0..359 of the turret.
    pub bin: u32,
    pub reserved: u32,
    /// Range from the optical centre, 0 when nothing returned light.
    pub metres: f64,
    /// Direction relative to the robot heading, radians, counterclockwise
    /// positive: 0 is straight ahead, -pi/2 is to the right.
    pub angle: f64,
}

/// Sensor batch, read-only for the duration of one step.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Sensors {
    pub abi: u32,
    pub size: u32,
    /// Board ticks (72 MHz) at the start of this control tick.
    pub tick: u64,
    /// Control period in seconds.
    pub dt: f64,
    /// Cumulative encoder pulses, left and right.
    pub pulses: [u64; 2],
    /// Measured rim speed, m/s, left and right.
    pub wheels: [f64; 2],
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    pub raw_gyro: [i16; 3],
    pub raw_accel: [i16; 3],
    /// Bit 0 left, bit 1 right half of the front bumper.
    pub bumper: u32,
    /// One bit per floor sensor, in model order.
    pub cliff: u32,
    /// Panel keys: bit 0 Start/Clean, bit 1 Dock, bit 2 Spot.
    pub keys: u32,
    pub lds_bumper: u32,
    pub ray_count: u32,
    pub reserved: u32,
    pub rays: [Ray; 8],
}

impl Sensors {
    pub fn rays(&self) -> &[Ray] {
        &self.rays[..(self.ray_count as usize).min(self.rays.len())]
    }
}

pub const DUTY_VALID: u32 = 1;
pub const VELOCITY_VALID: u32 = 2;

/// A setpoint. The runtime fills `abi` and `size`; leave them as they are.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Actuation {
    pub abi: u32,
    pub size: u32,
    pub flags: u32,
    pub reserved: u32,
    /// Left and right wheel duty, -1..1, valid with [`DUTY_VALID`].
    pub duty: [f64; 2],
    /// Body velocity, m/s and rad/s, valid with [`VELOCITY_VALID`].
    pub linear: f64,
    pub angular: f64,
}

pub const ROLE_MCU: u32 = 1;
pub const ROLE_NAVIGATION: u32 = 2;

enum Context {
    Mcu(mcu::Mcu),
    Navigation(navigation::Navigation),
}

/// Create one slot instance. Returns null for an unknown ABI or role.
#[no_mangle]
pub extern "C" fn s50_sil_v1_create(abi: u32, role: u32) -> *mut c_void {
    catch_unwind(|| {
        if abi != 1 {
            return std::ptr::null_mut();
        }
        let context = match role {
            ROLE_MCU => Context::Mcu(mcu::Mcu::default()),
            ROLE_NAVIGATION => Context::Navigation(navigation::Navigation::default()),
            _ => return std::ptr::null_mut(),
        };
        Box::into_raw(Box::new(context)).cast::<c_void>()
    })
    .unwrap_or(std::ptr::null_mut())
}

/// Advance one control tick. Returns 0 on success; any other value stops
/// the simulation with an error.
///
/// # Safety
/// `ctx` comes from [`s50_sil_v1_create`]; the pointers are valid for the
/// duration of the call, as the runtime guarantees.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_step(
    ctx: *mut c_void,
    sensors: *const Sensors,
    request: *const Actuation,
    result: *mut Actuation,
) -> i32 {
    if ctx.is_null() || sensors.is_null() || request.is_null() || result.is_null() {
        return 1;
    }
    let outcome = catch_unwind(AssertUnwindSafe(|| {
        let context = unsafe { &mut *ctx.cast::<Context>() };
        let sensors = unsafe { &*sensors };
        let request = unsafe { &*request };
        let result = unsafe { &mut *result };
        if sensors.abi != 1 || sensors.size as usize != std::mem::size_of::<Sensors>() {
            return 2;
        }
        match context {
            Context::Mcu(mcu) => mcu.step(sensors, request, result),
            Context::Navigation(navigation) => navigation.step(sensors, result),
        }
        0
    }));
    outcome.unwrap_or(3)
}

/// # Safety
/// `ctx` comes from [`s50_sil_v1_create`] and is not used afterwards.
#[no_mangle]
pub unsafe extern "C" fn s50_sil_v1_destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(ctx.cast::<Context>()));
        }));
    }
}
