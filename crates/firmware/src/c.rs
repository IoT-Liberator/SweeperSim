// SPDX-License-Identifier: Apache-2.0
//! The types of `include/sweepersim_firmware.h`, the same field by field. The
//! header says what each one means. The simulator uses these; firmware written
//! in Rust normally does not need them.

use core::ffi::{c_char, c_void};

/// `SWEEPERSIM_FIRMWARE_VERSION`.
pub const VERSION: u32 = 1;
/// `SWEEPERSIM_ERROR_BYTES`: room for an error sentence and its closing zero.
pub const ERROR_BYTES: usize = 256;
/// `SWEEPERSIM_TIMED`, a bit of [`Signal::flags`].
pub const TIMED: u32 = 1;

/// Where the fields of one structure are, to compare with its C declaration.
#[doc(hidden)]
pub struct Layout {
    pub c_name: &'static str,
    pub size: usize,
    /// Name, offset and size of every field.
    pub fields: &'static [(&'static str, usize, usize)],
}

// How these grow: a new field is added at the end of a structure that begins
// with `size`; the others never change. The Rust accessor of a new field asks
// `size` first and returns `Option`, for a simulator from before the field.

structs! {
    "SweeperSimFigure" Figure {
        name: *const c_char,
        unit: *const c_char,
        value: f64,
    }

    "SweeperSimSignal" Signal {
        size: u32,
        flags: u32,
        name: *const c_char,
        unit: *const c_char,
        min: f64,
        max: f64,
        scale: f64,
        offset: f64,
        pose: [f64; 6],
    }

    "SweeperSimRobot" Robot {
        size: u32,
        storage_bytes: u32,
        name: *const c_char,
        board: *const c_char,
        processor: *const c_char,
        step_ns: u64,
        seed: u64,
        figure_count: u32,
        input_count: u32,
        output_count: u32,
        port_count: u32,
        figures: *const Figure,
        inputs: *const *const Signal,
        outputs: *const *const Signal,
        ports: *const *const c_char,
        storage: *mut u8,
    }

    /// One lidar measurement. The header has the formula from it to the point
    /// that was hit.
    "SweeperSimRay" Ray {
        /// Simulated time of the measurement.
        time_ns: u64,
        /// 0 to `lidar.rays_per_turn` - 1, clockwise.
        bin: u32,
        /// 0; a robot with several scanners counts them.
        scanner: u32,
        /// Distance from the lens; 0: nothing in range came back.
        metres: f64,
        /// Direction of the beam in radians, counterclockwise from straight
        /// ahead, so it falls as `bin` grows; not wrapped.
        angle: f64,
    }

    /// A timed input took a new value.
    "SweeperSimChange" Change {
        /// Simulated time of the change.
        time_ns: u64,
        /// Index in the robot's list of inputs.
        input: u32,
        reserved: u32,
        /// The new value.
        value: f64,
    }

    "SweeperSimReceived" Received {
        bytes: *const u8,
        count: u32,
        reserved: u32,
    }

    "SweeperSimSend" Send {
        bytes: *mut u8,
        capacity: u32,
        count: u32,
    }

    "SweeperSimStepInput" StepInput {
        size: u32,
        ray_count: u32,
        change_count: u32,
        reserved: u32,
        time_ns: u64,
        values: *const f64,
        rays: *const Ray,
        changes: *const Change,
        received: *const Received,
    }

    "SweeperSimStepOutput" StepOutput {
        size: u32,
        reserved: u32,
        values: *mut f64,
        send: *mut Send,
    }

    "SweeperSimFirmware" Firmware {
        size: u32,
        version: u32,
        name: *const c_char,
        boards: *const c_char,
        processors: *const c_char,
        start: Option<unsafe extern "C" fn(*const Robot, *mut [u8; ERROR_BYTES]) -> *mut c_void>,
        step: Option<
            unsafe extern "C" fn(*mut c_void, *const StepInput, *mut StepOutput, *mut [u8; ERROR_BYTES]) -> i32,
        >,
        stop: Option<unsafe extern "C" fn(*mut c_void)>,
    }
}

// SAFETY: a library's description of itself is never written to.
unsafe impl Sync for Firmware {}
