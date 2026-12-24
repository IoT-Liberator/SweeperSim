// SPDX-License-Identifier: Apache-2.0
//! What goes in and out of the two halves, besides the link.
use crate::proto::Frame;

#[derive(Clone, Copy, Default)]
pub struct Ray {
    pub metres: f32,
    /// Radians from straight ahead, counterclockwise.
    pub angle: f32,
    /// Where the lens was, x and y in the body frame.
    pub lens: (f32, f32),
}

/// An edge of a dock infrared receiver.
#[derive(Clone, Copy, Default)]
pub struct IrEdge {
    pub t_us: u64,
    pub receiver: u8,
    pub level: u8,
}

/// One millisecond of what the motor controller's pins see.
#[derive(Clone, Copy, Default)]
pub struct McuInput {
    /// Monotonic time from the platform, microseconds.
    pub t_us: u64,
    pub dt: f32,
    /// Cumulative encoder pulses, unsigned: they do not tell direction.
    pub pulses: [u64; 2],
    pub accel: [f32; 3],
    /// Yaw rate, rad/s, counterclockwise.
    pub gyro_z: f32,
    pub bumper: u32,
    pub cliff: u32,
    pub keys: u32,
    pub cap_pressed: bool,
    pub dock_present: bool,
    pub charging: bool,
    pub bin_removed: bool,
    pub wheel_drop: [bool; 2],
    /// The pack's voltage, V; 0 where the robot does not measure it.
    pub battery_volts: f32,
    /// Motor currents, A; `None` where the robot does not measure them.
    pub wheel_current: Option<[f32; 2]>,
    pub ir: [IrEdge; 8],
    pub ir_count: usize,
}

#[derive(Clone, Copy, Default)]
pub struct McuOutput {
    pub duty: [f32; 2],
    pub main_brush: f32,
    pub side_brush: f32,
    pub fan: f32,
    /// Ampere; 0 keeps the charge gate open.
    pub charge_a: f32,
    pub led: f32,
    /// Bytes to send to the navigation half, if any this millisecond.
    pub tx: Option<Frame>,
}

#[derive(Clone, Copy, Default)]
pub struct ApOutput {
    /// Lidar motor, 0..1.
    pub scanner: f32,
    /// Bytes to send to the motor controller, if any this millisecond.
    pub tx: Option<Frame>,
}
