// SPDX-License-Identifier: Apache-2.0
//! What the native runner reads at a robot's pins in one step and what drives
//! them: the measurements of the engine and the S50 board's view of them.

/// The measurements at the start of a step.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sensors {
    pub tick: u64,
    pub pulses: [u64; 2],
    /// Rim speeds, m/s.
    pub wheels: [f64; 2],
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    pub raw_gyro: [i16; 3],
    pub raw_accel: [i16; 3],
    pub bumper: u32,
    pub cliff: u32,
    pub keys: u32,
    /// The turret cap switch, 1 while pressed.
    pub cap: u32,
}

/// `Board::flags`.
pub const BATTERY: u32 = 1;
pub const DOCK_PRESENT: u32 = 2;
pub const DOCK_PILOT: u32 = 4;
pub const CHARGE_GATE: u32 = 8;
pub const CHARGING: u32 = 16;
pub const BATTERY_CUT: u32 = 32;
pub const BIN_REMOVED: u32 = 64;
pub const CAP_PRESSED: u32 = 128;
pub const WHEEL_DROP_LEFT: u32 = 256;
pub const WHEEL_DROP_RIGHT: u32 = 512;

/// `Outputs::flags`.
pub const CHARGE_ENABLE: u32 = 1;

/// Demodulated dock infrared changing level on one receiver pin.
#[derive(Clone, Copy, Debug, Default)]
pub struct IrEdge {
    /// 72 MHz board ticks, the clock of `Sensors::tick`.
    pub tick: u64,
    /// 0 front left, 1 top, 2 front right.
    pub receiver: u32,
    /// Pin level after the edge: 0 while the carrier is received.
    pub level: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Board {
    pub flags: u32,
    /// Bit i is the present level of receiver pin i; 1 is idle.
    pub ir_levels: u32,
    /// Floor receivers in the order left front, right front, left side,
    /// right side: 12-bit ADC codes.
    pub cliff_adc: [u16; 4],
    pub wall_adc: u16,
    /// 12-bit ADC codes of pack voltage, current and thermistor.
    pub battery_adc: [u16; 3],
    pub battery_v: f64,
    /// Positive while the cells are charged.
    pub battery_a: f64,
    pub battery_c: f64,
    /// The simulator's own state of charge, 0..1. No pin carries it.
    pub battery_soc: f64,
    pub adapter_v: f64,
    pub adapter_a: f64,
    /// Drive motor winding currents, left and right, signed.
    pub wheel_current_a: [f64; 2],
    pub fan_tach_hz: u32,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Outputs {
    pub flags: u32,
    /// Signed duty; negative reverses the brush.
    pub main_brush: f64,
    pub side_brush: f64,
    pub fan: f64,
    /// Charger current set point in amperes, with `CHARGE_ENABLE`.
    pub charge_current_a: f64,
    /// Panel LED duties 0..1.
    pub led: [f64; 4],
}

/// Floor receivers the board view holds.
pub(crate) const CLIFF_MAX: usize = 4;
