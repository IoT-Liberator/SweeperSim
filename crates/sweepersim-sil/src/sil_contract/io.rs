//! Board I/O extension of the software-in-the-loop contract, version 1.
//!
//! Optional. A library opts in by exporting [`SYMBOL`] in addition to the
//! three v1 functions; the host then calls it instead of
//! `s50_sil_v1_step`. Libraries without it are driven exactly as before.
//! `Board` carries what the S50 microcontroller has at its pins and
//! `Outputs` what it drives, through the same electrical models as the
//! emulated board. No world truth is in either.
//!
//! ```c
//! int32_t s50_sil_io_v1_step(void *ctx, const Sensors *sensors, const Board *board,
//!                            const Actuation *request, const Outputs *requested,
//!                            Actuation *result, Outputs *outputs);
//! ```
use core::mem::size_of;

pub const ABI: u32 = 1;
pub const SYMBOL: &[u8] = b"s50_sil_io_v1_step\0";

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

/// `Board::flags` of a robot without the S50's microcontroller board (a
/// direct-AP robot): what its description does not provide. The values behind
/// a set bit are 0 (`ir_levels` stays 7, idle) and mean nothing. No battery
/// is a clear `BATTERY` bit. An S50 session never sets these.
pub const NO_CLIFF_ADC: u32 = 1 << 16;
pub const NO_WALL_ADC: u32 = 1 << 17;
pub const NO_DOCK_IR: u32 = 1 << 18;
pub const NO_CURRENTS: u32 = 1 << 19;
pub const NO_FAN_TACH: u32 = 1 << 20;
pub const NO_BIN_SWITCH: u32 = 1 << 21;
pub const NO_CAP_SWITCH: u32 = 1 << 22;
/// The `scanner` output is ignored; the scanner turns at its described rate.
pub const NO_SCANNER_MOTOR: u32 = 1 << 23;

/// `Outputs::flags`.
pub const CHARGE_ENABLE: u32 = 1;

/// Demodulated dock infrared changing level on one receiver pin.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct IrEdge {
    /// 72 MHz board ticks, the clock of `Sensors::tick`.
    pub tick: u64,
    /// 0 front left, 1 top, 2 front right.
    pub receiver: u32,
    /// Pin level after the edge: 0 while the carrier is received.
    pub level: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Board {
    pub abi: u32,
    pub size: u32,
    pub tick: u64,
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
    pub edge_count: u32,
    pub ir_edges: [IrEdge; 8],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Outputs {
    pub abi: u32,
    pub size: u32,
    pub flags: u32,
    pub reserved: u32,
    /// Signed duty; negative reverses the brush.
    pub main_brush: f64,
    pub side_brush: f64,
    pub fan: f64,
    /// Scanner motor duty 0..1. Taken from the application processor slot.
    pub scanner: f64,
    /// Charger current set point in amperes, with `CHARGE_ENABLE`.
    pub charge_current_a: f64,
    /// Panel LED duties 0..1.
    pub led: [f64; 4],
}

impl Default for Outputs {
    fn default() -> Self {
        Self {
            abi: ABI,
            size: size_of::<Self>() as u32,
            flags: 0,
            reserved: 0,
            main_brush: 0.0,
            side_brush: 0.0,
            fan: 0.0,
            scanner: 0.0,
            charge_current_a: 0.0,
            led: [0.0; 4],
        }
    }
}

impl Outputs {
    pub fn valid(&self) -> bool {
        let unit = |v: &f64| (0.0..=1.0).contains(v);
        self.abi == ABI
            && self.size as usize == size_of::<Self>()
            && self.flags & !CHARGE_ENABLE == 0
            && self.reserved == 0
            && self.main_brush.abs() <= 1.0
            && self.side_brush.abs() <= 1.0
            && unit(&self.fan)
            && unit(&self.scanner)
            && (0.0..=8.0).contains(&self.charge_current_a)
            && self.led.iter().all(unit)
    }
}

const _: () =
    assert!(size_of::<IrEdge>() == 16 && size_of::<Board>() == 240 && size_of::<Outputs>() == 88);
