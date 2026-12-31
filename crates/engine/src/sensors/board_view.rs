// SPDX-License-Identifier: Apache-2.0
//! The sensor view of the board: what stands at its inputs. Nothing here is
//! world truth.
use crate::dock::Charging;
use crate::pins::{self as io, Board};

/// Switch states, which their owner holds.
#[derive(Clone, Copy, Default)]
pub(crate) struct Switched {
    pub bin_removed: bool,
    pub cap: bool,
    pub wheel_drop: [bool; 2],
}

/// The charging side and what the board's inputs show of it.
pub(crate) struct ChargingSide<'a> {
    pub charging: &'a Charging,
    pub contact: bool,
    pub supply_on: bool,
    pub ir_levels: [bool; 3],
    /// Voltage, current and temperature readings of the pack.
    pub pack: [u16; 3],
}

/// Everything the view is made of.
pub(crate) struct Readings<'a> {
    pub cliff_adc: [u16; 4],
    pub wall_adc: u16,
    pub wheel_current_a: [f64; 2],
    pub fan_tach_hz: u32,
    pub switched: Switched,
    pub charging_side: Option<ChargingSide<'a>>,
}

pub(crate) fn view(r: Readings) -> Board {
    let mut view = Board {
        ir_levels: 7,
        cliff_adc: r.cliff_adc,
        wall_adc: r.wall_adc,
        wheel_current_a: r.wheel_current_a,
        fan_tach_hz: r.fan_tach_hz,
        ..Board::default()
    };
    let set = |flag: u32, on: bool| if on { flag } else { 0 };
    view.flags = set(io::BIN_REMOVED, r.switched.bin_removed)
        | set(io::CAP_PRESSED, r.switched.cap)
        | set(io::WHEEL_DROP_LEFT, r.switched.wheel_drop[0])
        | set(io::WHEEL_DROP_RIGHT, r.switched.wheel_drop[1]);
    let Some(side) = r.charging_side else {
        return view;
    };
    let charging = side.charging;
    let battery = &charging.battery;
    view.flags |= io::BATTERY
        | set(io::DOCK_PRESENT, side.contact)
        | set(io::DOCK_PILOT, charging.pilot_active)
        | set(io::CHARGE_GATE, side.supply_on)
        | set(io::CHARGING, battery.cell_a > 0.0)
        | set(io::BATTERY_CUT, battery.cut);
    view.ir_levels = side
        .ir_levels
        .iter()
        .enumerate()
        .fold(0, |mask, (i, &high)| mask | (u32::from(high) << i));
    view.battery_adc = side.pack;
    view.battery_v = battery.terminal_v;
    view.battery_a = battery.cell_a;
    view.battery_c = battery.temp_c;
    view.battery_soc = battery.soc;
    // The detector sees the station's pilot before the power path closes.
    view.adapter_v = if charging.seated {
        battery.detector_v.unwrap_or(battery.input_v)
    } else {
        0.0
    };
    view.adapter_a = battery.input_a;
    view
}
