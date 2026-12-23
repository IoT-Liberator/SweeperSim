//! The sensor view of the S50 board: what stands at the microcontroller's
//! pins, read from the peripheral block that both the software-in-the-loop
//! board model and the emulated board drive. Nothing here is world truth.
use sweepersim_sil::io::{self, Board};
use s50_stm32::Mcu;

/// Floor receivers in the order left front, right front, left side, right side.
const CLIFF_PINS: [(u32, u32); 4] = [(2, 5), (0, 4), (2, 4), (0, 7)];

/// Switch states, which their owner holds.
#[derive(Clone, Copy, Default)]
pub(crate) struct Switched {
    pub bin_removed: bool,
    pub cap: bool,
    pub wheel_drop: [bool; 2],
}

pub(crate) fn view(
    mcu: &Mcu,
    tick: u64,
    power: Option<&crate::dock::Board>,
    wall: Option<u16>,
    switched: Switched,
    wheel_current_a: [f64; 2],
    fan_tach_hz: u32,
) -> Board {
    let adc = |(port, pin): (u32, u32)| mcu.sys().p.gpio.borrow().analog_pin_value(port as _, pin as _).unwrap_or(0);
    let mut view = Board {
        abi: io::ABI,
        size: std::mem::size_of::<Board>() as u32,
        tick,
        ir_levels: 7,
        cliff_adc: CLIFF_PINS.map(adc),
        wall_adc: wall.unwrap_or(0),
        wheel_current_a,
        fan_tach_hz,
        ..Board::default()
    };
    let set = |flag: u32, on: bool| if on { flag } else { 0 };
    view.flags = set(io::BIN_REMOVED, switched.bin_removed)
        | set(io::CAP_PRESSED, switched.cap)
        | set(io::WHEEL_DROP_LEFT, switched.wheel_drop[0])
        | set(io::WHEEL_DROP_RIGHT, switched.wheel_drop[1]);
    let Some(board) = power else { return view };
    let battery = &board.battery;
    let c = &battery.cfg;
    let [port, pin] = c.contact;
    let [gate_port, gate_pin] = c.gate;
    let present = mcu.gpio_read_input(port as _, pin as _);
    view.flags |= io::BATTERY
        | set(io::DOCK_PRESENT, present)
        | set(io::DOCK_PILOT, board.pilot_active)
        | set(io::CHARGE_GATE, mcu.gpio_read_output(gate_port as _, gate_pin as _))
        | set(io::CHARGING, battery.cell_a > 0.0)
        | set(io::BATTERY_CUT, battery.cut);
    view.ir_levels = board
        .ir
        .pins()
        .iter()
        .enumerate()
        .fold(0, |mask, (i, &[port, pin])| mask | (u32::from(mcu.gpio_read_input(port as _, pin as _)) << i));
    let analog = |[port, pin]: [u32; 2]| adc((port, pin));
    view.battery_adc = [analog(c.voltage_pin), analog(c.current_pin), analog(c.temperature_pin)];
    view.battery_v = battery.terminal_v;
    view.battery_a = battery.cell_a;
    view.battery_c = battery.temp_c;
    view.battery_soc = battery.soc;
    // The detector sees the station's pilot before the power path closes.
    view.adapter_v = if board.seated { battery.detector_v.unwrap_or(battery.input_v) } else { 0.0 };
    view.adapter_a = battery.input_a;
    view
}
