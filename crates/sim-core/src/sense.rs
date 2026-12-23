//! The sensor view of the S50 board: what stands at the microcontroller's
//! pins, read from the peripheral block that both the software-in-the-loop
//! board model and the emulated board drive. Nothing here is world truth.
use crate::sil_contract::io::{self, Board};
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

/// The same view as named values, the form a session publishes. Booleans
/// are 0 or 1; names are prefixed `sense.`.
pub(crate) fn signals(v: &Board, drives: [f64; 3], led: [f64; 4], ir_pulses: [u64; 3]) -> Vec<(&'static str, &'static str, f64)> {
    let flag = |bit| f64::from(u8::from(v.flags & bit != 0));
    let mut out = vec![
        ("sense.bin.removed", "bool", flag(io::BIN_REMOVED)),
        ("sense.cap.pressed", "bool", flag(io::CAP_PRESSED)),
        ("sense.wheel_drop.left", "bool", flag(io::WHEEL_DROP_LEFT)),
        ("sense.wheel_drop.right", "bool", flag(io::WHEEL_DROP_RIGHT)),
        ("sense.cliff.0.adc", "code", f64::from(v.cliff_adc[0])),
        ("sense.cliff.1.adc", "code", f64::from(v.cliff_adc[1])),
        ("sense.cliff.2.adc", "code", f64::from(v.cliff_adc[2])),
        ("sense.cliff.3.adc", "code", f64::from(v.cliff_adc[3])),
        ("sense.wall.adc", "code", f64::from(v.wall_adc)),
        ("sense.wheel.left.current", "A", v.wheel_current_a[0]),
        ("sense.wheel.right.current", "A", v.wheel_current_a[1]),
        ("sense.fan.tach", "Hz", f64::from(v.fan_tach_hz)),
        ("sense.drive.fan", "1", drives[0]),
        ("sense.drive.main_brush", "1", drives[1]),
        ("sense.drive.side_brush", "1", drives[2]),
        ("sense.led.0", "1", led[0]),
        ("sense.led.1", "1", led[1]),
        ("sense.led.2", "1", led[2]),
        ("sense.led.3", "1", led[3]),
    ];
    // A value the robot does not provide is not published.
    for (bit, prefix) in [
        (io::NO_CLIFF_ADC, "sense.cliff."),
        (io::NO_WALL_ADC, "sense.wall."),
        (io::NO_CURRENTS, "sense.wheel."),
        (io::NO_FAN_TACH, "sense.fan."),
        (io::NO_BIN_SWITCH, "sense.bin."),
        (io::NO_CAP_SWITCH, "sense.cap."),
    ] {
        if v.flags & bit != 0 {
            out.retain(|(name, ..)| !name.starts_with(prefix) || name.starts_with("sense.wheel_drop."));
        }
    }
    if v.flags & io::BATTERY != 0 {
        out.extend([
            ("sense.dock.present", "bool", flag(io::DOCK_PRESENT)),
            ("sense.dock.pilot", "bool", flag(io::DOCK_PILOT)),
            ("sense.charge.enabled", "bool", flag(io::CHARGE_GATE)),
            ("sense.charge.charging", "bool", flag(io::CHARGING)),
            ("sense.battery.cut", "bool", flag(io::BATTERY_CUT)),
            ("sense.battery.voltage", "V", v.battery_v),
            ("sense.battery.current", "A", v.battery_a),
            ("sense.battery.temperature", "degC", v.battery_c),
            ("sense.battery.soc", "1", v.battery_soc),
            ("sense.battery.voltage.adc", "code", f64::from(v.battery_adc[0])),
            ("sense.battery.current.adc", "code", f64::from(v.battery_adc[1])),
            ("sense.battery.temperature.adc", "code", f64::from(v.battery_adc[2])),
            ("sense.adapter.voltage", "V", v.adapter_v),
            ("sense.adapter.current", "A", v.adapter_a),
            ("sense.dock_ir.left.level", "bool", f64::from(v.ir_levels & 1)),
            ("sense.dock_ir.top.level", "bool", f64::from((v.ir_levels >> 1) & 1)),
            ("sense.dock_ir.right.level", "bool", f64::from((v.ir_levels >> 2) & 1)),
            ("sense.dock_ir.left.pulses", "count", ir_pulses[0] as f64),
            ("sense.dock_ir.top.pulses", "count", ir_pulses[1] as f64),
            ("sense.dock_ir.right.pulses", "count", ir_pulses[2] as f64),
        ]);
    }
    out
}
