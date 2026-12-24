// SPDX-License-Identifier: Apache-2.0
//! The S50's power section: the BQ24773 on its I²C bus, the clock that runs
//! from the pack, the sense lines, the analog switch and the dock receivers.

use crate::{
    dock::{self, Dock},
    s50_wiring::{code, pinout::{Pin, Pinout}},
    sensors::battery::{self, ChargeLimits},
    tick,
};
use roxmltree::Node;
use s50_stm32::{
    ext_devices::{bq24773::Charger, I2cDeviceEntry},
    peripherals::rtc::BackupDomain,
    Mcu,
};
use std::{cell::RefCell, rc::Rc};

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PowerCircuit {
    /// Select levels in which the analog switch passes on the pack ID, the
    /// adapter's current and the adapter's voltage.
    pub phases: [[bool; 2]; 3],
    bus: u32,
    address: u8,
    rtc_epoch: u32,
    rtc_hz: u32,
    rtc_marker: u16,
    /// The converter's reference, and what one volt at it stands for.
    adc_v: f64,
    pub(crate) pack_scale_v: f64,
    discharge_a_per_v: f64,
    charge_a_per_v: f64,
    input_scale_v: f64,
    input_scale_a: f64,
}

impl PowerCircuit {
    /// Of a description whose pack has a `battery_feedback`.
    pub(crate) fn parse(model: Node<'_, '_>) -> Result<Self, String> {
        let missing = |name| format!("power_and_battery/{name}: missing or invalid");
        let under = |n, name| battery::child(n, name).ok_or_else(|| missing(name));
        let e = under(under(model, "power_and_battery")?, "battery_feedback")?;
        let integer = |tag: &str| {
            battery::child(e, tag)
                .and_then(|n| n.text())
                .and_then(|s| match s.trim().strip_prefix("0x") {
                    Some(hex) => u32::from_str_radix(hex, 16).ok(),
                    None => s.trim().parse::<u32>().ok(),
                })
                .ok_or_else(|| format!("invalid {tag}"))
        };
        let phase = |tag| {
            let pair = dock::numbers::<2>(e, tag)?;
            if pair.iter().any(|&v| v != 0. && v != 1.) {
                return Err(format!("invalid selector levels in {tag}"));
            }
            Ok(pair.map(|v| v != 0.))
        };
        let figure = |tag| {
            let [value] = dock::numbers::<1>(e, tag)?;
            if value <= 0. {
                return Err(format!("battery_feedback/{tag}: must be positive"));
            }
            Ok::<_, String>(value)
        };
        let circuit = Self {
            adc_v: figure("adc_v")?,
            pack_scale_v: figure("pack_scale_v")?,
            discharge_a_per_v: figure("discharge_a_per_v")?,
            charge_a_per_v: figure("charge_a_per_v")?,
            input_scale_v: figure("input_scale_v")?,
            input_scale_a: figure("input_scale_a")?,
            rtc_marker: integer("rtc_marker")?.try_into().map_err(|_| "invalid rtc_marker")?,
            phases: [phase("id_phase")?, phase("current_phase")?, phase("voltage_phase")?],
            bus: integer("charger_bus")?,
            address: integer("charger_address")?.try_into().map_err(|_| "invalid charger_address")?,
            rtc_epoch: integer("rtc_epoch")?,
            rtc_hz: integer("rtc_hz")?,
        };
        if circuit.phases.iter().enumerate().any(|(i, v)| circuit.phases[..i].contains(v))
            || !matches!(circuit.bus, 1 | 2)
            || circuit.address > 127
            || circuit.rtc_hz == 0
        {
            return Err("battery_feedback: invalid mux, I2C bus, address or RTC rate".into());
        }
        Ok(circuit)
    }

    /// The pack current that one code of the current input stands for.
    pub(crate) fn amps_per_code(&self, supplied: bool) -> f64 {
        let gain = if supplied { self.charge_a_per_v } else { self.discharge_a_per_v };
        self.adc_v * gain / 4096.0
    }

    /// The pack's voltage, current and temperature lines. The firmware uses
    /// different current gains on and off a supply; the thermistor's pull-up
    /// equals its resistance at 25 °C.
    pub(crate) fn pack(&self, battery: &battery::Battery) -> [u16; 3] {
        let gain = if battery.input_v > 0. { self.charge_a_per_v } else { self.discharge_a_per_v };
        let ntc = battery.thermistor_ratio();
        [
            code(battery.terminal_v / self.pack_scale_v),
            code(battery.cell_a.abs() / (self.adc_v * gain)),
            code(ntc / (1. + ntc)),
        ]
    }

    fn pack_id(&self, battery: &battery::Battery) -> u16 {
        code(battery.cfg.pack_id_v / self.adc_v)
    }

    fn supply_current(&self, battery: &battery::Battery) -> u16 {
        code(battery.input_a / self.input_scale_a)
    }

    /// The supply's voltage, before or behind the supply switch. The
    /// saturation before the switch is an inferred detector response.
    fn supply_voltage(&self, battery: &battery::Battery, switched: bool) -> u16 {
        let v = battery.detector_v.unwrap_or(battery.input_v);
        code(if switched {
            v / self.input_scale_v
        } else if let Some((v, divider)) = battery.detector_v.zip(battery.cfg.pilot_divider) {
            v / (divider * self.adc_v)
        } else {
            // Legacy stations present the full supply immediately.
            f64::from(v > 0.)
        })
    }
}

/// What the S50's BQ24773 takes from a request: steps of 64 mA and 16 mV, and
/// its own input current limit of 46 such steps.
pub(crate) fn charger_steps(charge_a: f64, voltage_v: f64) -> ChargeLimits {
    ChargeLimits {
        charge_a: f64::from(((charge_a.clamp(0., 8.128) * 1000.) as u16) & 0x1fc0) / 1000.,
        voltage_v: f64::from(((voltage_v * 1000.) as u16) & 0x7ff0) / 1000.,
        input_a: Some(46. * 0.064),
    }
}

/// Present the idle shunt, voltage and temperature of a robot without a pack
/// model: one off-dock triplet from the pilot UART2 log, which stays as the
/// simulated wheels turn.
pub(crate) fn connect_without_pack(mcu: &Mcu, pinout: &Pinout) {
    settle_adc(mcu);
    // ADC1 ranks 6 and 5, ADC3 rank 7.
    for (at, code) in pinout.pack.into_iter().zip([3608, 106, 2070]) {
        mcu.gpio_set_analog(at.port, at.pin, code);
    }
}

/// Call after board reset, before the MCU starts its ADC scan.
fn settle_adc(mcu: &Mcu) {
    // Assume a board-wide settling time constant of four ADC cycles.
    // With 41 cycles per ADC1 conversion, tau=4 leaves <0.15 LSB from
    // the preceding rank even at full scale (PA7 floor LED response -> PA5).
    mcu.adc_set_rc_tau(4);
}

/// The charger chip and the backup domain around the robot's charging side.
/// The MCU may also set the clock.
pub(crate) struct PowerSection {
    pub(crate) charging: dock::Charging,
    contact: Pin,
    supply_switch: Pin,
    receivers: [Pin; 3],
    /// Voltage, current and temperature sense lines.
    sense: [Pin; 3],
    /// Select levels of the wall, pack ID, adapter current and adapter voltage.
    phases: [[bool; 2]; 4],
    bus: u32,
    address: u8,
    circuit: PowerCircuit,
    charger: Rc<RefCell<Charger>>,
    backup: BackupDomain,
}

impl PowerSection {
    pub(crate) fn new(cfg: battery::Config, circuit: PowerCircuit, pinout: &Pinout) -> Result<Self, String> {
        let [id, current, voltage] = circuit.phases;
        if cfg.pack_id_v > circuit.adc_v {
            return Err("battery_feedback: pack_id_v is above the converter's reference".into());
        }
        if circuit.phases.contains(&pinout.wall_phase) {
            return Err("battery_feedback: the wall shares a select phase".into());
        }
        Ok(Self {
            charging: dock::Charging::new(cfg),
            charger: Rc::new(RefCell::new(Charger::new(tick::PER_SECOND))),
            backup: BackupDomain::powered(circuit.rtc_epoch, circuit.rtc_marker, circuit.rtc_hz),
            bus: circuit.bus,
            address: circuit.address,
            contact: pinout.charger_contact,
            supply_switch: pinout.supply_switch,
            receivers: pinout.dock_receivers,
            sense: pinout.pack,
            phases: [pinout.wall_phase, id, current, voltage],
            circuit,
        })
    }

    pub(crate) fn place(&mut self, mcu: &Mcu, station: Option<&Dock>) {
        if self.charging.place(station) {
            self.idle_receivers(mcu);
        }
    }

    fn idle_receivers(&mut self, mcu: &Mcu) {
        for at in self.receivers {
            mcu.gpio_set_input(at.port, at.pin, true);
        }
        self.charging.ir.idle();
    }

    /// The bench rebuilds the MCU peripheral map on reset. Retain the
    /// *guest's* backup values, including changes since the last span.
    pub(crate) fn retain(&mut self, mcu: &Mcu) {
        self.backup = mcu.sys().p.backup_snapshot();
    }

    /// Only for a fresh peripheral map. Scene changes never enter here.
    pub(crate) fn connect(&mut self, mcu: &Mcu, now: u64) {
        self.idle_receivers(mcu);
        settle_adc(mcu);
        mcu.sys().p.board_clock(tick::PER_SECOND as u32);
        mcu.sys().p.restore_backup(mcu.sys(), self.backup.clone());
        self.charger.borrow_mut().rebase(now, mcu.sys().instruction_count());
        mcu.sys().p.i2c_device(
            self.bus,
            self.address,
            Some(I2cDeviceEntry {
                address: self.address,
                device: self.charger.clone(),
                name: "bq24773".into(),
            }),
        );
        self.sample(mcu, now, 0.);
    }

    /// Integrate the pack to `now` and put what it shows at the pins.
    pub(crate) fn sample(&mut self, mcu: &Mcu, now: u64, motors_ma: f64) {
        let limits = self.charger.borrow().limits(now);
        let limits = ChargeLimits { charge_a: limits.charge_a, voltage_v: limits.voltage_v, input_a: limits.input_a };
        let contact = self.charging.sample(now, motors_ma, limits, self.supply_on(mcu));
        mcu.gpio_set_input(self.contact.port, self.contact.pin, contact);
        let levels = self.circuit.pack(&self.charging.battery);
        for (at, level) in self.sense.into_iter().zip(levels) {
            mcu.gpio_set_analog(at.port, at.pin, level.into());
        }
    }

    /// Put the receivers' outputs at `now` at their pins.
    pub(crate) fn drive_receivers(&mut self, mcu: &Mcu, now: u64) {
        for (at, level) in self.receivers.into_iter().zip(self.charging.ir.drive(now)) {
            if let Some(high) = level {
                mcu.gpio_set_input(at.port, at.pin, high);
            }
        }
    }

    /// The dock receivers' levels as the board sees them.
    pub(crate) fn receivers(&self, mcu: &Mcu) -> [bool; 3] {
        self.receivers.map(|at| mcu.gpio_read_input(at.port, at.pin))
    }

    /// Rated voltage at the contacts, as the board sees it.
    pub(crate) fn contact(&self, mcu: &Mcu) -> bool {
        mcu.gpio_read_input(self.contact.port, self.contact.pin)
    }

    pub(crate) fn supply_on(&self, mcu: &Mcu) -> bool {
        mcu.gpio_read_output(self.supply_switch.port, self.supply_switch.pin)
    }

    /// The pack's sense lines as they stand: voltage, current, temperature.
    pub(crate) fn pack_levels(&self, mcu: &Mcu) -> [u16; 3] {
        let gpio = mcu.sys().p.gpio.borrow();
        self.sense.map(|at| gpio.analog_pin_value(at.port as _, at.pin as _).unwrap_or(0))
    }

    /// The wall's select phase.
    pub(crate) fn wall_phase(&self) -> [bool; 2] {
        self.phases[0]
    }

    /// What the analog switch passes on in one select phase other than the
    /// wall's, before or behind the supply switch.
    pub(crate) fn switched(&self, phase: [bool; 2], behind_gate: bool) -> Option<u16> {
        let [_, id, current, voltage] = self.phases;
        let battery = &self.charging.battery;
        if phase == id {
            Some(self.circuit.pack_id(battery))
        } else if phase == current {
            Some(self.circuit.supply_current(battery))
        } else if phase == voltage {
            Some(self.circuit.supply_voltage(battery, behind_gate))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests;
