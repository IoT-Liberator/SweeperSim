// SPDX-License-Identifier: Apache-2.0
//! The S50's power section: the BQ24773 on its I²C bus, the clock that runs
//! from the pack, and the pins of contacts, supply switch, sense lines, analog
//! switch and dock receivers.

use crate::{
    dock::{self, Dock},
    sensors::battery::{self, ChargeLimits},
    tick,
};
use roxmltree::Node;
use s50_stm32::{
    ext_devices::{bq24773::Charger, ExtDevice, I2cDeviceEntry},
    peripherals::rtc::BackupDomain,
    Mcu,
};
use std::{cell::RefCell, rc::Rc};

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PowerPins {
    pub contact: [u32; 2],
    pub gate: [u32; 2],
    pub mux_pin: [u32; 2],
    pub selects: [[u32; 2]; 2],
    /// In order: wall, pack ID, adapter current and adapter voltage.
    pub phases: [[bool; 2]; 4],
    temperature_pin: [u32; 2],
    current_pin: [u32; 2],
    voltage_pin: [u32; 2],
    /// Left, top and right dock receiver.
    pub ir: [[u32; 2]; 3],
    bus: u32,
    address: u8,
    rtc_epoch: u32,
    rtc_hz: u32,
    rtc_marker: u16,
}

impl PowerPins {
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
        let gpio = |node, tag: &str| {
            let pair = dock::numbers::<2>(node, tag)?;
            let [port, pin] = pair.map(|v| v as u32);
            if [port, pin].map(f64::from) != pair || port > 6 || pin > 15 {
                return Err(format!("invalid GPIO in {tag}"));
            }
            Ok([port, pin])
        };
        let pin = |tag: &str| gpio(e, tag);
        let phase = |tag| {
            let pair = dock::numbers::<2>(e, tag)?;
            if pair.iter().any(|&v| v != 0. && v != 1.) {
                return Err(format!("invalid selector levels in {tag}"));
            }
            Ok(pair.map(|v| v != 0.))
        };
        let receivers = under(under(under(model, "sensors")?, "docking_ir_system")?, "electrical_channels")?;
        let receiver = |name| gpio(under(receivers, name)?, "gpio");
        let pins = Self {
            rtc_marker: integer("rtc_marker")?.try_into().map_err(|_| "invalid rtc_marker")?,
            temperature_pin: pin("temperature_pin")?,
            current_pin: pin("current_pin")?,
            voltage_pin: pin("voltage_pin")?,
            contact: pin("contact_pin")?,
            gate: pin("supply_gate")?,
            mux_pin: pin("mux_pin")?,
            selects: [pin("selector_0")?, pin("selector_1")?],
            phases: [phase("wall_phase")?, phase("id_phase")?, phase("current_phase")?, phase("voltage_phase")?],
            ir: [receiver("front_left")?, receiver("top")?, receiver("front_right")?],
            bus: integer("charger_bus")?,
            address: integer("charger_address")?.try_into().map_err(|_| "invalid charger_address")?,
            rtc_epoch: integer("rtc_epoch")?,
            rtc_hz: integer("rtc_hz")?,
        };
        if pins.phases.iter().enumerate().any(|(i, v)| pins.phases[..i].contains(v))
            || pins.selects[0] == pins.selects[1]
            || !matches!(pins.bus, 1 | 2)
            || pins.address > 127
            || pins.rtc_hz == 0
        {
            return Err("battery_feedback: invalid mux, I2C bus, address or RTC rate".into());
        }
        Ok(pins)
    }
}

/// Present the idle shunt, voltage and temperature of a robot without a pack
/// model: one off-dock triplet from the pilot UART2 log, which stays as the
/// simulated wheels turn.
pub(crate) fn connect_without_pack(mcu: &Mcu) {
    settle_adc(mcu);
    const PORT_A: u32 = 0;
    mcu.gpio_set_analog(PORT_A, 5, 106); // ADC1 rank 5, pack current
    mcu.gpio_set_analog(PORT_A, 6, 3608); // ADC1 rank 6, pack voltage
    mcu.gpio_set_analog(PORT_A, 2, 2070); // ADC3 rank 7, thermistor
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
pub(crate) struct Power {
    pub(crate) charging: dock::Charging,
    pub(crate) pins: PowerPins,
    charger: Rc<RefCell<Charger>>,
    backup: BackupDomain,
}

impl Power {
    pub(crate) fn new(cfg: battery::Config, pins: PowerPins) -> Self {
        Self {
            charging: dock::Charging::new(cfg),
            charger: Rc::new(RefCell::new(Charger::new(tick::PER_SECOND))),
            backup: BackupDomain::powered(pins.rtc_epoch, pins.rtc_marker, pins.rtc_hz),
            pins,
        }
    }

    pub(crate) fn place(&mut self, mcu: &Mcu, station: Option<&Dock>) {
        if self.charging.place(station) {
            self.idle_receivers(mcu);
        }
    }

    fn idle_receivers(&mut self, mcu: &Mcu) {
        for [port, pin] in self.pins.ir {
            mcu.gpio_set_input(port, pin, true);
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
            self.pins.bus,
            self.pins.address,
            Some(I2cDeviceEntry {
                address: self.pins.address,
                device: self.charger.clone(),
                name: "bq24773".into(),
            }),
        );
        self.sample(mcu, now, 0.);
    }

    /// Program the charger's set points through its register interface, as
    /// the microcontroller does over I²C. 0 A inhibits charging. Writing
    /// refreshes the charger's watchdog.
    pub(crate) fn program(&mut self, mcu: &Mcu, now: u64, charge_a: f64) {
        let current = ((charge_a.clamp(0., 8.128) * 1000.) as u16) & 0x1fc0;
        let voltage = ((self.charging.battery.cfg.charged_v * 1000.) as u16) & 0x7ff0;
        let mut charger = self.charger.borrow_mut();
        charger.rebase(now, mcu.sys().instruction_count());
        charger.write(mcu.sys(), (), 10);
        for byte in current.to_le_bytes().into_iter().chain(voltage.to_le_bytes()) {
            charger.write(mcu.sys(), (), byte);
        }
    }

    /// Integrate the pack to `now` and put what it shows at the pins.
    pub(crate) fn sample(&mut self, mcu: &Mcu, now: u64, motors_ma: f64) {
        let limits = self.charger.borrow().limits(now);
        let limits = ChargeLimits { charge_a: limits.charge_a, voltage_v: limits.voltage_v, input_a: limits.input_a };
        let sample = self.charging.sample(now, motors_ma, limits, self.supply_on(mcu));
        let [port, pin] = self.pins.contact;
        mcu.gpio_set_input(port, pin, sample.contact);
        let p = &self.pins;
        for ([port, pin], level) in [
            (p.temperature_pin, sample.sensed.temperature),
            (p.current_pin, sample.sensed.current),
            (p.voltage_pin, sample.sensed.voltage),
        ] {
            mcu.gpio_set_analog(port, pin, level.into());
        }
    }

    /// Put the receivers' outputs at `now` at their pins.
    pub(crate) fn drive_receivers(&mut self, mcu: &Mcu, now: u64) {
        for ([port, pin], level) in self.pins.ir.into_iter().zip(self.charging.ir.drive(now)) {
            if let Some(high) = level {
                mcu.gpio_set_input(port, pin, high);
            }
        }
    }

    /// Rated voltage at the contacts, as the board sees it.
    pub(crate) fn contact(&self, mcu: &Mcu) -> bool {
        let [port, pin] = self.pins.contact;
        mcu.gpio_read_input(port, pin)
    }

    pub(crate) fn supply_on(&self, mcu: &Mcu) -> bool {
        let [port, pin] = self.pins.gate;
        mcu.gpio_read_output(port, pin)
    }

    /// The pack's sense lines as they stand: voltage, current, temperature.
    pub(crate) fn pack_levels(&self, mcu: &Mcu) -> [u16; 3] {
        let gpio = mcu.sys().p.gpio.borrow();
        [self.pins.voltage_pin, self.pins.current_pin, self.pins.temperature_pin]
            .map(|[port, pin]| gpio.analog_pin_value(port as _, pin as _).unwrap_or(0))
    }

    /// What the analog switch passes on in one select phase other than the
    /// wall's, before or behind the supply switch.
    pub(crate) fn switched(&self, phase: [bool; 2], behind_gate: bool) -> Option<u16> {
        let [_, id, current, voltage] = self.pins.phases;
        let battery = &self.charging.battery;
        if phase == id {
            Some(battery.pack_id())
        } else if phase == current {
            Some(battery.supply_current())
        } else if phase == voltage {
            Some(battery.supply_voltage(behind_gate))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests;
