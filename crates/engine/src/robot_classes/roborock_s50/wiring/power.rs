// SPDX-License-Identifier: Apache-2.0
//! The S50's power section: the BQ24773 on its I²C bus, the clock that runs
//! from the pack, the sense lines, the analog switch and the dock receivers.

use crate::{
    dock,
    observe::telemetry::Supply,
    processor::{stm32f103::F103, Point, Processor, Reading, Value},
    robot_classes::roborock_s50::wiring::{circuits::ChargerPoints, code, pinout::Pinout},
    sensors::battery::{self, ChargeLimits},
};
use cortexsim_core::peripherals::rtc::BackupDomain;
use roxmltree::Node;
use sweepersim_error::Error;

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PowerCircuit {
    /// Select levels in which the analog switch passes on the pack ID, the
    /// adapter's current and the adapter's voltage.
    pub phases: [[bool; 2]; 3],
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
    pub(crate) fn parse(model: Node<'_, '_>) -> Result<Self, Error> {
        let missing =
            |name| Error::damaged(format!("power_and_battery/{name}: missing or invalid"));
        let under = |n, name| battery::child(n, name).ok_or_else(|| missing(name));
        let e = under(under(model, "power_and_battery")?, "battery_feedback")?;
        let integer = |tag: &str| {
            battery::child(e, tag)
                .and_then(|n| n.text())
                .and_then(|s| match s.trim().strip_prefix("0x") {
                    Some(hex) => u32::from_str_radix(hex, 16).ok(),
                    None => s.trim().parse::<u32>().ok(),
                })
                .ok_or_else(|| Error::damaged(format!("invalid {tag}")))
        };
        let phase = |tag| {
            let pair = dock::numbers::<2>(e, tag)?;
            if pair.iter().any(|&v| v != 0. && v != 1.) {
                return Err(Error::damaged(format!("invalid selector levels in {tag}")));
            }
            Ok(pair.map(|v| v != 0.))
        };
        let figure = |tag| {
            let [value] = dock::numbers::<1>(e, tag)?;
            if value <= 0. {
                return Err(Error::damaged(format!(
                    "battery_feedback/{tag}: must be positive"
                )));
            }
            Ok::<_, Error>(value)
        };
        let circuit = Self {
            adc_v: figure("adc_v")?,
            pack_scale_v: figure("pack_scale_v")?,
            discharge_a_per_v: figure("discharge_a_per_v")?,
            charge_a_per_v: figure("charge_a_per_v")?,
            input_scale_v: figure("input_scale_v")?,
            input_scale_a: figure("input_scale_a")?,
            rtc_marker: integer("rtc_marker")?
                .try_into()
                .map_err(|_| Error::damaged("invalid rtc_marker"))?,
            phases: [
                phase("id_phase")?,
                phase("current_phase")?,
                phase("voltage_phase")?,
            ],
            rtc_epoch: integer("rtc_epoch")?,
            rtc_hz: integer("rtc_hz")?,
        };
        if circuit
            .phases
            .iter()
            .enumerate()
            .any(|(i, v)| circuit.phases[..i].contains(v))
            || circuit.rtc_hz == 0
        {
            return Err(Error::damaged("battery_feedback: invalid mux or RTC rate"));
        }
        Ok(circuit)
    }

    /// The pack current that one code of the current input stands for.
    pub(crate) fn amps_per_code(&self, supplied: bool) -> f64 {
        let gain = if supplied {
            self.charge_a_per_v
        } else {
            self.discharge_a_per_v
        };
        self.adc_v * gain / 4096.0
    }

    /// The pack's voltage, current and temperature lines. The firmware uses
    /// different current gains on and off a supply; the thermistor's pull-up
    /// equals its resistance at 25 °C.
    pub(crate) fn pack(&self, battery: &battery::Battery) -> [u16; 3] {
        let gain = if battery.input_v > 0. {
            self.charge_a_per_v
        } else {
            self.discharge_a_per_v
        };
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
            // A station without a detector voltage and a pilot divider
            // presents the full supply at once.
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
pub(crate) fn connect_without_pack(chip: &mut F103, pinout: &Pinout) {
    chip.set_analog_settling(ADC_SETTLING);
    // ADC1 ranks 6 and 5, ADC3 rank 7.
    for (at, code) in pinout.pack.into_iter().zip([3608, 106, 2070]) {
        set_code(chip, at, code);
    }
}

/// Put what reads as the 12-bit `code` at an analog input.
fn set_code(chip: &mut dyn Processor, at: Point, code: u16) {
    chip.set(at, Value::Share(f64::from(code) / 4096.));
}

/// Assume a board-wide settling time constant of four ADC cycles. With 41
/// cycles per ADC1 conversion, tau=4 leaves <0.15 LSB from the preceding rank
/// even at full scale (PA7 floor LED response -> PA5).
const ADC_SETTLING: u32 = 4;

/// How the charger chip, the backup domain and the sense lines around the
/// robot's charging side are wired. The MCU may also set the clock.
pub(crate) struct PowerSection {
    contact: Point,
    supply_switch: Point,
    receivers: [Point; 3],
    /// Voltage, current and temperature sense lines.
    sense: [Point; 3],
    /// Select levels of the wall, pack ID, adapter current and adapter voltage.
    phases: [[bool; 2]; 4],
    circuit: PowerCircuit,
    /// The charger's set points.
    points: ChargerPoints,
}

impl PowerSection {
    pub(crate) fn new(
        cfg: &battery::Config,
        circuit: PowerCircuit,
        pinout: &Pinout,
        points: ChargerPoints,
    ) -> Result<Self, Error> {
        let [id, current, voltage] = circuit.phases;
        if cfg.pack_id_v > circuit.adc_v {
            return Err(Error::damaged(
                "battery_feedback: pack_id_v is above the converter's reference",
            ));
        }
        if circuit.phases.contains(&pinout.wall_phase) {
            return Err(Error::damaged(
                "battery_feedback: the wall shares a select phase",
            ));
        }
        Ok(Self {
            points,
            contact: pinout.charger_contact,
            supply_switch: pinout.supply_switch,
            receivers: pinout.dock_receivers,
            sense: pinout.pack,
            phases: [pinout.wall_phase, id, current, voltage],
            circuit,
        })
    }

    /// The clock that runs from the pack, as it stands when the pack is fitted.
    pub(crate) fn fit_clock(&self, chip: &mut F103) {
        let PowerCircuit {
            rtc_epoch,
            rtc_marker,
            rtc_hz,
            ..
        } = self.circuit;
        chip.keep_backup(BackupDomain::powered(rtc_epoch, rtc_marker, rtc_hz));
    }

    /// What the board does to its chip after each power-up and reset.
    pub(crate) fn connect(&self, chip: &mut F103) {
        chip.set_analog_settling(ADC_SETTLING);
    }

    /// What the charger chip asks for, and the supply switch.
    pub(crate) fn charger(&self, chip: &dyn Processor) -> (ChargeLimits, bool) {
        let number = |point| chip.get(point).number();
        let limits = ChargeLimits {
            charge_a: number(self.points.charge_current).unwrap_or(0.),
            voltage_v: number(self.points.charge_voltage).unwrap_or(0.),
            input_a: number(self.points.input_current),
        };
        (limits, self.supply_on(chip))
    }

    /// Put at the pins what the charging side shows: whether rated voltage
    /// stands at the contacts, and the pack's sense lines.
    pub(crate) fn show(&self, chip: &mut dyn Processor, charging: &dock::Charging, contact: bool) {
        chip.set(self.contact, Value::Level(contact));
        for (at, level) in self
            .sense
            .into_iter()
            .zip(self.circuit.pack(&charging.battery))
        {
            set_code(chip, at, level);
        }
    }

    /// A dock receiver's output at its pin.
    pub(crate) fn receive(&self, chip: &mut dyn Processor, side: usize, high: bool) {
        chip.set(self.receivers[side], Value::Level(high));
    }

    /// The dock receivers' levels as the board sees them.
    pub(crate) fn receivers(&self, chip: &dyn Processor) -> [bool; 3] {
        self.receivers.map(|at| chip.get(at).high())
    }

    /// Rated voltage at the contacts, as the board sees it.
    pub(crate) fn contact(&self, chip: &dyn Processor) -> bool {
        chip.get(self.contact).high()
    }

    pub(crate) fn supply_on(&self, chip: &dyn Processor) -> bool {
        chip.get(self.supply_switch).high()
    }

    pub(crate) fn supply(&self, chip: &dyn Processor) -> Supply {
        Supply {
            rated: self.contact(chip),
            gate: self.supply_on(chip),
        }
    }

    /// The pack's sense lines as they stand: voltage, current, temperature.
    pub(crate) fn pack_levels(&self, chip: &dyn Processor) -> [u16; 3] {
        self.sense.map(|at| match chip.get(at) {
            Value::Share(share) => code(share),
            _ => 0,
        })
    }

    /// The wall's select phase.
    pub(crate) fn wall_phase(&self) -> [bool; 2] {
        self.phases[0]
    }

    /// What the analog switch passes on in one select phase other than the
    /// wall's, before or behind the supply switch.
    pub(crate) fn switched(
        &self,
        battery: &battery::Battery,
        phase: [bool; 2],
        behind_gate: bool,
    ) -> Option<u16> {
        let [_, id, current, voltage] = self.phases;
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
