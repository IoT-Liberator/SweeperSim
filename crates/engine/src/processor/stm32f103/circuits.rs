// SPDX-License-Identifier: Apache-2.0
//! How the parts of `sweepersim-parts` hang on the STM32F103: on an SPI or
//! I²C bus, or between a pin of its converter and the pins that select.
//! The chip keeps them and connects them at every power-up.

use super::{
    code,
    place::{Pin, Place},
    F103,
};
use crate::{
    processor::{Circuit, Point, Value},
    tick,
};
use cortexsim_core::{
    ext_devices::{ExtDevice, I2cDeviceEntry, SpiSlave},
    peripherals::gpio::AnalogMux,
    system::WasmSystem,
};
use std::{cell::RefCell, rc::Rc};
use sweepersim_error::Error;
use sweepersim_parts::{Bmi160, Bq24773, Sgm48752};

/// The reference of the converter and the rail of the pins, V.
pub(crate) const VDDA: f64 = 3.3;

const IMU: &[&str] = &[
    "accel",
    "gyro",
    "counts",
    "next_sample",
    "latches",
    "interrupting",
    "rate",
    "samples",
    "edges",
    "data_bytes",
    "clock_error",
    "latency",
];
const CHARGER: &[&str] = &["charge_current", "charge_voltage", "input_current"];
const SWITCH: &[&str] = &[
    "in0", "in1", "in2", "in3", "in4", "in5", "in6", "in7", "selected",
];

struct OnSpi(RefCell<Bmi160>);

/// The part as the chip's SPI sees it.
struct SpiPart(Rc<OnSpi>);

impl ExtDevice<(), u8> for SpiPart {
    fn connect_peripheral(&mut self, peripheral: &str) -> String {
        format!("{peripheral} bmi160")
    }
    fn cs_changed(&mut self, _: &WasmSystem, selected: bool) {
        self.0 .0.borrow_mut().select(selected);
    }
    fn write(&mut self, sys: &WasmSystem, _: (), byte: u8) {
        self.0
             .0
            .borrow_mut()
            .write(byte, sys.effective_instruction_count());
    }
    fn read(&mut self, _: &WasmSystem, _: ()) -> u8 {
        self.0 .0.borrow().miso()
    }
}

impl SpiSlave for SpiPart {
    fn selected(&self) -> bool {
        self.0 .0.borrow().selected()
    }
}

/// The charger as the chip's I²C sees it. It runs from the pack and its
/// watchdog by the board's time, which goes on over the chip's resets:
/// `since` is that time less the chip's instruction count.
struct I2cCharger {
    part: Bq24773,
    since: u64,
}

impl ExtDevice<(), u8> for I2cCharger {
    fn connect_peripheral(&mut self, peripheral: &str) -> String {
        format!("{peripheral} bq24773")
    }
    fn tx_complete(&self) -> bool {
        true
    }
    fn reset(&mut self) {
        self.part.start();
    }
    fn read(&mut self, _: &WasmSystem, _: ()) -> u8 {
        self.part.read()
    }
    fn write(&mut self, sys: &WasmSystem, _: (), byte: u8) {
        self.part.write(
            byte,
            self.since.saturating_add(sys.effective_instruction_count()),
        );
    }
}

enum Hung {
    Spi {
        part: Rc<OnSpi>,
        bus: u32,
        select: Pin,
        ready: Option<Pin>,
        /// The level the line is driven at.
        driven: bool,
        edges: u64,
        range_warned: bool,
    },
    I2c {
        charger: Rc<RefCell<I2cCharger>>,
        bus: u32,
        address: u8,
    },
    Switch {
        part: Sgm48752,
        output: Pin,
        select: [Pin; 2],
        supply_switch: Option<Pin>,
    },
}

struct Fitted {
    circuit: Circuit,
    hung: Hung,
}

#[derive(Default)]
pub(super) struct Circuits(Vec<Fitted>);

fn pin(circuit: &Circuit, name: &str) -> Result<Pin, Error> {
    match Place::parse(name) {
        Some(Place::Pin(at)) => Ok(at),
        _ => Err(Error::fault(format!(
            "{}: {name:?} is not a pin of the STM32F103",
            circuit.name
        ))),
    }
}

fn bus(circuit: &Circuit, kind: &str, buses: u32) -> Result<u32, Error> {
    let name = circuit.place(0)?;
    name.strip_prefix(kind)
        .and_then(|n| n.parse().ok())
        .filter(|n| (1..=buses).contains(n))
        .ok_or_else(|| {
            Error::fault(format!(
                "{}: the STM32F103 has no {name} for it",
                circuit.name
            ))
        })
}

impl Hung {
    fn new(circuit: &Circuit) -> Result<Self, Error> {
        let refuse = |why: String| Error::damaged(format!("{}: {why}", circuit.name));
        Ok(match circuit.part.as_str() {
            "bmi160" => Self::Spi {
                part: Rc::new(OnSpi(RefCell::new(Bmi160::new(tick::PER_SECOND)))),
                bus: bus(circuit, "SPI", 3)?,
                select: pin(circuit, circuit.place(1)?)?,
                ready: circuit
                    .option("int")
                    .ok()
                    .map(|at| pin(circuit, at))
                    .transpose()?,
                driven: false,
                edges: 0,
                range_warned: false,
            },
            "bq24773" => {
                let at = circuit.place(1)?;
                let address = at
                    .strip_prefix("0x")
                    .and_then(|hex| u8::from_str_radix(hex, 16).ok())
                    .filter(|&at| at < 0x80)
                    .ok_or_else(|| refuse(format!("{at} is not a 7-bit address")))?;
                let shunt = circuit.option("shunt_mohm").unwrap_or("10");
                let shunt = shunt
                    .parse()
                    .ok()
                    .filter(|&ohm: &f64| ohm > 0.)
                    .ok_or_else(|| refuse(format!("shunt_mohm={shunt} is not a resistance")))?;
                let part = Bq24773::new(tick::PER_SECOND, shunt);
                Self::I2c {
                    charger: Rc::new(RefCell::new(I2cCharger { part, since: 0 })),
                    bus: bus(circuit, "I2C", 2)?,
                    address,
                }
            }
            "4052" | "sgm48752" => {
                let select = circuit.option("select")?;
                let (low, high) = select
                    .split_once(',')
                    .ok_or_else(|| refuse("select= takes two pins".into()))?;
                Self::Switch {
                    part: Sgm48752::default(),
                    output: pin(circuit, circuit.place(0)?)?,
                    select: [pin(circuit, low)?, pin(circuit, high)?],
                    supply_switch: circuit
                        .option("supply_switch")
                        .ok()
                        .map(|at| pin(circuit, at))
                        .transpose()?,
                }
            }
            part => return Err(refuse(format!("there is no part called {part}"))),
        })
    }

    fn quantities(&self) -> &'static [&'static str] {
        match self {
            Self::Spi { .. } => IMU,
            Self::I2c { .. } => CHARGER,
            Self::Switch { .. } => SWITCH,
        }
    }

    /// Why this cannot be beside `other` on one chip.
    fn clash(&self, other: &Self) -> Option<String> {
        match (self, other) {
            (
                Self::Spi { bus, select, .. },
                Self::Spi {
                    bus: b, select: s, ..
                },
            ) if (bus, select) == (b, s) => Some(format!("two parts on SPI{bus} {select}")),
            (
                Self::I2c { bus, address, .. },
                Self::I2c {
                    bus: b, address: a, ..
                },
            ) if (bus, address) == (b, a) => Some(format!("two parts on I2C{bus} {address:#x}")),
            (Self::Switch { .. }, Self::Switch { .. }) => {
                Some("the chip's converter takes one analog switch".into())
            }
            _ => None,
        }
    }
}

impl F103 {
    /// Put a circuit beside the chip, at any time and once: it stays, and is
    /// connected again at every power-up.
    pub(crate) fn attach(&mut self, circuit: &Circuit) -> Result<(), Error> {
        if let Some(there) = self
            .circuits
            .0
            .iter()
            .find(|f| f.circuit.name == circuit.name)
        {
            return if there.circuit == *circuit {
                Ok(())
            } else {
                Err(Error::fault(format!("two parts called {}", circuit.name)))
            };
        }
        let hung = Hung::new(circuit)?;
        if let Some(why) = self.circuits.0.iter().find_map(|f| hung.clash(&f.hung)) {
            return Err(Error::fault(format!("{}: {why}", circuit.name)));
        }
        self.circuits.0.push(Fitted {
            circuit: circuit.clone(),
            hung,
        });
        self.connect(self.circuits.0.len() - 1);
        Ok(())
    }

    fn connect(&mut self, index: usize) {
        let mcu = &self.mcu;
        let since = mcu.sys().effective_instruction_count();
        match &mut self.circuits.0[index].hung {
            Hung::Spi {
                part,
                bus,
                select,
                driven,
                ..
            } => {
                part.0.borrow_mut().power_up(since);
                *driven = false;
                let slave = Rc::new(RefCell::new(SpiPart(part.clone())));
                mcu.sys().p.spi_slave(
                    mcu.sys(),
                    *bus,
                    (select.port as u8, select.pin as u8),
                    slave,
                );
            }
            Hung::I2c {
                charger,
                bus,
                address,
            } => {
                {
                    let mut charger = charger.borrow_mut();
                    charger.since = self.now.saturating_sub(mcu.sys().instruction_count());
                    charger.part.start();
                }
                let device = I2cDeviceEntry {
                    address: *address,
                    device: charger.clone(),
                    name: "bq24773".into(),
                };
                mcu.sys().p.i2c_device(*bus, *address, Some(device));
            }
            Hung::Switch { .. } => self.switch_sources(index),
        }
    }

    /// The circuits as the chip's power-up finds them.
    pub(super) fn power_circuits(&mut self) {
        for index in 0..self.circuits.0.len() {
            self.connect(index);
        }
    }

    /// What the analog switch would pass on in every state of its select lines.
    fn switch_sources(&mut self, index: usize) {
        let Hung::Switch {
            part,
            output,
            select: [low, high],
            supply_switch,
        } = &self.circuits.0[index].hung
        else {
            return;
        };
        // The converter's model chooses by the pins: the first of its two is
        // the higher bit, and the third picks one of two sets of four.
        let levels = [0, 1].map(|set| {
            std::array::from_fn(|i| {
                part.volts(set, i & 1 != 0, i & 2 != 0)
                    .map(|v| code(v / VDDA))
            })
        });
        let pair = |at: &Pin| [at.port, at.pin];
        self.mcu.sys().p.gpio.borrow_mut().analog_mux = Some(AnalogMux {
            output: pair(output),
            select: [pair(high), pair(low)],
            bank: supply_switch.as_ref().map(pair),
            levels,
        });
    }

    /// Let the parts do what is due at the chip's time.
    pub(crate) fn advance_circuits(&mut self) {
        let since = self.mcu.sys().effective_instruction_count();
        let now = self.now;
        for fitted in &mut self.circuits.0 {
            let Hung::Spi {
                part, range_warned, ..
            } = &mut fitted.hung
            else {
                continue;
            };
            {
                let mut part = part.0.borrow_mut();
                if part.due().is_none_or(|at| at > now) {
                    continue;
                }
                if !*range_warned && !part.nominal_ranges(since) && part.rate(since).is_some() {
                    self.notice = Some("BMI160 range unsupported. Simulated readings remain at ±2 g and ±2000 deg/s.");
                    *range_warned = true;
                }
                part.advance(now, since);
            }
            drive_line(&self.mcu, &mut fitted.hung);
        }
    }

    /// The firmware talked to a device on SPI `bus`.
    pub(super) fn after_transfer(&mut self, bus: u8) {
        let since = self.mcu.sys().effective_instruction_count();
        for fitted in &mut self.circuits.0 {
            let Hung::Spi { part, bus: on, .. } = &fitted.hung else {
                continue;
            };
            if *on == u32::from(bus) {
                part.0.borrow_mut().transaction(self.now, since);
                drive_line(&self.mcu, &mut fitted.hung);
            }
        }
    }

    /// The chip took an edge on an external interrupt line.
    pub(super) fn count_edge(&mut self, line: u8) {
        for fitted in &mut self.circuits.0 {
            if let Hung::Spi {
                ready: Some(ready),
                edges,
                ..
            } = &mut fitted.hung
            {
                *edges += u64::from(u32::from(line) == ready.pin);
            }
        }
    }

    /// `NAME.quantity`, when the chip has the circuit and it has that.
    pub(super) fn circuit_point(&self, name: &str) -> Result<Point, Error> {
        name.split_once('.')
            .and_then(|(name, quantity)| {
                let index = self
                    .circuits
                    .0
                    .iter()
                    .position(|f| f.circuit.name == name)?;
                let at = self.circuits.0[index]
                    .hung
                    .quantities()
                    .iter()
                    .position(|q| *q == quantity)?;
                Some(Place::Circuit(index as u8, at as u8).point())
            })
            .ok_or_else(|| Error::fault(format!("no point called {name}")))
    }

    pub(super) fn set_circuit(&mut self, index: u8, quantity: u8, value: Value) {
        let index = usize::from(index);
        let Some(fitted) = self.circuits.0.get_mut(index) else {
            return;
        };
        let numbers: &[f64] = match &value {
            Value::Numbers(n) => n,
            _ => &[],
        };
        match &mut fitted.hung {
            Hung::Spi { part, .. } => {
                let mut part = part.0.borrow_mut();
                match (IMU[usize::from(quantity)], numbers) {
                    ("accel", &[x, y, z]) => part.set_accel([x, y, z]),
                    ("gyro", &[x, y, z]) => part.set_gyro([x, y, z]),
                    ("clock_error", &[share]) => part.set_clock_error(share),
                    // The rest is read only.
                    _ => {}
                }
            }
            Hung::I2c { .. } => {}
            Hung::Switch { part, .. } => {
                if quantity < 8 {
                    part.set_input(quantity.into(), numbers.first().copied());
                    self.switch_sources(index);
                }
            }
        }
    }

    pub(super) fn get_circuit(&self, index: u8, quantity: u8) -> Value {
        let Some(fitted) = self.circuits.0.get(usize::from(index)) else {
            return Value::Open;
        };
        let one = |n: Option<f64>| n.map_or(Value::Open, |n| Value::Numbers(vec![n]));
        let since = self.mcu.sys().effective_instruction_count();
        match &fitted.hung {
            Hung::Spi { part, edges, .. } => {
                let mut part = part.0.borrow_mut();
                match IMU[usize::from(quantity)] {
                    "counts" => part.latched().map_or(Value::Open, |(gyro, accel)| {
                        Value::Numbers(gyro.into_iter().chain(accel).map(f64::from).collect())
                    }),
                    "next_sample" => one(part.due().map(|t| t as f64)),
                    "latches" => Value::Level(part.latches(since)),
                    "interrupting" => Value::Level(part.interrupting(since)),
                    "rate" => one(part.rate(since).map(|hz| hz as f64)),
                    "samples" => one(Some(part.samples() as f64)),
                    "edges" => one(Some(*edges as f64)),
                    "data_bytes" => one(Some(part.data_bytes() as f64)),
                    "latency" => Value::Numbers(part.latency().to_vec()),
                    _ => Value::Open,
                }
            }
            Hung::I2c { charger, .. } => {
                let limits = charger.borrow().part.limits(self.now);
                match CHARGER[usize::from(quantity)] {
                    "charge_current" => one(Some(limits.charge_a)),
                    "charge_voltage" => one(Some(limits.voltage_v)),
                    _ => one(limits.input_a),
                }
            }
            Hung::Switch { .. } => {
                let gpio = self.mcu.sys().p.gpio.borrow();
                let selected = gpio
                    .analog_mux
                    .as_ref()
                    .filter(|_| SWITCH[usize::from(quantity)] == "selected")
                    .and_then(|mux| {
                        let [high, low] = mux.select.map(|at| gpio.output_level(at));
                        Some(f64::from(2 * u8::from(high?) + u8::from(low?)))
                    });
                one(selected)
            }
        }
    }

    /// The IMU called `name`, for tests of the bus and the line.
    #[cfg(test)]
    pub(crate) fn with_imu(&mut self, name: &str, act: impl FnOnce(&mut Bmi160)) {
        let fitted = self
            .circuits
            .0
            .iter_mut()
            .find(|f| f.circuit.name == name)
            .expect("fitted");
        let Hung::Spi { part, .. } = &fitted.hung else {
            panic!("{name} is no IMU")
        };
        act(&mut part.0.borrow_mut());
    }
}

/// Put the part's interrupt line on its pin, when it changed.
fn drive_line(mcu: &cortexsim_core::Mcu, hung: &mut Hung) {
    let Hung::Spi {
        part,
        ready: Some(ready),
        driven,
        ..
    } = hung
    else {
        return;
    };
    let line = part.0.borrow().line();
    if *driven != line {
        *driven = line;
        mcu.gpio_set_input(ready.port, ready.pin, line);
    }
}
