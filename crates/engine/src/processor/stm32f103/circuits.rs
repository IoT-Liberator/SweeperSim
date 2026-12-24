// SPDX-License-Identifier: Apache-2.0
//! The circuits beside the STM32F103 and the points they publish.

use super::{
    imu::Imu,
    place::{CircuitPoint, Place},
    Pin, F103,
};
use crate::{
    processor::{Circuit, Point, Value},
    tick,
};
use s50_stm32::{
    ext_devices::{bq24773::Charger, I2cDeviceEntry},
    peripherals::{bosch, gpio::AnalogMux},
};
use std::{cell::RefCell, rc::Rc};

#[derive(Default)]
pub(super) struct Circuits {
    /// Runs from the pack: it keeps its registers over the chip's resets.
    charger: Option<Rc<RefCell<Charger>>>,
    pub(super) imu: Option<Imu>,
}

fn pin(point: Point) -> Pin {
    match Place::of(point) {
        Place::Pin(at) | Place::PinTimer(at, _) => at,
        _ => unreachable!("a circuit hangs on pins"),
    }
}

impl F103 {
    /// Put a circuit beside the chip, or connect it again after the chip was
    /// powered or reset.
    pub(crate) fn attach(&mut self, circuit: Circuit) {
        match circuit {
            Circuit::Charger { bus, address } => {
                let charger = self.circuits.charger
                    .get_or_insert_with(|| Rc::new(RefCell::new(Charger::new(tick::PER_SECOND))))
                    .clone();
                charger.borrow_mut().rebase(self.now, self.mcu.sys().instruction_count());
                let device = I2cDeviceEntry { address, device: charger, name: "bq24773".into() };
                self.mcu.sys().p.i2c_device(bus, address, Some(device));
            }
            Circuit::Imu { ready, limit } => {
                if self.circuits.imu.is_none() {
                    self.circuits.imu = Some(Imu::new(pin(ready), limit));
                }
            }
            Circuit::AnalogSwitch { output, select, bank } => {
                let pair = |at: Point| [pin(at).port, pin(at).pin];
                let (output, select, bank) = (pair(output), select.map(pair), bank.map(pair));
                let mut gpio = self.mcu.sys().p.gpio.borrow_mut();
                let wired = gpio.analog_mux.as_ref()
                    .is_some_and(|m| (m.output, m.select, m.bank) == (output, select, bank));
                if !wired {
                    gpio.analog_mux = Some(AnalogMux { output, select, bank, levels: [[None; 4]; 2] });
                }
            }
        }
    }

    /// The circuits as the chip's power-up finds them.
    pub(super) fn power_circuits(&mut self) {
        if let Some(imu) = &mut self.circuits.imu {
            bosch::enable(self.mcu.sys());
            imu.restart();
        }
    }

    pub(super) fn set_circuit(&mut self, point: CircuitPoint, value: Value) {
        let (mcu, now) = (&self.mcu, self.now);
        match (point, value) {
            (CircuitPoint::SwitchSource(source), _) => {
                if let Some(mux) = &mut mcu.sys().p.gpio.borrow_mut().analog_mux {
                    mux.levels[usize::from(source / 4)][usize::from(source % 4)] = match value {
                        Value::Share(share) => Some(super::code(share)),
                        _ => None,
                    };
                }
            }
            (CircuitPoint::ImuNextSample, Value::Number(at)) => {
                if let Some(imu) = &mut self.circuits.imu {
                    imu.start(at as u64);
                }
            }
            (CircuitPoint::ImuMotion, _) => {
                if let Some(imu) = &mut self.circuits.imu {
                    let motion = match value {
                        Value::Motion { gyro, accel } => Some((gyro, accel)),
                        _ => None,
                    };
                    imu.sample(mcu, now, motion);
                }
            }
            _ => unreachable!("{point:?} is read only"),
        }
    }

    pub(super) fn get_circuit(&self, point: CircuitPoint) -> Value {
        let imu = self.circuits.imu.as_ref();
        let limits = || self.circuits.charger.as_ref().map(|c| c.borrow().limits(self.now));
        let number = |n: Option<f64>| n.map_or(Value::Open, Value::Number);
        match point {
            CircuitPoint::ChargeCurrent => number(limits().map(|l| l.charge_a)),
            CircuitPoint::ChargeVoltage => number(limits().map(|l| l.voltage_v)),
            CircuitPoint::InputCurrent => number(limits().and_then(|l| l.input_a)),
            CircuitPoint::ImuMotion => imu.and_then(Imu::held)
                .map_or(Value::Open, |(gyro, accel)| Value::Motion { gyro, accel }),
            CircuitPoint::ImuNextSample => number(imu.and_then(Imu::next_sample).map(|t| t as f64)),
            CircuitPoint::ImuLatches => Value::Level(imu.is_some_and(|i| i.latches(&self.mcu))),
            CircuitPoint::ImuInterrupting => Value::Level(imu.is_some() && Imu::interrupting(&self.mcu)),
            CircuitPoint::ImuRate => number(imu.and_then(|_| Imu::rate(&self.mcu)).map(|hz| hz as f64)),
            CircuitPoint::ImuSamples => number(imu.map(|i| i.samples() as f64)),
            CircuitPoint::ImuEdges => number(imu.map(|i| i.edges as f64)),
            CircuitPoint::SwitchSelected => {
                let gpio = self.mcu.sys().p.gpio.borrow();
                let selected = gpio.analog_mux.as_ref().and_then(|mux| {
                    let [a, b] = mux.select.map(|at| gpio.output_level(at));
                    Some(f64::from(2 * u8::from(a?) + u8::from(b?)))
                });
                number(selected)
            }
            CircuitPoint::SwitchSource(_) => unreachable!("a source is only set"),
        }
    }
}
