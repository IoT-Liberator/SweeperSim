// SPDX-License-Identifier: Apache-2.0
//! The points of the circuits beside the S50's microcontroller, looked up
//! once by the names its description gives them.

use crate::processor::{Circuit, Point, PointKind, Processor};

#[derive(Clone, Copy)]
pub(crate) struct ImuPoints {
    pub accel: Point,
    pub gyro: Point,
    pub counts: Point,
    pub next_sample: Point,
    pub latches: Point,
    pub interrupting: Point,
    pub rate: Point,
    pub samples: Point,
    pub edges: Point,
    pub data_bytes: Point,
    /// Set once: how this robot\'s chip was made.
    pub clock_error: Point,
    pub latency: Point,
}

#[derive(Clone, Copy)]
pub(crate) struct ChargerPoints {
    pub charge_current: Point,
    pub charge_voltage: Point,
    pub input_current: Point,
}

#[derive(Clone, Copy)]
pub(crate) struct SwitchPoints {
    /// Two sets of four: with the supply switch open, then closed.
    pub inputs: [Point; 8],
    pub selected: Point,
}

/// What the chip's circuits publish, for those it has.
#[derive(Clone, Copy, Default)]
pub(crate) struct Points {
    pub imu: Option<ImuPoints>,
    pub charger: Option<ChargerPoints>,
    pub switch: Option<SwitchPoints>,
}

impl Points {
    pub(crate) fn of(chip: &dyn Processor, circuits: &[Circuit]) -> Self {
        let of = |parts: &[&str]| circuits.iter().find(|c| parts.contains(&c.part.as_str()));
        let point = |circuit: &Circuit, quantity: &str| {
            chip.point(&format!("{}.{quantity}", circuit.name), PointKind::Circuit)
                .ok()
        };
        Self {
            imu: of(&["bmi160"]).and_then(|c| {
                let at = |quantity| point(c, quantity);
                Some(ImuPoints {
                    accel: at("accel")?,
                    gyro: at("gyro")?,
                    counts: at("counts")?,
                    next_sample: at("next_sample")?,
                    latches: at("latches")?,
                    interrupting: at("interrupting")?,
                    rate: at("rate")?,
                    samples: at("samples")?,
                    edges: at("edges")?,
                    data_bytes: at("data_bytes")?,
                    clock_error: at("clock_error")?,
                    latency: at("latency")?,
                })
            }),
            charger: of(&["bq24773"]).and_then(|c| {
                let at = |quantity| point(c, quantity);
                Some(ChargerPoints {
                    charge_current: at("charge_current")?,
                    charge_voltage: at("charge_voltage")?,
                    input_current: at("input_current")?,
                })
            }),
            switch: of(&["4052", "sgm48752"]).and_then(|c| {
                let selected = point(c, "selected")?;
                let mut inputs = [selected; 8];
                for (i, input) in inputs.iter_mut().enumerate() {
                    *input = point(c, &format!("in{i}"))?;
                }
                Some(SwitchPoints { inputs, selected })
            }),
        }
    }
}

/// A chip powered with the S50's charger and analog switch beside it, for
/// tests of the board without a bench.
#[cfg(test)]
pub(crate) fn s50_chip() -> (crate::processor::stm32f103::F103, Points) {
    let robot = crate::description::s50();
    let circuits: Vec<Circuit> = robot
        .circuits
        .iter()
        .filter(|(slot, _)| slot == "mcu")
        .map(|(_, c)| c.clone())
        .collect();
    let mut chip = crate::processor::stm32f103::F103::default();
    for circuit in circuits.iter().filter(|c| c.part != "bmi160") {
        chip.attach(circuit).expect("the S50 is wired");
    }
    chip.boot(&[], 64);
    let points = Points::of(&chip, &circuits);
    (chip, points)
}
