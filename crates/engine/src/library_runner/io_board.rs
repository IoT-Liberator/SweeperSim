// SPDX-License-Identifier: Apache-2.0
//! What stands between the firmware libraries and the body: the board's circuit
//! around the charger and the floor receivers, the outputs the firmware drives
//! and what it reads of the parts.
use crate::library_runner::names;
use crate::observe::latest_io::{self, RobotLiveV1};
use crate::pins::{self as io, IrEdge, Outputs};
use crate::session::Removable;
use crate::{
    description,
    robot_classes::roborock_s50::wiring::{
        code, floor,
        power::{self, PowerCircuit},
    },
    sensors::{
        battery::ChargeLimits,
        board_view::{self, ChargingSide, Readings, Switched},
    },
    world::{Change, Outputs as Driven, Timed, World},
};
use std::sync::Arc;

/// The board's circuit around the charging side, and what it last showed.
struct Charger {
    /// The S50's circuit, where the robot has it.
    circuit: Option<PowerCircuit>,
    /// The most a charger without the S50's circuit gives: its own limits, or
    /// any current up to the full pack's voltage.
    most: ChargeLimits,
    limits: ChargeLimits,
    contact: bool,
    /// Voltage, current and temperature.
    pack: [u16; 3],
}

impl Charger {
    /// The limits for a requested charge current.
    fn request(&mut self, charge_a: f64) {
        self.limits = match self.circuit {
            Some(_) => power::charger_steps(charge_a, self.most.voltage_v),
            None => ChargeLimits {
                charge_a: charge_a.clamp(0., self.most.charge_a),
                ..self.most
            },
        };
    }
}

pub(crate) struct IoBoard {
    robot: Arc<description::Robot>,
    charger: Option<Charger>,
    /// The sensor of each of the four receivers of the interface.
    slots: [Option<usize>; 4],
    cliff_adc: [u16; 4],
    wall: Option<u16>,
    /// The switches as the board last read them.
    switched: Switched,
    edges: Vec<IrEdge>,
    /// Every edge the last sample took, for firmware, which has no limit.
    pub taken: Vec<IrEdge>,
    winding_a: [f64; 2],
    /// Wheel duty and the other outputs, as the firmware last drove them.
    duty: [f64; 2],
    applied: Outputs,
}

/// A thousandth of full duty is the resolution of the interface.
fn resolved(duty: f64) -> f64 {
    let magnitude = (f64::from((duty.abs() * 1000.).round() as u32) / 1000.).min(1.0);
    if duty < 0.0 {
        -magnitude
    } else {
        magnitude
    }
}

impl IoBoard {
    pub(crate) fn new(robot: Arc<description::Robot>) -> Self {
        let charger = robot.charging.as_ref().map(|side| {
            let mut charger = Charger {
                circuit: robot.power_circuit.clone(),
                most: side.power.charger.unwrap_or(ChargeLimits {
                    charge_a: f64::MAX,
                    voltage_v: side.power.charged_v,
                    input_a: None,
                }),
                limits: ChargeLimits::default(),
                contact: false,
                pack: [0; 3],
            };
            charger.request(0.0);
            charger
        });
        let slots = floor::receivers(&robot);
        Self {
            robot,
            charger,
            slots,
            cliff_adc: [0; 4],
            wall: None,
            switched: Default::default(),
            edges: Vec::new(),
            taken: Vec::new(),
            winding_a: [0.0; 2],
            duty: [0.0; 2],
            applied: Outputs::default(),
        }
    }

    fn charge_enabled(&self) -> bool {
        self.applied.flags & io::CHARGE_ENABLE != 0
    }

    /// Apply the libraries' outputs from now on.
    pub(crate) fn drive(&mut self, duty: [f64; 2], out: &Outputs) {
        self.duty = duty;
        self.applied = *out;
        let enabled = self.charge_enabled();
        if let Some(charger) = &mut self.charger {
            charger.request(if enabled { out.charge_current_a } else { 0.0 });
        }
    }

    /// Take what the world reports happened.
    pub(crate) fn note(&mut self, world: &World, changes: Timed) {
        for (tick, change) in changes {
            match change {
                Change::Supply { contact } => {
                    if let (Some(charger), Some(charging)) = (&mut self.charger, &world.charging) {
                        charger.contact = contact;
                        charger.pack = charger
                            .circuit
                            .as_ref()
                            .map_or([0; 3], |c| c.pack(&charging.battery));
                    }
                }
                Change::Receiver { side, high } => {
                    self.edges.push(IrEdge {
                        tick,
                        receiver: side as u32,
                        level: high.into(),
                    });
                }
                _ => {}
            }
        }
        self.winding_a = world.motors.winding_a.unwrap_or(self.winding_a);
    }

    /// What the board shows now; takes the edges since the last one.
    pub(crate) fn sample(&mut self, world: &World, cliff: u8, cap: bool) -> io::Board {
        self.wall = world.wall.map(code).or(self.wall);
        self.cliff_adc = self.floor_codes(cliff.into());
        self.switched.wheel_drop = world.switches.lifted;
        self.switched.cap = cap || world.switches.cap();
        let view = self.view(world);
        self.taken.clear();
        self.taken.append(&mut self.edges);
        view
    }

    fn view(&self, world: &World) -> io::Board {
        let side = self.charger.as_ref().zip(world.charging.as_ref());
        board_view::view(Readings {
            cliff_adc: self.cliff_adc,
            wall_adc: self.wall.unwrap_or(0),
            wheel_current_a: self.winding_a,
            fan_tach_hz: world.motors.fan_hz,
            switched: Switched {
                bin_removed: !world.switches.fitted(Removable::DustBin),
                ..self.switched
            },
            charging_side: side.map(|(charger, charging)| ChargingSide {
                charging,
                contact: charger.contact,
                supply_on: self.charge_enabled(),
                ir_levels: charging.ir.levels(),
                pack: charger.pack,
            }),
        })
    }

    /// Finish a viewer's row, which the physics began, with what stands at the
    /// board's pins.
    pub(crate) fn complete(&self, world: &World, row: &mut RobotLiveV1) {
        if names::has_wall_sensor(&self.robot) {
            row.flags |= latest_io::HAS_WALL;
            if let Some(code) = world.wall.map(code).or(self.wall) {
                row.wall = code.into();
                row.flags |= latest_io::WALL_VALID;
            }
        }
        // Codes only where the firmware has one for every floor sensor.
        let coded = self.slots.iter().flatten().count();
        if description::board_wired(&self.robot) && coded == self.robot.floor_sensors().count() {
            row.cliff_adc = self.floor_codes(row.cliff);
            row.flags |= latest_io::CLIFF_ADC;
        }
        if let (Some(charger), Some(charging)) = (&self.charger, &world.charging) {
            row.flags |= charging.live_flags(charger.contact);
        }
    }

    /// The receivers' codes with `missing` floor bits. The emitters stay lit.
    fn floor_codes(&self, missing: u32) -> [u16; 4] {
        self.slots
            .map(|sensor| sensor.map_or(0, |i| floor::reading(missing & (1 << i) == 0, true)))
    }

    pub(crate) fn signals(&self, world: &World) -> Vec<names::Published> {
        let pulses = world.charging.as_ref().map_or([0; 3], |c| c.ir.falls);
        names::published(
            &self.robot,
            &self.view(world),
            world.motors.auxiliary,
            self.applied.led,
            pulses,
        )
    }
}

impl Driven for IoBoard {
    fn wheels(&self) -> [f64; 2] {
        self.duty
    }
    fn wheels_powered(&self) -> bool {
        true
    }
    fn cleaning(&self) -> [f64; 3] {
        let out = &self.applied;
        [
            resolved(out.fan).abs(),
            resolved(out.main_brush),
            resolved(out.side_brush),
        ]
    }
    fn fan_powered(&self) -> bool {
        self.applied.fan > 0.0
    }
    fn charger(&self) -> (ChargeLimits, bool) {
        let limits = self.charger.as_ref().map(|c| c.limits).unwrap_or_default();
        (limits, self.charge_enabled())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_library_gets_no_more_than_the_description_s_charger_gives() {
        let robot =
            description::Robot::parse(include_str!("../../../../robots/k10-plus/robot.sdf"))
                .unwrap();
        let mut board = IoBoard::new(Arc::new(robot));
        let flags = io::CHARGE_ENABLE;
        for (asked, given) in [(8.0, 1.3), (0.5, 0.5)] {
            board.drive(
                [0.0; 2],
                &Outputs {
                    flags,
                    charge_current_a: asked,
                    ..Outputs::default()
                },
            );
            assert_eq!(board.charger().0.charge_a, given);
        }
    }

    #[test]
    fn brush_and_fan_duty_is_resolved_to_a_thousandth() {
        let mut board = IoBoard::new(description::s50().clone());
        board.drive(
            [0.25, -0.25],
            &Outputs {
                fan: 0.4567,
                main_brush: -0.6124,
                side_brush: 1.7,
                ..Outputs::default()
            },
        );
        assert_eq!(board.cleaning(), [0.457, -0.612, 1.0]);
        assert_eq!((board.wheels(), board.fan_powered()), ([0.25, -0.25], true));
    }
}
