// SPDX-License-Identifier: Apache-2.0
//! The parts around a firmware library that asked for the board I/O
//! extension: its outputs drive the station, pack, charger, motors and floor
//! receivers, and their values are what it reads.
use crate::{
    dock, physics, robot,
    s50_wiring::{code, floor, power::{self, PowerCircuit}},
    sensors::{
        board_view::{self, ChargingSide, Readings, Switched},
        battery::ChargeLimits,
        motors,
    },
};
use std::{collections::VecDeque, sync::Arc};
use crate::pins::{self as io, IrEdge, Outputs};
use crate::sil::names;

/// The charging side with the board's circuit around it, and what they last
/// showed.
struct LibraryCharging {
    charging: dock::Charging,
    /// The S50's circuit, where the robot has it.
    circuit: Option<PowerCircuit>,
    limits: ChargeLimits,
    contact: bool,
    /// Voltage, current and temperature.
    pack: [u16; 3],
}

impl LibraryCharging {
    /// The limits for a requested charge current.
    fn request(&mut self, charge_a: f64) {
        let voltage_v = self.charging.battery.cfg.charged_v;
        self.limits = match self.circuit {
            Some(_) => power::charger_steps(charge_a, voltage_v),
            None => ChargeLimits { charge_a: charge_a.max(0.), voltage_v, input_a: None },
        };
    }

    fn sample(&mut self, now: u64, motors_ma: f64, supply_on: bool) {
        self.contact = self.charging.sample(now, motors_ma, self.limits, supply_on);
        self.pack = self.circuit.as_ref().map_or([0; 3], |c| c.pack(&self.charging.battery));
    }
}

pub(crate) struct IoBoard {
    robot: Arc<robot::Robot>,
    power: Option<LibraryCharging>,
    feedback: motors::Feedback,
    /// The sensor of each of the four receivers of the interface.
    slots: [Option<usize>; 4],
    cliff_adc: [u16; 4],
    /// Station events the physics has computed ahead.
    queue: VecDeque<physics::Event>,
    wall: Option<u16>,
    pub switched: Switched,
    /// The physical cap, apart from the panel's switch input.
    cap_physical: bool,
    edges: Vec<IrEdge>,
    /// Every edge the last sample took, for firmware, which has no limit.
    pub taken: Vec<IrEdge>,
    ir_levels: [bool; 3],
    winding_a: [f64; 2],
    applied: Outputs,
    /// The `io::NO_*` bits of a robot that is not the S50's board.
    absent: u32,
}

impl IoBoard {
    pub(crate) fn new(robot: Arc<robot::Robot>, station: Option<&dock::Dock>, soc: Option<f64>) -> Self {
        let mut feedback = motors::Feedback::new(robot.clone(), 0);
        feedback.sample(&motors::Drive::default(), &motors::Load::default());
        let power = robot.charging.as_ref().map(|side| {
            let mut board = LibraryCharging {
                charging: dock::Charging::new(side.power.clone()),
                circuit: robot.power_circuit.clone(),
                limits: ChargeLimits { charge_a: 0., voltage_v: 0., input_a: None },
                contact: false,
                pack: [0; 3],
            };
            board.request(0.0);
            if let Some(soc) = soc {
                board.charging.battery.soc = soc;
            }
            board.sample(0, 0.0, false);
            board.charging.place(station);
            board.sample(0, 0.0, false);
            board
        });
        let mut absent = 0;
        if robot.topology() == crate::robot::Topology::Direct {
            absent = io::NO_CLIFF_ADC | io::NO_WALL_ADC | io::NO_SCANNER_MOTOR;
            for (missing, bit) in [
                (power.is_none(), io::NO_DOCK_IR),
                (robot.model.wheel_motor.is_none(), io::NO_CURRENTS),
                (robot.motor_feedback.is_none(), io::NO_FAN_TACH),
                (robot.switches.is_none(), io::NO_BIN_SWITCH),
                (robot.model.lds_cap_trigger.is_none(), io::NO_CAP_SWITCH),
            ] {
                if missing {
                    absent |= bit;
                }
            }
        }
        let slots = floor::slots(&robot);
        Self {
            robot,
            absent,
            power,
            feedback,
            slots,
            cliff_adc: [0; 4],
            queue: VecDeque::new(),
            wall: None,
            switched: Default::default(),
            cap_physical: false,
            edges: Vec::new(),
            taken: Vec::new(),
            ir_levels: [true; 3],
            winding_a: [0.0; 2],
            applied: Outputs::default(),
        }
    }

    /// The motor rail at this instant, V; a robot without a pack has its
    /// reference supply.
    pub(crate) fn supply_v(&self, motor: Option<robot::WheelMotor>) -> Option<f64> {
        motor.map(|m| self.power.as_ref().map_or(m.reference_v, |b| b.charging.battery.terminal_v))
    }

    fn charge_enabled(&self) -> bool {
        self.applied.flags & io::CHARGE_ENABLE != 0
    }

    /// Apply the library's outputs from now on.
    pub(crate) fn drive(&mut self, out: &Outputs) {
        self.applied = *out;
        let enabled = self.charge_enabled();
        if let Some(board) = &mut self.power {
            board.request(if enabled { out.charge_current_a } else { 0.0 });
        }
    }

    /// The motor drive of the applied outputs. A thousandth of full duty is
    /// the resolution of the interface.
    fn motor_drive(&self, wheels: [f64; 2]) -> motors::Drive {
        let out = &self.applied;
        let duty = |d: f64| (f64::from((d.abs() * 1000.).round() as u32) / 1000.).min(1.0);
        let signed = |d: f64| if d < 0.0 { -duty(d) } else { duty(d) };
        motors::Drive {
            wheels,
            cleaning: [duty(out.fan), signed(out.main_brush), signed(out.side_brush)],
            fan_powered: out.fan > 0.0,
        }
    }

    fn sample_pack(&mut self, now: u64) {
        let (enabled, load) = (self.charge_enabled(), self.feedback.load_ma);
        if let Some(board) = &mut self.power {
            board.sample(now, load, enabled);
        }
    }

    /// Integrate the pack up to the physics boundary `now`, before the
    /// physics takes the span that starts there.
    pub(crate) fn before_step(&mut self, now: u64) {
        self.advance(now);
        self.sample_pack(now);
    }

    /// Take what the step at `now` computed.
    pub(crate) fn after_step(&mut self, now: u64, duty: [f64; 2], reply: &physics::BoardStep) {
        let pack_v = self.power.as_ref().map(|b| b.charging.battery.terminal_v);
        if let Some(winding) = reply.winding_a {
            self.winding_a = winding;
        }
        let load = motors::Load { winding_a: reply.winding_a, pack_v, brush_contact: reply.brush_contact };
        let drive = self.motor_drive(duty);
        self.feedback.sample(&drive, &load);
        self.sample_pack(now);
        self.queue(&reply.events);
    }

    pub(crate) fn queue(&mut self, events: &[physics::Event]) {
        self.queue.extend(events.iter().copied().filter(|e| {
            matches!(e.signal, physics::Signal::Dock { .. } | physics::Signal::DockIr { .. } | physics::Signal::Cap { .. })
        }));
        self.queue.make_contiguous().sort_by_key(|e| e.tick);
    }

    /// Apply station events and receiver pulses through `now`, each at its
    /// own tick, noting the receivers' edges.
    pub(crate) fn advance(&mut self, now: u64) {
        loop {
            let event = self.queue.front().map(|e| e.tick).filter(|&t| t <= now);
            let pulse = self.power.as_ref().and_then(|b| b.charging.ir.next).filter(|&t| t <= now);
            let Some(at) = event.into_iter().chain(pulse).min() else { break };
            if event == Some(at) {
                let signal = self.queue.pop_front().expect("peeked").signal;
                match (signal, &mut self.power) {
                    (physics::Signal::Dock { seated, masks }, Some(board)) => {
                        board.charging.seated = seated;
                        board.charging.ir.receive(masks);
                        self.sample_pack(at);
                    }
                    (physics::Signal::DockIr { masks }, Some(board)) => board.charging.ir.receive(masks),
                    (physics::Signal::Cap { pressed }, _) => self.cap_physical = pressed,
                    _ => {}
                }
            }
            if let Some(board) = &mut self.power {
                board.charging.ir.drive(at);
                self.note_edges(at);
            }
        }
    }

    fn note_edges(&mut self, tick: u64) {
        let Some(board) = &self.power else { return };
        for (i, level) in board.charging.ir.levels().into_iter().enumerate() {
            if level != self.ir_levels[i] {
                self.ir_levels[i] = level;
                self.edges.push(IrEdge { tick, receiver: i as u32, level: level.into() });
            }
        }
    }

    /// What the board shows at `now`; takes the edges since the last one.
    pub(crate) fn sample(&mut self, cliff: u8, wall: Option<f64>, wheel_drop: [bool; 2], cap: bool) -> io::Board {
        self.wall = wall.map(code).or(self.wall);
        // The floor emitters stay lit.
        self.cliff_adc = self.slots.map(|sensor| sensor.map_or(0, |i| floor::reading(cliff & (1 << i) == 0, true)));
        self.switched.wheel_drop = wheel_drop;
        self.switched.cap = cap || self.cap_physical;
        let mut view = self.view();
        // Keep the newest edges if a step ever holds more than fit.
        self.taken.clear();
        self.taken.append(&mut self.edges);
        let skip = self.taken.len().saturating_sub(view.ir_edges.len());
        for (slot, edge) in view.ir_edges.iter_mut().zip(self.taken.iter().copied().skip(skip)) {
            *slot = edge;
            view.edge_count += 1;
        }
        view
    }

    fn view(&self) -> io::Board {
        let mut view = board_view::view(Readings {
            cliff_adc: self.cliff_adc,
            wall_adc: self.wall.unwrap_or(0),
            wheel_current_a: self.winding_a,
            fan_tach_hz: self.feedback.fan_hz,
            switched: self.switched,
            charging_side: self.power.as_ref().map(|board| ChargingSide {
                charging: &board.charging,
                contact: board.contact,
                supply_on: self.charge_enabled(),
                ir_levels: board.charging.ir.levels(),
                pack: board.pack,
            }),
        });
        if self.absent != 0 {
            view.flags |= self.absent;
            if self.absent & io::NO_CLIFF_ADC != 0 {
                view.cliff_adc = [0; 4];
            }
            if self.absent & io::NO_WALL_ADC != 0 {
                view.wall_adc = 0;
            }
            if self.absent & io::NO_CURRENTS != 0 {
                view.wheel_current_a = [0.0; 2];
            }
            if self.absent & io::NO_FAN_TACH != 0 {
                view.fan_tach_hz = 0;
            }
        }
        view
    }

    pub(crate) fn signals(&self) -> Vec<names::Published> {
        let pulses = self.power.as_ref().map_or([0; 3], |b| b.charging.ir.falls);
        names::published(&self.robot, &self.view(), self.feedback.auxiliary, self.applied.led, pulses)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brush_and_fan_duty_is_resolved_to_a_thousandth() {
        let mut board = IoBoard::new(robot::s50().clone(), None, None);
        board.drive(&Outputs { fan: 0.4567, main_brush: -0.6124, side_brush: 1.7, ..Outputs::default() });
        let drive = board.motor_drive([0.25, -0.25]);
        assert_eq!(drive.cleaning, [0.457, -0.612, 1.0]);
        assert_eq!((drive.wheels, drive.fan_powered), ([0.25, -0.25], true));
    }
}
