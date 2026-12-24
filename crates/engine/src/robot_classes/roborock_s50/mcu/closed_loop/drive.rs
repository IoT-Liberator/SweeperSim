// SPDX-License-Identifier: Apache-2.0
//! The bench's side of the loop: run the world, put what it shows at the pins,
//! and play the application processor's part where nothing else does.

use super::*;
use crate::processor::{Processor, Value};
use crate::{s50_wiring::outputs::Driven, world::{Change, Readings, Room}};

impl McuHalf {
    /// What the chip drives, for the world to ask.
    pub(crate) fn outputs<'a>(
        chip: &'a F103, pinout: &'a s50_wiring::pinout::Pinout, power: &'a Option<s50_wiring::power::PowerSection>,
    ) -> Driven<'a> {
        Driven { chip, pinout, power: power.as_ref() }
    }

    pub fn drive(&mut self, v: f32, w: f32) {
        if self.motion.is_none() {
            if self.power.is_none() { self.connect_power(); }
            s50_wiring::encoders::init(&mut self.chip, &self.pinout);
            s50_wiring::switches::restore(&mut self.chip, &self.pinout, &self.robot, &self.world.switches);
            let changes = self.world.start(self.ticks, &Self::outputs(&self.chip, &self.pinout, &self.power));
            self.show(changes);
            self.motion = Some(Motion::new(Wall::for_robot(&self.robot)));
        }
        self.motion.as_mut().unwrap().command = [v, w];
    }

    /// Attach a floor plan to the current chassis frame, also when the
    /// robot has already driven on the empty plane: the scene's `at` is
    /// where the robot stands now. Starts motion when there is none.
    /// `ground` is the geometry the scene names beside the grid.
    pub fn attach_scene(
        &mut self,
        (width, height, cell): (usize, usize, f64),
        grid: &str,
        at: [f64; 3],
        edge: Option<[f64; 4]>,
        ground: &crate::scene::geometry_files::GroundSpec,
    ) -> Result<(), String> {
        let room = self.world.survey(self.ticks, &Room { width, height, cell, at, grid, edge, ground })?;
        if self.motion.is_none() {
            self.drive(0.0, 0.0);
        }
        let changes = self.world.enter(self.ticks, room, &Self::outputs(&self.chip, &self.pinout, &self.power));
        self.show(changes);
        self.update_wall();
        Ok(())
    }

    /// After the board restarted. The robot goes on moving through the
    /// restart; the new board's inputs start at rest.
    pub fn restart_motion(&mut self) {
        let Some(old) = self.motion.take() else { return self.drive(0.0, 0.0) };
        if self.power.is_none() { self.connect_power(); }
        s50_wiring::encoders::init(&mut self.chip, &self.pinout);
        s50_wiring::switches::restore(&mut self.chip, &self.pinout, &self.robot, &self.world.switches);
        let changes = self.world.rewired(self.ticks, &Self::outputs(&self.chip, &self.pinout, &self.power));
        self.show(changes);
        let mut motion = Motion::new(Wall::for_robot(&self.robot));
        motion.pulses = old.pulses;
        motion.received = old.received;
        motion.reports = old.reports;
        self.motion = Some(motion);
        self.update_wall();
    }

    /// The wall receiver and the charging side share the analog switch.
    pub(crate) fn update_wall(&mut self) {
        let board = self.power.as_ref().zip(self.world.charging.as_ref());
        if let (Some(board), Some(m)) = (board, &mut self.motion) {
            m.wall.update(&mut self.chip, &self.pinout, &self.points, Some(board));
        }
    }

    /// Put what the world now shows at the chip's pins.
    pub(crate) fn show(&mut self, changes: Readings) {
        if changes.is_empty() {
            return;
        }
        let now = self.ticks;
        let inputs = |m: &Option<Motion>| m.as_ref().map(|m| (m.inputs.bumper(), m.inputs.cliff()));
        let mut before = inputs(&self.motion);
        for change in changes {
            match change {
                Change::Encoder { wheel, high } => {
                    let Some(m) = &mut self.motion else { continue };
                    // A board that restarted holds its inputs low; the disc
                    // may already be past a rising edge.
                    #[cfg(test)]
                    if m.unplug_encoder[wheel] { continue; }
                    if m.levels[wheel] != high {
                        m.levels[wheel] = high;
                        m.pulses[wheel] += u64::from(high);
                        s50_wiring::encoders::set_level(&mut self.chip, &self.pinout, wheel, high);
                        self.events.push([now, 6 + wheel as u64, high.into(), 0]);
                    }
                }
                Change::Bumper { side, closed } => {
                    if let Some(m) = &mut self.motion { m.inputs.set_bumper(side, closed); }
                    s50_wiring::switches::set_bumper(&mut self.chip, &self.pinout, side, closed);
                }
                Change::Floor { sensor, missing } => {
                    if let Some(m) = &mut self.motion { m.inputs.set_cliff(sensor, missing); }
                }
                Change::Wall { level } => {
                    if let Some(m) = &mut self.motion { m.wall.set(s50_wiring::code(level)); }
                }
                Change::CapPressed(pressed) => self.note(format!("cap compressed {pressed}")),
                Change::Contact(change) => {
                    use crate::sensors::switches_and_keys::Contact;
                    s50_wiring::switches::apply(&mut self.chip, &self.pinout, [change]);
                    match change.contact {
                        Contact::WheelDrop(side) => self.note(format!("wheel {side} lifted {}", change.asserted)),
                        Contact::BinOut => self.note(format!("bin removed {}", change.asserted)),
                        Contact::Cap | Contact::Key(_) => {}
                    }
                }
                Change::Supply { contact } => {
                    if let (Some(power), Some(charging)) = (&self.power, &self.world.charging) {
                        power.show(&mut self.chip, charging, contact);
                        if let Some(m) = &mut self.motion { m.wall.dirty = true; }
                    }
                }
                Change::Receiver { side, high } => {
                    if let Some(power) = &self.power { power.receive(&mut self.chip, side, high); }
                }
                Change::MotorSense(sense) => {
                    for (at, share) in self.pinout.currents.into_iter().zip(sense) {
                        self.chip.set(at, Value::Share(share));
                    }
                }
                Change::Tach(high) => self.chip.set(self.pinout.fan_tach, Value::Level(high)),
                // What was delivered before the span is noted on its own.
                Change::Span => {
                    self.note_inputs(before);
                    before = inputs(&self.motion);
                }
            }
        }
        self.note_inputs(before);
        if self.motion.as_ref().is_some_and(|m| m.wall.dirty) {
            self.update_wall();
        }
    }

    fn note(&mut self, text: String) {
        if let Some(m) = &mut self.motion {
            m.inputs.changes.push((self.ticks, text));
        }
    }

    /// Note how the bumper and floor inputs differ from `before`, and put the
    /// floor receivers' new readings at their pins.
    fn note_inputs(&mut self, before: Option<(u8, u8)>) {
        let (Some(m), Some((bumper, cliff))) = (&mut self.motion, before) else { return };
        if m.inputs.bumper() != bumper {
            let mask = m.inputs.bumper();
            m.inputs.changes.push((self.ticks, format!("bumpers  {} {}", mask & 1, mask >> 1)));
        }
        if m.inputs.cliff() != cliff {
            s50_wiring::floor::update(&mut self.chip, &self.pinout, &mut m.floor, m.inputs.ground());
            let missing = m.inputs.cliff();
            m.inputs.changes.push((
                self.ticks,
                format!(
                    "ADC  LF RF LB RB  {} {} {} {}",
                    missing & 1,
                    (missing >> 1) & 1,
                    (missing >> 2) & 1,
                    missing >> 3
                ),
            ));
        }
    }

    /// Run the world to the current tick and show what changed.
    pub fn advance_motion(&mut self, external: bool) {
        let now = self.ticks;
        let ready = self.ready.is_some();
        let changes = self.world.step(now, &Self::outputs(&self.chip, &self.pinout, &self.power));
        let span = changes.contains(&Change::Span);
        let resting = self.motion.is_none() && changes.iter().any(|c| matches!(c, Change::Supply { .. }));
        self.show(changes);
        if resting {
            // A body at rest shows the wall receiver nothing.
            if let Some(board) = self.power.as_ref().zip(self.world.charging.as_ref()) {
                Wall::for_robot(&self.robot).update(&mut self.chip, &self.pinout, &self.points, Some(board));
            }
        }
        let Some(m) = &mut self.motion else { return };
        s50_wiring::floor::update(&mut self.chip, &self.pinout, &mut m.floor, m.inputs.ground());
        // Real firmware initialization and speed commands. No Linux process.
        if !span || external || !ready {
            return;
        }
        let t = now - *m.controller.get_or_insert(now);
        let request = match t {
            n if n == 50 * PER_MS => Some(m.message(0xb0, b"sys_md\0\0")),
            n if n == 100 * PER_MS => Some(m.message(0xb1, &[255; 4])),
            n if n == 700 * PER_MS => Some(m.message(0x82, &[])),
            n if n >= 1100 * PER_MS && n % (20 * PER_MS) == 0 => {
                let [v, w] = m.command;
                Some(speed_command::speed_command(m.seq(), v, w, self.robot.pitch))
            }
            n if n % (100 * PER_MS) == 75 * PER_MS => Some(m.message(0xd3, &[0; 4])),
            _ => None,
        };
        if let Some(bytes) = request {
            self.enqueue(now, bytes);
        }
    }
}
