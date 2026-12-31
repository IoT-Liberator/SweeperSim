// SPDX-License-Identifier: Apache-2.0
//! SwitchBot K10+. Its one processor, an RK3308 running Linux, drives the
//! wheels and reads the sensors itself: this class runs it beside the body in
//! its room and carries values between the two, on the session's thread.
//!
//! Each slice ends where the body next has something to do by itself, so that
//! a change of the body reaches the chip's pins at its moment. A chip that the
//! host's hardware runs may stop a little later; what was due in between is
//! then applied at once.

use sweepersim_error::Error;
mod map;
mod pose;
mod radio;
mod session;
#[cfg(test)]
mod tests;
mod wiring;

use super::{
    library::{self, LibraryRobot},
    Class, ClassOptions, CommandLink, Processors, RunningRobot, SessionOption, Setup,
};
use crate::{
    description::Robot,
    observe::{latest_io, readouts::Readouts},
    physics::{disturbances::Disturbance, ImuSample},
    processor::{Happened, Level, Point, Processor, Value},
    sensors::{
        battery::ChargeLimits,
        imu, lidar,
        switches_and_keys::{Contact, ContactState},
    },
    session::{SlotId, SlotImage},
    tick,
    world::{Change, Outputs, Room, Timed, World},
};
use std::{collections::BTreeMap, sync::Arc};
use sweepersim_chip_rockchip_rk3308 as chip;
use wiring::Wiring;

pub(super) const CLASS: Class = Class {
    board: "k10_plus_mainboard",
    emulated: true,
    register_libraries: false,
    chip_id: false,
    takes,
    open,
    link,
    pin_channels: library::pin_channels,
    pair: None,
};

/// The radio processor's link to Linux, where the description wires it.
fn link(robot: &Robot) -> Option<CommandLink> {
    let (slot, _) = robot.wires.get(radio::WIRE)?.at.split_once(':')?;
    Some(CommandLink {
        commands: radio::COMMANDS,
        slot: slot.into(),
        console: format!("{slot}.{}", radio::WIRE),
    })
}

/// The one processor is virtualised: its body draws seeded noise and its
/// samples come at the interval asked for.
fn takes(_: &Robot, _: &BTreeMap<SlotId, SlotImage>) -> &'static [SessionOption] {
    &[SessionOption::Seed, SessionOption::SampleInterval]
}

fn open(setup: Setup) -> Result<Box<dyn RunningRobot>, Error> {
    if !matches!(setup.options, ClassOptions::None) {
        return Err(Error::fault(format!(
            "{} takes no option of a board with two processors",
            setup.robot().title()
        )));
    }
    Ok(match &setup.processors {
        Processors::Libraries(_) => Box::new(LibraryRobot::open(setup)?),
        Processors::Images { .. } => Box::new(session::Running::open(setup)?),
    })
}

/// The reference of the RK3308's converter, V: a full share of the motors'
/// sense.
const REFERENCE_V: f64 = chip::ADC_REFERENCE_MV as f64 / 1000.0;
/// How often the scanner's measurements are handed to the scanner's model.
const SCAN_STEP: u64 = 10 * tick::PER_MS;
/// How far the body's scanner head is ahead of the module's: the module sends a
/// point as it passes it, from what it was last handed, so the point has to be
/// measured a hand-over earlier; and the supply is noticed up to one late.
/// A point is then at most this old when it is sent.
const SCAN_LEAD: u64 = 2 * SCAN_STEP;

/// What the processor says about itself and its program.
#[derive(Debug, PartialEq)]
pub(crate) enum Told {
    /// A line of the program's console, without its end, and when that left.
    Console { at: u64, line: Vec<u8> },
    /// A line about the chip; `ends`: why the run cannot go on.
    Notice { line: String, ends: Option<String> },
    /// What a frame that the program sent to the radio processor says.
    Radio { at: u64, line: String },
}

/// Where the body stands in the room's frame: the axle's x, y and yaw, then
/// its height, roll and pitch.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Truth {
    pub pose: [f64; 3],
    pub z_roll_pitch: [f64; 3],
}

/// What the body's sensors last showed the chip.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Sensed {
    /// In the body's axes.
    pub accel: [f64; 3],
    pub gyro: [f64; 3],
    /// Rising edges of the wheels' encoders.
    pub pulses: [u64; 2],
    /// Signed speed of the tyres' rims, m/s, as of the latest span.
    pub rim: [f64; 2],
    pub bumpers: [bool; 2],
    /// A bit for each floor sensor without floor.
    pub cliff: u32,
}

/// The pack and the charger's side of the station.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Power {
    pub soc: f64,
    /// The station gives its supply.
    pub contact: bool,
    pub enabled: bool,
    pub charging: bool,
}

/// The K10+'s processor, wired into its body in a room.
pub(crate) struct SwitchbotK10Plus {
    chip: Box<dyn Processor>,
    wiring: Wiring,
    world: World,
    /// The measurement at each of the scanner's angles, mm; 0 for none.
    ranges: Vec<f64>,
    ranges_changed: bool,
    /// The bearing of bin 0 of the body's scanner, degrees clockwise from
    /// forward.
    phase_deg: f64,
    /// The scanner's turns a minute while it is supplied.
    rpm: f64,
    next_scan: u64,
    /// Where the head was as the module was supplied, while it is: see
    /// [`lidar::Table::start`].
    head_start: Option<(u64, u64)>,
    /// From the body's axes to the IMU's.
    mounting: imu::Mounting,
    truth: Truth,
    sensed: Sensed,
    /// The station's supply stands at the robot's contacts.
    contact: bool,
    floor_names: Vec<String>,
    /// Where an app reads the body.
    readouts: Arc<Readouts>,
    slices: u64,
    console: Vec<u8>,
    /// The stand-in for the radio processor, where the board wires it.
    radio: Option<radio::Radio>,
    happened: Vec<Happened>,
}

/// What the chip drives, as the body asks for it.
struct Driven<'a> {
    chip: &'a dyn Processor,
    wiring: &'a Wiring,
}

impl Driven<'_> {
    fn asserted(&self, level: Level) -> bool {
        self.chip.get(level.point) == Value::Level(level.active_high)
    }

    fn share(&self, point: Point) -> f64 {
        match self.chip.get(point) {
            Value::Share(share) => share,
            _ => 0.0,
        }
    }

    fn signed(&self, pwm: Point, forward: Level) -> f64 {
        let duty = self.share(pwm);
        if self.asserted(forward) {
            duty
        } else {
            -duty
        }
    }
}

impl Outputs for Driven<'_> {
    fn wheels(&self) -> [f64; 2] {
        let w = self.wiring;
        std::array::from_fn(|i| {
            if self.asserted(w.wheel_power[i]) {
                self.signed(w.wheel_pwm[i], w.wheel_direction[i])
            } else {
                0.0
            }
        })
    }
    fn wheels_powered(&self) -> bool {
        self.wiring
            .wheel_power
            .iter()
            .any(|&power| self.asserted(power))
    }
    fn cleaning(&self) -> [f64; 3] {
        let w = self.wiring;
        let fan = if self.fan_powered() {
            self.share(w.fan_pwm)
        } else {
            0.0
        };
        [
            fan,
            self.signed(w.brush_pwm[0], w.brush_direction[0]),
            self.signed(w.brush_pwm[1], w.brush_direction[1]),
        ]
    }
    fn fan_powered(&self) -> bool {
        self.asserted(self.wiring.fan_power)
    }
    /// The charger is enabled by a pin and takes its power from the station
    /// by itself: no switch of the board's stands before it.
    fn charger(&self) -> (ChargeLimits, bool) {
        let charge = self.wiring.charge;
        let enabled = self.asserted(self.wiring.charge_enable);
        (
            ChargeLimits {
                charge_a: if enabled { charge.charge_a } else { 0.0 },
                ..charge
            },
            true,
        )
    }
}

fn level(chip: &mut dyn Processor, at: Level, asserted: bool) {
    chip.set(at.point, Value::Level(asserted == at.active_high));
}

impl SwitchbotK10Plus {
    /// The robot switched off at time zero in `room`, `chip` the processor
    /// that its description calls `processor`, the pack at `charge`.
    pub(crate) fn open(
        robot: Arc<Robot>,
        mut chip: Box<dyn Processor>,
        processor: &str,
        room: &Room,
        charge: Option<f64>,
        readouts: Arc<Readouts>,
    ) -> Result<Self, Error> {
        let wiring = Wiring::resolve(&robot, chip.as_ref(), processor)?;
        let mut world = World::new(robot.clone());
        world.publish_to(readouts.clone());
        let surveyed = world.survey(0, room)?;
        if !surveyed.has_place_for(&robot) {
            return Err(Error::fault("scene start overlaps obstacle or boundary"));
        }
        let scanner = robot.scanner();
        let bins = scanner.bins as usize;
        // Every input rests until the body says otherwise.
        let w = &wiring;
        let radio = w.radio_link.map(radio::Radio::new);
        let switches = w
            .bumpers
            .iter()
            .chain(&w.keys)
            .chain(&w.wheel_drop)
            .chain(&w.dock_receivers)
            .chain(&w.resting);
        for &at in switches.chain([&w.dock_supply]) {
            level(chip.as_mut(), at, false);
        }
        for &(part, at) in &w.parts {
            level(chip.as_mut(), at, world.switches.part_state(part).asserted);
        }
        for &(point, floor_v, _) in &w.floor {
            chip.set(point, Value::Numbers(vec![floor_v]));
        }
        let mut class = Self {
            chip,
            wiring,
            world,
            ranges: vec![0.0; bins],
            ranges_changed: true,
            phase_deg: scanner.phase.to_degrees(),
            rpm: scanner.hz * 60.0,
            next_scan: 0,
            head_start: None,
            mounting: imu::Mounting::of(&robot),
            truth: Truth {
                pose: [room.at[0], room.at[1], room.at[2]],
                z_roll_pitch: [0.0; 3],
            },
            sensed: Sensed::default(),
            contact: false,
            floor_names: robot.floor_names(),
            readouts,
            slices: 0,
            console: Vec::new(),
            radio,
            happened: Vec::new(),
        };
        class.motion([0.0, 0.0, 9.806_65], [0.0; 3]);
        let driven = Driven {
            chip: class.chip.as_ref(),
            wiring: &class.wiring,
        };
        let mut changes = class.world.power_on(0, &driven);
        if let Some(soc) = charge {
            changes.extend(class.world.set_charge(soc, 0, &driven));
        }
        changes.extend(class.world.start(0, &driven));
        changes.extend(class.world.enter(0, surveyed, &driven));
        class.show(changes);
        class.show_pack_voltage();
        Ok(class)
    }

    pub(crate) fn now(&self) -> u64 {
        self.chip.now()
    }

    pub(crate) fn truth(&self) -> Truth {
        self.truth
    }

    pub(crate) fn sensed(&self) -> Sensed {
        self.sensed
    }

    pub(crate) fn power(&self) -> Option<Power> {
        let charging = self.world.charging.as_ref()?;
        Some(Power {
            soc: charging.battery.soc,
            contact: self.contact,
            enabled: Driven {
                chip: self.chip.as_ref(),
                wiring: &self.wiring,
            }
            .asserted(self.wiring.charge_enable),
            charging: charging.battery.cell_a > 0.0,
        })
    }

    pub(crate) fn floor_names(&self) -> Vec<String> {
        self.floor_names.clone()
    }

    /// Slices the chip has run.
    pub(crate) fn slices(&self) -> u64 {
        self.slices
    }

    /// The noise of a session's seed, from now on.
    pub(crate) fn reseed(&mut self, seed: u64) {
        self.world.reseed(seed);
    }

    /// The console's line still being written.
    pub(crate) fn unfinished_line(&mut self) -> Option<Vec<u8>> {
        (!self.console.is_empty()).then(|| std::mem::take(&mut self.console))
    }

    /// What running the chip has cost the host, for the run's closing account.
    pub(crate) fn account(&self) -> String {
        self.chip.report().line()
    }

    pub(crate) fn chip(&self) -> &dyn Processor {
        self.chip.as_ref()
    }

    /// The signed duty of the wheels as the chip drives them now.
    pub(crate) fn duty(&self) -> [f64; 2] {
        Driven {
            chip: self.chip.as_ref(),
            wiring: &self.wiring,
        }
        .wheels()
    }

    /// Run one slice, to `until` at most, and tell what the chip said, also
    /// when the slice failed. Where it stopped.
    pub(crate) fn run(&mut self, until: u64, out: &mut Vec<Told>) -> Result<u64, Error> {
        self.body_to(self.chip.now());
        let end = until.min(self.next_scan);
        let mark = if self.chip.sets_ahead() {
            self.hand_ahead(end)
        } else {
            end.min(self.world.next_event())
        };
        let mark = mark.max(self.chip.now() + 1).min(until);
        self.slices += 1;
        let ran = self
            .chip
            .begin(mark)
            .and_then(|_| self.chip.finish(&mut self.happened));
        self.tell(out);
        let now = ran?;
        self.body_to(now);
        self.publish_live();
        Ok(now)
    }

    /// Hold the Power (0) or Home (1) key for `ms`.
    pub(crate) fn press(&mut self, key: usize, ms: u64) {
        let changes = self.world.press_key(key, self.chip.now(), ms);
        self.show(changes);
    }

    /// Send the program a command of the phone app, as the radio processor
    /// would; the line that tells of it. A program that does not listen yet
    /// loses it.
    pub(crate) fn command(&mut self, id: &str) -> Result<String, Error> {
        let port = self
            .radio
            .as_ref()
            .ok_or_else(|| Error::fault("this robot takes no commands"))?
            .port;
        let payload =
            radio::payload(id).ok_or_else(|| Error::fault(format!("no command named {id}")))?;
        for byte in radio::frame(&payload) {
            self.chip.send(port, byte)?;
        }
        Ok(radio::to_robot(id, &payload))
    }

    /// Something physical: a fault or a hand.
    pub(crate) fn disturb(&mut self, disturbance: Disturbance) -> Result<(), Error> {
        match disturbance {
            Disturbance::Part { part, fitted } => {
                if self.wiring.part(part).is_none() {
                    return Err(Error::fault(part.absent()));
                }
                let driven = Driven {
                    chip: self.chip.as_ref(),
                    wiring: &self.wiring,
                };
                let changes = self.world.fit(self.chip.now(), part, fitted, &driven);
                self.show(changes);
            }
            Disturbance::Cap { .. } => {
                return Err(Error::fault(
                    "this robot has no switch under the scanner's cap",
                ))
            }
            Disturbance::Link { .. } | Disturbance::Halt { .. } => {
                return Err(Error::fault(
                    "this robot has one processor, and it cannot be halted",
                ))
            }
            other => self.world.disturb(other),
        }
        Ok(())
    }

    fn tell(&mut self, out: &mut Vec<Told>) {
        for happened in self.happened.drain(..) {
            match happened {
                Happened::Byte { at, port, byte } if port == self.wiring.console => {
                    if byte == b'\n' {
                        out.push(Told::Console {
                            at,
                            line: std::mem::take(&mut self.console),
                        });
                    } else if byte != b'\r' {
                        self.console.push(byte);
                    }
                }
                Happened::Byte { at, port, byte } => {
                    let radio = self.radio.as_mut().filter(|radio| radio.port == port);
                    if let Some(line) = radio.and_then(|radio| radio.hear(byte)) {
                        out.push(Told::Radio { at, line });
                    }
                }
                Happened::Notice { line, ends } => out.push(Told::Notice { line, ends }),
                _ => {}
            }
        }
    }

    /// Bring the body to `now`, each thing it does at its own moment.
    fn body_to(&mut self, now: u64) {
        loop {
            let next = self.world.next_event();
            let at = next.min(now);
            let driven = Driven {
                chip: self.chip.as_ref(),
                wiring: &self.wiring,
            };
            let changes = self.world.step(at, &driven);
            self.show(changes);
            if next >= now {
                break;
            }
        }
        self.scan(now);
    }

    /// Turn the scanner while the chip supplies it, and hand its model what
    /// the beam met.
    fn scan(&mut self, now: u64) {
        let supplied = Driven {
            chip: self.chip.as_ref(),
            wiring: &self.wiring,
        }
        .asserted(self.wiring.scanner_power);
        let rate = self.rpm;
        let bins = self.ranges.len();
        let step = 360.0 / bins as f64;
        // The module counts from its angle zero as it is supplied.
        self.head_start = supplied.then(|| {
            self.head_start.unwrap_or_else(|| {
                let zero = (self.wiring.scanner_zero - self.phase_deg) / step;
                let lead = rate / 60.0 * bins as f64 * SCAN_LEAD as f64 / tick::PER_SECOND as f64;
                (now, (zero + lead).round().rem_euclid(bins as f64) as u64)
            })
        });
        let rpm = if supplied { rate } else { 0.0 };
        self.world.turn_scanner(
            now,
            lidar::Table {
                driven: supplied,
                rpm,
                start: self.head_start,
            },
        );
        if now < self.next_scan {
            return;
        }
        self.next_scan = now + SCAN_STEP;
        let (pose, z_roll_pitch, rays) = self.world.observe(now);
        if let Some(pose) = pose {
            self.truth.pose = pose;
        }
        if let Some(z_roll_pitch) = z_roll_pitch {
            self.truth.z_roll_pitch = z_roll_pitch;
        }
        if supplied && !rays.is_empty() {
            self.readouts.posted.scan(&rays);
        }
        for ray in rays {
            // The beam's bearing, clockwise from forward, is the bin's.
            let degrees = self.phase_deg + ray.bin as f64 * step - self.wiring.scanner_zero;
            let at = (degrees.rem_euclid(360.0) / step).round() as usize % bins;
            let millimetres = if ray.blocked {
                0.0
            } else {
                ray.distance * 1000.0
            };
            self.ranges_changed |= self.ranges[at] != millimetres;
            self.ranges[at] = millimetres;
        }
        if std::mem::take(&mut self.ranges_changed) {
            self.chip.set(
                self.wiring.scanner_ranges,
                Value::Numbers(self.ranges.clone()),
            );
        }
    }

    /// Finish the row of the span under way with what the chip is shown. The
    /// body has no wall sensor and no codes of its floor sensors, and the row
    /// says nothing of either.
    fn publish_live(&mut self) {
        let Some(mut row) = self.world.take_live() else {
            return;
        };
        self.sensed.rim = row.rim;
        let body = self.sensed;
        row.pulses = body.pulses;
        row.bumper = u32::from(body.bumpers[0]) | u32::from(body.bumpers[1]) << 1;
        row.cliff = body.cliff;
        // The floor is told as floor or none, as a firmware library has it.
        (row.raw_gyro, row.raw_accel) = imu::bosch_raw(body.accel, body.gyro);
        row.flags |= latest_io::SIL | latest_io::IMU_VALID;
        if let Some(charging) = &self.world.charging {
            row.flags |= charging.live_flags(self.contact);
        }
        self.world.publish_live(row);
    }

    /// Hand the chip the pin changes before `end` that are settled, each with
    /// its moment, so that no slice has to end at them. The tick the next
    /// slice ends at, `end` at most.
    fn hand_ahead(&mut self, end: u64) -> u64 {
        let mut changes = Timed::new();
        let stop = self.world.take_settled(end, &mut changes);
        for (at, change) in changes {
            let (point, high) = self.pin_change(&change).expect("a level on a pin");
            self.chip.set_at(at, point, high);
        }
        stop
    }

    /// The level a change of the body puts on a pin, where that is all it
    /// does, and what of it the sensors show.
    fn pin_change(&mut self, change: &Change) -> Option<(Point, bool)> {
        let w = &self.wiring;
        Some(match *change {
            Change::Encoder { wheel, high } => {
                self.sensed.pulses[wheel] += u64::from(high);
                (w.encoders[wheel], high)
            }
            Change::Bumper { side, closed } => {
                self.sensed.bumpers[side] = closed;
                let at = w.bumpers[side];
                (at.point, closed == at.active_high)
            }
            Change::Receiver { side, high } => (w.dock_receivers[side].point, high),
            Change::Tach(high) => (w.fan_tach, high),
            _ => return None,
        })
    }

    /// Put each change of the body at the chip's pins and parts.
    fn show(&mut self, changes: Vec<Change>) {
        for change in changes {
            if let Some((point, high)) = self.pin_change(&change) {
                self.chip.set(point, Value::Level(high));
                continue;
            }
            let w = &self.wiring;
            let chip = self.chip.as_mut();
            match change {
                Change::Encoder { .. }
                | Change::Bumper { .. }
                | Change::Receiver { .. }
                | Change::Tach(_) => unreachable!("put on their pins above"),
                Change::Floor { sensor, missing } => {
                    self.sensed.cliff =
                        self.sensed.cliff & !(1 << sensor) | u32::from(missing) << sensor;
                    let (point, floor_v, dark_v) = w.floor[sensor];
                    chip.set(
                        point,
                        Value::Numbers(vec![if missing { dark_v } else { floor_v }]),
                    );
                }
                Change::Contact(ContactState { contact, asserted }) => match contact {
                    Contact::Key(i) => {
                        if let Some(&at) = w.keys.get(i) {
                            level(chip, at, asserted);
                        }
                    }
                    Contact::WheelDrop(i) => level(chip, w.wheel_drop[i], asserted),
                    Contact::Part(part) => {
                        if let Some(at) = w.part(part) {
                            level(chip, at, asserted);
                        }
                    }
                    Contact::Cap => {}
                },
                Change::MotorSense(sense) => {
                    for (point, share) in w.currents.into_iter().zip(sense) {
                        chip.set(point, Value::Numbers(vec![share * REFERENCE_V]));
                    }
                }
                Change::Supply { contact } => {
                    self.contact = contact;
                    level(chip, w.dock_supply, contact);
                    let station_v = self
                        .world
                        .charging
                        .as_ref()
                        .map_or(0.0, |c| c.battery.input_v);
                    let line_v = if contact {
                        station_v / w.dock_divider
                    } else {
                        w.dock_idle
                    };
                    chip.set(w.dock_voltage, Value::Numbers(vec![line_v]));
                    self.show_pack_voltage();
                }
                Change::Span => {
                    if let Some(ImuSample { accel, gyro, .. }) = self.world.imu() {
                        self.motion(accel, gyro);
                    }
                }
                Change::CapPressed(_) | Change::Wall { .. } => {}
            }
        }
    }

    /// What the IMU, as it is mounted, measures of the body's motion.
    fn motion(&mut self, accel: [f64; 3], gyro: [f64; 3]) {
        (self.sensed.accel, self.sensed.gyro) = (accel, gyro);
        let turned = |v| Value::Numbers(self.mounting.measures(v).to_vec());
        self.chip.set(self.wiring.imu_accel, turned(accel));
        self.chip.set(self.wiring.imu_gyro, turned(gyro));
    }

    /// The pack's voltage behind its divider.
    fn show_pack_voltage(&mut self) {
        if let Some(volts) = self.world.charging.as_ref().map(|c| c.battery.terminal_v) {
            self.chip.set(
                self.wiring.pack_voltage,
                Value::Numbers(vec![volts / self.wiring.pack_divider]),
            );
        }
    }
}
