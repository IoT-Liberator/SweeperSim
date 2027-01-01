// SPDX-License-Identifier: Apache-2.0
//! The robots: one class for each model. A class puts the model's body in a
//! room, starts the engines that run its firmware and carries values between
//! the two. [`class_of`] chooses the class by the board a description names; a
//! session drives the robot it opens through [`RunningRobot`].

use sweepersim_error::Error;
mod board_run;
mod custom;
mod image_lock;
pub(crate) mod library;
mod library_map;
mod mijia_g1;
pub(crate) mod roborock_s50;
mod roborock_s6_pure;
mod switchbot_k10_plus;
#[cfg(test)]
mod tests;

pub(crate) use board_run::BoardRun;
pub(crate) use library::clock as library_clock;

/// The keys of the panel as firmware libraries and the S50 have them.
pub(crate) const PANEL_BUTTONS: [&str; 3] = ["start", "dock", "spot"];

/// The buttons of a session whose one processor runs its own image: the keys
/// Power, which starts a cleaning, and Home.
pub(crate) const IMAGE_BUTTONS: [&str; 2] = ["start", "dock"];

use crate::{
    description::Robot,
    library_runner::engine::LibrarySet,
    observe::{readouts::Readouts, telemetry::Recorder},
    processor::{Inspect, Inspected},
    scene::command::SceneSpec,
    session::{
        Capabilities, Event, Injection, Input, LocalTicks, Milestone, Observation, Pace,
        RobotCommand, SceneState, SessionError, SlotId, SlotImage, StampTiming, VirtualTime,
    },
};
use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

/// Why an emulated MCU does not take another kind of image.
pub(crate) const RAW_MCU_IMAGE_ONLY: &str =
    "the emulated MCU loads a raw flash image today; ELF and HEX are not wired yet";

/// What fills a robot's processors.
#[derive(Clone)]
pub(crate) enum Processors {
    /// Firmware libraries in their places.
    Libraries(LibrarySet),
    /// The chips themselves, emulated or virtualised, each running its image.
    Images {
        robot: Arc<Robot>,
        images: BTreeMap<String, SlotImage>,
        /// The seed of the body's noise.
        seed: u64,
    },
}

/// What an app asks of a run while it goes: the robot's map every so many
/// virtual seconds, or no more.
#[derive(Clone, Default)]
pub(crate) struct MapRequest(Arc<Mutex<Option<Option<f64>>>>);

impl MapRequest {
    pub(crate) fn ask(&self, period: Option<f64>) {
        *self.0.lock().unwrap_or_else(|e| e.into_inner()) = Some(period);
    }

    /// What was asked since the last look.
    pub(crate) fn take(&self) -> Option<Option<f64>> {
        self.0.lock().unwrap_or_else(|e| e.into_inner()).take()
    }
}

/// What a session gives its robot.
pub(crate) struct Setup {
    pub processors: Processors,
    pub scene: SceneSpec,
    /// The tick at which the run ends, if it does.
    pub end: Option<u64>,
    /// Ground-truth and actuator samples are published at this interval.
    pub sample_ms: u64,
    /// How an ARM64 processor is to be run.
    pub cpu: sweepersim_cpu::Choice,
    /// Where the session was told the processor emulator is.
    pub shim_dir: Option<std::path::PathBuf>,
    pub scene_state: Arc<SceneState>,
    /// Where the robot's physics publishes what a viewer reads.
    pub readouts: Arc<Readouts>,
    pub battery_soc: Option<f64>,
    pub trace: bool,
    /// Where telemetry is recorded.
    pub telemetry: Option<Recorder>,
    /// Where an app asks for the robot's own map.
    pub map_request: MapRequest,
    /// The wall-clock pace asked for, for a robot that holds it by itself.
    pub pace: Pace,
    /// Presses the robot makes by itself at their time, with their tickets:
    /// those its session's capabilities let be asked for before the start.
    pub scheduled: Vec<(u64, Injection)>,
    /// What only one class takes; the others refuse it.
    pub options: ClassOptions,
}

#[derive(Default)]
pub(crate) enum ClassOptions {
    #[default]
    None,
    EmulatedPair(BoardRun),
}

impl Setup {
    /// A run with no set end, no battery level, nothing recorded or asked for
    /// and only what every class takes; a caller overrides what differs.
    pub(crate) fn new(
        processors: Processors,
        scene: SceneSpec,
        scene_state: Arc<SceneState>,
        readouts: Arc<Readouts>,
        sample_ms: u64,
    ) -> Self {
        Self {
            processors,
            scene,
            end: None,
            sample_ms,
            cpu: Default::default(),
            shim_dir: None,
            scene_state,
            readouts,
            battery_soc: None,
            trace: false,
            telemetry: None,
            map_request: Default::default(),
            pace: Pace::Maximum,
            scheduled: Vec::new(),
            options: Default::default(),
        }
    }

    /// The description of the robot that runs.
    pub(crate) fn robot(&self) -> &Arc<Robot> {
        match &self.processors {
            Processors::Libraries(library_set) => &library_set.robot,
            Processors::Images { robot, .. } => robot,
        }
    }
}

/// Something that happened in a robot: when, how exactly that is known, and the
/// ticks of the processor's own clock where it has one.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Happening {
    pub time: VirtualTime,
    pub timing: StampTiming,
    pub local: Option<LocalTicks>,
    /// The slot of the processor it came out of, as the robot's description
    /// calls it; none for what no processor did. Whoever owns the processor
    /// says it: a processor does not know its own name.
    pub slot: Option<SlotId>,
    pub event: Event,
}

impl Happening {
    /// At a moment known exactly, with no processor's clock beside it.
    pub(crate) fn at(time: VirtualTime, event: Event) -> Self {
        Self {
            time,
            timing: StampTiming::Exact,
            local: None,
            slot: None,
            event,
        }
    }

    /// The same, as what came out of the processor in `slot`.
    pub(crate) fn of(self, slot: &SlotId) -> Self {
        Self {
            slot: Some(slot.clone()),
            ..self
        }
    }
}

/// Where one `advance` stopped, in the simulator's ticks.
pub(crate) struct Advanced {
    pub now: u64,
    /// Observers are due a look at this moment.
    pub show: bool,
    /// An input the robot was to apply by itself and could not: its ticket
    /// and why.
    pub refused: Option<(u64, String)>,
}

/// Why an input did not take effect.
#[derive(Debug)]
pub(crate) enum InputError {
    /// It is not taken, and nothing changed.
    Refused(SessionError),
    /// The robot failed while it took it: the run cannot go on.
    Failed(Error),
}

impl InputError {
    /// Refused: this robot has no such input.
    pub(crate) fn refused(detail: impl Into<String>) -> Self {
        Self::Refused(SessionError::Unsupported {
            operation: "inject",
            detail: detail.into(),
        })
    }
}

/// A robot as it stands.
pub(crate) struct Observed {
    pub observation: Observation,
    /// The values of its board and of its processors' link.
    pub signals: Vec<(String, f64)>,
    pub counters: Vec<(String, u64)>,
}

/// A robot that runs. It is made on the thread that drives it and stays there.
pub(crate) trait RunningRobot {
    /// The grid on which inputs land and runs end, in ticks. It never changes.
    fn step(&self) -> u64;
    /// How many of `milestone` there have been.
    fn count(&self, _milestone: Milestone) -> u64 {
        0
    }
    /// A run begins that waits for the next `milestone`: bring it about, and
    /// return the count to go past.
    fn seek(&mut self, milestone: Milestone) -> u64 {
        self.count(milestone)
    }
    /// Go on, by one step at least and to `until` at most; a sleeping chip may
    /// pass `until`, never the end in [`Setup`]. `out` holds what happened,
    /// also when this fails.
    fn advance(&mut self, until: u64, out: &mut Vec<Happening>) -> Result<Advanced, Error>;
    /// Apply `input` now, or with `ending` end one that had a duration; the
    /// tick at which it ends by itself, if it does. `out` holds what it made
    /// happen, also on failure.
    fn input(
        &mut self,
        input: &Input,
        ending: bool,
        out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError>;
    /// Tell what is held back to be told later: what happened while the robot
    /// was made, events gathered in batches. Asked before the session says the
    /// robot is loaded, when a run stops and before tracing goes off.
    fn settle(&mut self, _out: &mut Vec<Happening>) {}
    fn trace(&mut self, on: bool);
    /// A chip stopped on a fault and the robot does not run on: the run pauses.
    fn halted(&self) -> bool {
        false
    }
    /// All values as they stand. Changes nothing.
    fn observe(&self) -> Observed;
    /// Read an emulated processor without changing it.
    fn inspect(&mut self, slot: &SlotId, what: Inspect) -> Result<Inspected, Error>;
    /// The run is over or has failed: what was still under way. An error: what
    /// could not be closed, and with it the run failed.
    fn finish(&mut self, out: &mut Vec<Happening>) -> Result<(), Error>;
}

/// An option of a session that only some of what can run takes. A session in
/// which nothing reads one refuses it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SessionOption {
    /// The seed of the body's noise.
    Seed,
    /// How often ground-truth and actuator samples are published.
    SampleInterval,
    /// The stand-in on the link of an MCU without its Linux processor.
    StandIn,
    /// Two chips taking turns instead of running beside each other.
    SerialCoupling,
    /// The guest code a slice of an emulated Linux buys.
    Speed,
    /// The phone app's "Map saving" of an emulated Linux.
    MapSaving,
    /// The record of what an emulated Linux receives.
    SlamRecording,
    /// The magnetic field an emulated Linux reads.
    MagneticField,
    /// The sensor view and the free deadlines of a test bench.
    BoardAccess,
    /// The one press an emulated Linux is given before its start.
    TimedPress,
    /// The file of an emulated Linux chip's ID.
    ChipId,
    /// Emulating or virtualising a processor that can be run either way.
    Cpu,
}

/// The serial link to a processor that the class stands in for, over which a
/// run of a flash image takes commands.
pub(crate) struct CommandLink {
    pub commands: &'static [RobotCommand],
    /// The slot of the processor that the link's wire names.
    pub slot: String,
    /// The channel of the console that shows what goes over the link.
    pub console: String,
}

/// The [`Class::link`] of a robot that takes no commands.
pub(crate) fn no_link(_: &Robot) -> Option<CommandLink> {
    None
}

/// The sessions of a board's emulated Linux processor and MCU: what they
/// implement, with both chips or with the MCU alone.
pub(crate) struct EmulatedPair {
    pub capabilities: fn(&Robot, Option<VirtualTime>) -> Capabilities,
    pub motion_alone: fn(&Robot, &SlotImage, bool) -> Capabilities,
}

/// What the program knows of a model: the one place that chooses by a board.
pub(crate) struct Class {
    /// The `sim:board` of its descriptions.
    pub board: &'static str,
    /// Its chips are emulated here.
    pub emulated: bool,
    /// A register library can take an emulated processor's place.
    pub register_libraries: bool,
    /// Its emulated Linux chip has an ID of its own.
    pub chip_id: bool,
    /// What a session of the board's own processors takes, given the robot
    /// and what fills its slots. Sessions of firmware libraries are alike
    /// on every board ([`library::TAKES`]).
    pub takes: fn(&Robot, &BTreeMap<SlotId, SlotImage>) -> &'static [SessionOption],
    pub open: fn(Setup) -> Result<Box<dyn RunningRobot>, Error>,
    /// The command link of a robot of this description, if it has one.
    pub link: fn(&Robot) -> Option<CommandLink>,
    /// The names of the channels its pin rows number from 1, for this robot.
    pub pin_channels: fn(&Robot) -> Vec<String>,
    /// For a board whose Linux processor and MCU are both emulated here.
    pub pair: Option<&'static EmulatedPair>,
}

const CLASSES: [&Class; 4] = [
    &roborock_s50::CLASS,
    &roborock_s6_pure::CLASS,
    &mijia_g1::CLASS,
    &switchbot_k10_plus::CLASS,
];

/// The class of `board`; a board that no class knows, or none, runs firmware
/// libraries.
pub(crate) fn class_of(board: Option<&str>) -> &'static Class {
    CLASSES
        .into_iter()
        .find(|class| Some(class.board) == board)
        .unwrap_or(&custom::CLASS)
}

/// The emulated pair of `robot`'s board, where it has one.
pub(crate) fn emulated_pair(robot: &Robot) -> Option<&'static EmulatedPair> {
    class_of(robot.board.as_deref()).pair
}
