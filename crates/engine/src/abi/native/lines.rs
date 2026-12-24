// SPDX-License-Identifier: Apache-2.0
//! The lines of text that the desktop apps and the board's command line send,
//! as the commands of a session's loop, and the replies they are answered with.

use crate::{
    host::{Command, Commands, Done},
    physics::disturbances::Disturbance,
    processor::Inspected,
    robot_classes::roborock_s50::MapRequest,
    robot_classes::roborock_s50::linux::{self, Command as Line, Report, KEY_HOLD},
    processor::allwinner_r16::AP_CLOCK,
    session::*,
    tick,
};
use std::{
    collections::BTreeMap,
    io::Write,
    num::NonZeroU64,
    sync::mpsc::{self, Receiver, TryRecvError},
    time::Duration,
};

pub(super) struct Lines<L, W> {
    /// The next line, if one is there.
    lines: L,
    out: W,
    /// The floor sensors a fault may name.
    floors: Vec<String>,
    /// The slot whose processor `inspect` reads.
    inspected_slot: SlotId,
    map: MapRequest,
    /// The answer of an `inspect` still to be written.
    answer: Option<Receiver<Result<Inspected, String>>>,
    /// The number of each fault's line, by the ticket its input went with.
    faults: BTreeMap<u64, u64>,
    tickets: u64,
    started: bool,
    paused: bool,
    /// A `pause-at` given while paused, for the run that `resume` starts.
    deadline: Option<VirtualTime>,
}

impl<L: FnMut() -> Option<String>, W: Write> Lines<L, W> {
    pub(super) fn new(lines: L, out: W, floors: Vec<String>, inspected_slot: SlotId, map: MapRequest) -> Self {
        Self {
            lines,
            out,
            floors,
            inspected_slot,
            map,
            answer: None,
            faults: BTreeMap::new(),
            tickets: 0,
            started: false,
            paused: false,
            deadline: None,
        }
    }

    fn say(&mut self, report: Report) {
        // A reader that is gone takes the run with it at the board's next line.
        let _ = linux::apps_write(&mut self.out, &report);
    }

    fn refuse(&mut self, why: &str) {
        self.say(Report::Refused { why: why.into() });
    }

    fn inject(&mut self, when: Landing, input: Input) -> Command {
        self.tickets += 1;
        Command::Inject { id: self.tickets, injection: Injection { when, input } }
    }

    /// The command that `line` means, at `now`; `None` when the reply is all
    /// there is to do.
    fn command(&mut self, line: Line, now: VirtualTime) -> Option<Command> {
        Some(match line {
            Line::Quit => Command::Stop,
            Line::Trace(on) => Command::Trace(on),
            Line::Pause if self.paused => return None,
            Line::Pause => Command::Pause(PauseCause::Requested),
            Line::Resume if !self.paused => return None,
            Line::Resume => {
                self.paused = false;
                self.say(Report::Paused(false));
                Command::Run(RunUntil { deadline: self.deadline.take(), ..RunUntil::default() })
            }
            Line::PauseAt { ns } if self.paused => {
                self.deadline = Some(VirtualTime(ns));
                return None;
            }
            Line::PauseAt { ns } => Command::Run(RunUntil { deadline: Some(VirtualTime(ns)), ..RunUntil::default() }),
            Line::Key(key) => {
                let id = match key {
                    'A' => "start",
                    'B' => "dock",
                    _ => "spot",
                };
                self.inject(Landing::NextBoundary, Input::Button { id: id.into(), hold: KEY_HOLD })
            }
            Line::RobotMap(period) => {
                self.map.ask(period);
                self.say(Report::RobotMapEvery(period));
                return None;
            }
            Line::Fault { id, at_ns, spec } => {
                if Disturbance::from_spec(&spec, false, &[], &self.floors).is_err() {
                    self.refuse(linux::FAULT_USAGE);
                    return None;
                }
                let when = match at_ns.map(VirtualTime) {
                    Some(at) if at >= now => Landing::At(at),
                    _ => Landing::NextBoundary,
                };
                let command = self.inject(when, Input::Fault(spec));
                self.faults.insert(self.tickets, id);
                command
            }
            Line::Inspect(query) => {
                let (reply, answer) = mpsc::channel();
                self.answer = Some(answer);
                Command::Inspect { slot: self.inspected_slot.clone(), query, reply }
            }
            Line::Uart0 { bytes } => {
                let input = Input::Bus { channel: ChannelId("uart0".into()), bytes, spacing: None };
                self.inject(Landing::NextBoundary, input)
            }
        })
    }
}

impl<L: FnMut() -> Option<String>, W: Write> Commands for Lines<L, W> {
    fn try_next(&mut self, now: VirtualTime) -> Result<Command, TryRecvError> {
        // The run of the lines goes on until a line stops it.
        if !std::mem::replace(&mut self.started, true) {
            return Ok(Command::Run(RunUntil::default()));
        }
        if let Some(Ok(answer)) = self.answer.as_ref().map(Receiver::try_recv) {
            self.answer = None;
            self.say(Report::Inspected(answer));
        }
        loop {
            let line = (self.lines)().ok_or(TryRecvError::Empty)?;
            match linux::apps_command(&line) {
                None => {}
                Some(Err(why)) => self.refuse(&why),
                Some(Ok(line)) => {
                    if let Some(command) = self.command(line, now) {
                        return Ok(command);
                    }
                }
            }
        }
    }

    fn wait(&mut self, now: VirtualTime) -> Option<Command> {
        loop {
            if let Ok(command) = self.try_next(now) {
                return Some(command);
            }
            std::thread::sleep(Duration::from_millis(10));
        }
    }

    fn done(&mut self, done: Done) {
        match done {
            Done::Applied { id, at } => {
                if let Some(fault) = NonZeroU64::new(id).and_then(|id| self.faults.remove(&id.get())) {
                    self.say(Report::FaultApplied { id: fault, at_ns: at.0 });
                }
            }
            Done::DeadlineReached { at } => {
                self.say(Report::Deadline { ap_ticks: AP_CLOCK.cycles(tick::from_ns(at.0)) });
            }
            Done::Paused => {
                (self.paused, self.deadline) = (true, None);
                self.say(Report::Paused(true));
            }
            Done::Traced(on) => self.say(Report::Tracing(on)),
        }
    }
}

#[cfg(test)]
mod tests;
