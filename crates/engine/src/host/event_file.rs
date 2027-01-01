// SPDX-License-Identifier: Apache-2.0
//! The recording of a run: a line of JSON for what the session is, one for each
//! of its events, and one for how it ended. The command line and an app's run
//! write the same file.

use super::json;
use crate::session::*;
use std::{
    io::{self, Write},
    num::{NonZeroU64, NonZeroUsize},
};
use sweepersim_error::{Context, Error};

/// What a session whose events go to a file keeps of them: they need only
/// last until the next write, and a run of a whole night must not collect them.
pub const WRITTEN_EVENT_BYTES: NonZeroU64 = NonZeroU64::new(16 << 20).expect("not zero");

pub struct EventFile<W> {
    out: W,
    cursor: Option<Cursor>,
    written: u64,
    skipped: u64,
    /// An app's recording, which does not say when its views began to trace
    /// or ceased to.
    untraced: bool,
    /// Events left out, those of the host among them: the ones after them are
    /// numbered without them.
    left_out: u64,
}

/// How a session stood when its recording ended, asked while it was there.
pub struct Closing {
    pub info: Option<SessionInfo>,
    /// The whole run's times, and the latest second's.
    pub whole: Option<MetricsInterval>,
    pub last: Option<MetricsInterval>,
}

impl Closing {
    pub fn of(session: &dyn Session, key: SessionKey) -> Self {
        Self {
            info: session.info().ok(),
            whole: session.metrics(key, MetricsQuery::Run).ok(),
            last: session.metrics(key, MetricsQuery::Latest).ok(),
        }
    }
}

/// What a run came to: the exit code and message a recording ends with.
pub fn verdict(report: &StopReport, end: Option<VirtualTime>, skipped: u64) -> (i32, String) {
    // A run without an end is done when it is told to stop.
    let reached = match report.reason {
        StopReason::End | StopReason::Deadline => {
            end.is_none_or(|end| report.clock.committed >= end)
        }
        StopReason::Stopped => end.is_none(),
        _ => false,
    };
    match &report.reason {
        StopReason::Failed(error) => (3, format!("run failure: {error}")),
        _ if skipped > 0 => (
            3,
            format!("run failure: {skipped} events were evicted before they were written"),
        ),
        _ if reached => (0, "success".into()),
        reason => (
            1,
            format!("deadline not reached: {}", json::stop_reason(reason)),
        ),
    }
}

impl<W: Write> EventFile<W> {
    /// Begin the recording of the session `info` tells of.
    pub fn begin(out: W, info: &SessionInfo) -> io::Result<Self> {
        let config = &info.config;
        let header = json::Object::new()
            .str("record", "session")
            .int("id", info.key.id.serial())
            .int("generation", info.key.generation.0)
            .str("mode", json::mode(info.mode))
            .str("robot", &config.robot.id)
            .str("scene", &config.scene.asset.to_string_lossy())
            .opt("end_ns", config.end.map(|t| t.0.to_string()))
            .raw("pace", &json::pace(config.pace))
            .str(
                "coupling",
                if config.coupling == Coupling::Serial {
                    "serial"
                } else {
                    "parallel"
                },
            )
            .int("seed", config.seed)
            .raw("capabilities", &json::capabilities(&info.capabilities))
            .finish();
        let mut file = Self {
            out,
            cursor: None,
            written: 0,
            skipped: 0,
            untraced: false,
            left_out: 0,
        };
        writeln!(file.out, "{header}")?;
        Ok(file)
    }

    /// The recording of an app's run, which is that of the run untraced.
    pub(crate) fn untraced(self) -> Self {
        Self {
            untraced: true,
            ..self
        }
    }

    /// Write every event published since the last call, and show each to `seen`.
    pub fn take(
        &mut self,
        session: &dyn Session,
        key: SessionKey,
        mut seen: impl FnMut(&EventEntry),
    ) -> Result<(), Error> {
        loop {
            let query = EventQuery {
                since: self.cursor,
                from: None,
                before: None,
                filter: EventFilter::default(),
                limit: NonZeroUsize::new(4096).expect("not zero"),
                max_bytes: NonZeroUsize::new(64 << 20).expect("not zero"),
            };
            let page = session.events(key, query).context("reading events")?;
            self.skipped += page.skipped;
            for entry in &page.items {
                seen(entry);
                let host = matches!(entry.event, Event::Host(_));
                if host || self.untraced && matches!(entry.event, Event::Tracing(_)) {
                    self.left_out += 1;
                    continue;
                }
                let line = json::event(entry, entry.cursor.next - self.left_out);
                writeln!(self.out, "{line}").context("writing events")?;
                self.written += 1;
            }
            self.cursor = Some(page.next);
            if !page.more {
                return Ok(());
            }
        }
    }

    /// Write the registers of the processor in `slot` as `state` has them.
    pub fn registers(&mut self, slot: &SlotId, state: &CpuState) -> io::Result<()> {
        let mut registers = json::Object::new();
        for register in &state.registers {
            registers = registers.int(&register.name, register.value);
        }
        let record = json::Object::new()
            .str("record", "registers")
            .str("slot", &slot.0)
            .int("t_ns", state.at.0)
            .raw("registers", &registers.finish())
            .finish();
        writeln!(self.out, "{record}")
    }

    /// Events written, and events lost before they could be.
    pub fn counts(&self) -> (u64, u64) {
        (self.written, self.skipped)
    }

    /// Write the last line and close the file.
    pub fn end(
        mut self,
        key: SessionKey,
        closing: &Closing,
        report: Option<&StopReport>,
        (code, message): (i32, &str),
    ) -> io::Result<()> {
        let Closing { info, whole, last } = closing;
        let counted = |interval: &MetricsInterval| {
            let event_count = interval.event_count - self.left_out;
            json::metrics(&MetricsInterval {
                event_count,
                ..interval.clone()
            })
        };
        let summary = json::Object::new()
            .str("record", "summary")
            .int("id", key.id.serial())
            .str(
                "state",
                info.as_ref().map_or("unknown", |i| json::state(i.state)),
            )
            .opt("stop", report.map(json::stop))
            .num(
                "virtual_s",
                info.as_ref()
                    .map_or(0.0, |i| i.clock.committed.0 as f64 / 1e9),
            )
            .num(
                "wall_s",
                whole.as_ref().map_or(0.0, |m| m.wall_ns as f64 / 1e9),
            )
            .opt(
                "real_time_ratio",
                whole
                    .as_ref()
                    .and_then(|m| m.real_time_ratio)
                    .map(json::number),
            )
            .opt("run", whole.as_ref().map(counted))
            .opt("last_interval", last.as_ref().map(counted))
            .int("events_written", self.written)
            .int("events_skipped", self.skipped)
            .int("exit_code", code)
            .str("exit", message)
            .finish();
        writeln!(self.out, "{summary}")?;
        self.out.flush()
    }
}
