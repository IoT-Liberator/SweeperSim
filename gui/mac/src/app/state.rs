// SPDX-License-Identifier: Apache-2.0
//! Where the app stands, in plain numbers, as `sweepersim_app_state`.
use super::{said::Said, App, Gap};
use sweepersim_gui_shared::{channels::Source, choices, Session};

pub const BUSY: u32 = 1;
pub const STARTING: u32 = 2;
pub const RUNNING: u32 = 4;
pub const PAUSED: u32 = 8;
pub const STOPPING: u32 = 16;
pub const STEPPING: u32 = 32;
pub const AWAITING: u32 = 64;
pub const BENCH: u32 = 128;
pub const BOARD: u32 = 256;
pub const TAKES_SPEED: u32 = 512;
pub const TAKES_STEP: u32 = 1024;
pub const GAP: u32 = 2048;
pub const LAGGING: u32 = 4096;
pub const CLOSED: u32 = 8192;
pub const POSE: u32 = 16384;

/// The channel numbers, 0 for none included.
pub const CHANNELS: usize = Source::ALL.len() + 1;

#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
pub struct State {
    pub run: u64,
    pub flags: u32,
    pub reserved: u32,
    pub tick: u64,
    pub speed_asked: f64,
    pub speed_reached: f64,
    pub gap_ms: f64,
    pub lamp_pct: f64,
    pub pose: [f64; 3],
    pub transfers: [u64; CHANNELS],
    pub said_revision: u64,
    pub consoles_revision: u64,
    pub live_revision: u64,
    pub physics_revision: u64,
    pub map_revision: u64,
    pub scan_revision: u64,
    pub trail_revision: u64,
    pub soft_revision: u64,
    pub cloud_list: u64,
    pub cloud_points: u64,
    pub counters_revision: u64,
    pub registers_revision: u64,
    pub gaps_revision: u64,
    pub samples_lost: u64,
    pub events_lost: u64,
}

/// The revisions that the handle counts itself, and what each was last counted
/// from. They only grow, also from one run to the next.
#[derive(Default)]
pub(super) struct Seen {
    said: u64,
    consoles: u64,
    console_marks: [(u64, usize); 2],
    physics: u64,
    physics_stats: (u32, u64, u64),
    /// The run's own count of its gaps, as it was when they were last copied.
    gaps: u64,
}

impl Seen {
    pub(super) fn new_run(&mut self) {
        self.consoles += 1;
        self.console_marks = Default::default();
        self.physics_stats = Default::default();
        self.gaps = 0;
    }
}

impl App {
    /// Word the run and count what has changed since the last time.
    pub(super) fn note(&mut self) {
        let said = Said::of(&self.host, self.run.as_ref());
        if said != self.said {
            self.said = said;
            self.seen.said += 1;
        }
        let Some(run) = &self.run else { return };
        let marks = [run.console_mark(false), run.console_mark(true)];
        if marks != self.seen.console_marks {
            self.seen.console_marks = marks;
            self.seen.consoles += 1;
        }
        let stats = run.motion.stats();
        let stats = (stats.count, stats.last, stats.sequence);
        if stats != self.seen.physics_stats {
            self.seen.physics_stats = stats;
            self.seen.physics += 1;
        }
        let (gaps, revision) = run.gaps();
        if revision != self.seen.gaps {
            self.seen.gaps = revision;
            self.gaps.clear();
            self.gaps.extend(gaps.iter().map(|&(from, to)| Gap {
                from,
                to: to.unwrap_or(u64::MAX),
            }));
        }
    }

    pub(super) fn state(&self) -> State {
        let run = self.run.as_ref();
        let mut state = State {
            speed_asked: choices::speeds()[self.host.speed()],
            speed_reached: -1.,
            lamp_pct: -1.,
            said_revision: self.seen.said,
            consoles_revision: self.seen.consoles,
            physics_revision: self.seen.physics,
            ..State::default()
        };
        let set = |flags: &mut u32, bit, on: bool| *flags |= if on { bit } else { 0 };
        set(&mut state.flags, BUSY, self.host.busy(run));
        set(&mut state.flags, STARTING, self.host.starting());
        set(&mut state.flags, CLOSED, self.host.closed(run));
        if let Some(run) = run {
            state.run = self.runs;
            fill(&mut state, run, set);
        }
        state
    }
}

/// What `state` tells of a run that is there.
fn fill(state: &mut State, run: &Session, set: impl Fn(&mut u32, u32, bool)) {
    let goes_on = run.running();
    let bench = run.config.bench();
    let progress = run.progress();
    let flags = &mut state.flags;
    set(flags, RUNNING, goes_on);
    set(flags, PAUSED, goes_on && run.paused);
    set(flags, STOPPING, goes_on && run.stopping);
    set(flags, STEPPING, goes_on && run.step_under_way());
    set(flags, AWAITING, goes_on && run.awaiting);
    set(flags, BENCH, bench);
    set(flags, BOARD, run.config.board());
    set(flags, TAKES_SPEED, run.controls.pace);
    set(flags, TAKES_STEP, run.controls.step);
    use sweepersim_engine::host::{PROGRESS_GAP, PROGRESS_LAGGING};
    let gap = progress.flags & PROGRESS_GAP != 0;
    set(flags, GAP, gap);
    set(
        flags,
        LAGGING,
        gap && progress.flags & PROGRESS_LAGGING != 0,
    );
    // The MCU alone tells where it stands in its own row.
    let pose = if bench {
        (run.live.sequence > 0).then_some(run.live.pose)
    } else {
        Some(run.truth()).filter(|t| t.sequence > 0).map(|t| t.pose)
    };
    set(flags, POSE, pose.is_some());
    state.pose = pose.unwrap_or_default();
    state.tick = run.ticks();
    state.speed_asked = run.speed;
    state.speed_reached = run.reached().unwrap_or(-1.);
    state.gap_ms = if gap { progress.gap_ms } else { 0. };
    state.lamp_pct = run.lamp().unwrap_or(-1.);
    for source in Source::ALL {
        state.transfers[source as usize] = run.transferred(source);
    }
    let revisions = run.revisions;
    state.live_revision = revisions.live;
    state.map_revision = run.map.revision;
    state.scan_revision = revisions.scan;
    state.trail_revision = revisions.trail;
    state.soft_revision = revisions.soft;
    state.cloud_list = run.cloud.points.began;
    state.cloud_points = run.cloud.points.len() as u64;
    state.counters_revision = revisions.counters;
    state.registers_revision = revisions.registers;
    state.gaps_revision = run.gaps().1;
    (state.samples_lost, state.events_lost) = run.lost();
}
