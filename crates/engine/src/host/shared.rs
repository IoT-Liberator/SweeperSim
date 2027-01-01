// SPDX-License-Identifier: Apache-2.0
//! What the owner thread publishes of a session and its handle reads: the
//! status, the events, the run's measured speed and how a run ends.

use super::{handle::initial_observation, pulse::Pulse, store::EventStore};
use crate::messages::Message;
use crate::robot_classes::Happening;
use crate::session::*;
use crate::waits::Watch;
use std::{
    collections::{BTreeMap, VecDeque},
    sync::{Arc, Condvar, Mutex, MutexGuard},
    time::{Duration, Instant},
};

/// Run-rate bookkeeping. Wall quantities are diagnostics only.
#[derive(Default)]
pub(crate) struct Metrics {
    active: Duration,
    running_since: Option<Instant>,
    pub pace_wait: Duration,
    /// (virtual ns, active wall ns) samples, oldest first.
    pub samples: VecDeque<(u64, u64)>,
    /// The (virtual ns, active wall ns) at the last start, resume or change of
    /// pace: the latest speed is measured from what the run did after it.
    measured_from: (u64, u64),
    pub counters: Vec<(String, u64)>,
}

impl Metrics {
    pub(super) fn active_ns(&self) -> u64 {
        let running = self
            .running_since
            .map_or(Duration::ZERO, |since| since.elapsed());
        (self.active + running).as_nanos() as u64
    }

    pub(crate) fn running(&mut self, on: bool) {
        match (on, self.running_since) {
            (true, None) => {
                self.measure_anew();
                self.running_since = Some(Instant::now());
            }
            (false, Some(since)) => {
                self.active += since.elapsed();
                self.running_since = None;
            }
            _ => {}
        }
    }

    /// The sample the latest speed is measured from: the newest that is
    /// [`LATEST_WALL_NS`] old, of those in which the run has advanced since
    /// the measure began. Without one there is no figure yet, so that what a
    /// run takes to start is not held against its speed.
    pub(super) fn latest_base(&self, (virtual_ns, wall_ns): (u64, u64)) -> Option<(u64, u64)> {
        let (from_virtual, from_wall) = self.measured_from;
        let found = self.samples.iter().rev().find(|(v, w)| {
            *v > from_virtual && *w > from_wall && *v < virtual_ns && *w + LATEST_WALL_NS <= wall_ns
        });
        found.copied()
    }

    pub(crate) fn measure_anew(&mut self) {
        let reached = self.samples.back().map_or(0, |(v, _)| *v);
        self.measured_from = (reached, self.active_ns());
    }

    pub(crate) fn sample(&mut self, virtual_ns: u64) {
        let wall = self.active_ns();
        if self.samples.back().is_some_and(|(v, _)| *v > virtual_ns) {
            return;
        }
        self.samples.push_back((virtual_ns, wall));
        if self.samples.len() > 4096 {
            self.samples.pop_front();
        }
    }
}

pub(crate) struct Status {
    pub key: SessionKey,
    pub state: SessionState,
    pub clock: Clock,
    pub last_stop: Option<StopReport>,
    pub run: Option<u64>,
    pub runs: VecDeque<(u64, StopReport)>,
    pub next_run: u64,
    pub injections: BTreeMap<u64, InjectionStatus>,
    pub next_injection: u64,
    pub observation: Arc<Observation>,
    pub metrics: Metrics,
    pub pace: Pace,
    pub trace: bool,
    /// The owner has finished; nothing more will be published.
    pub finished: bool,
    /// A Stop waits for the session.
    pub stop_asked: bool,
    /// Destroyed by its host: every handle is invalid.
    pub destroyed: bool,
}

pub(crate) struct Shared {
    pub status: Mutex<Status>,
    pub changed: Condvar,
    pub store: Mutex<EventStore>,
    /// Beats whenever a reader may find something new.
    pub pulse: Pulse,
    /// The calls of the run into workers and libraries.
    pub(crate) watch: Arc<Watch>,
}

/// Wall span of `MetricsQuery::Latest`.
const LATEST_WALL_NS: u64 = 1_000_000_000;

pub(super) fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(|e| e.into_inner())
}

pub(crate) fn stop_report(reason: StopReason, clock: Clock) -> StopReport {
    StopReport {
        reason,
        clock,
        matched: None,
        evidence: None,
        completed_steps: 0,
        perturbed: false,
    }
}

impl Shared {
    pub(crate) fn new(
        key: SessionKey,
        clock: Clock,
        scene: Arc<SceneState>,
        start: Pose,
        pace: Pace,
        processors: &[crate::description::ProcessorSpec],
        event_limit: usize,
    ) -> Self {
        let observation = Arc::new(initial_observation(clock.clone(), scene, start));
        Self {
            status: Mutex::new(Status {
                key,
                state: SessionState::Created,
                clock,
                last_stop: None,
                run: None,
                runs: VecDeque::new(),
                next_run: 1,
                injections: BTreeMap::new(),
                next_injection: 1,
                observation,
                metrics: Metrics::default(),
                pace,
                trace: false,
                finished: false,
                stop_asked: false,
                destroyed: false,
            }),
            changed: Condvar::new(),
            store: Mutex::new(EventStore::new(key, event_limit, processors)),
            pulse: Pulse::default(),
            watch: Arc::default(),
        }
    }

    pub(crate) fn status(&self) -> MutexGuard<'_, Status> {
        lock(&self.status)
    }

    pub(crate) fn store(&self) -> MutexGuard<'_, EventStore> {
        lock(&self.store)
    }

    /// A sentence of the engine's own, at where the run stands.
    pub(crate) fn say(&self, sentence: String) {
        self.say_as(Event::Log(sentence));
    }

    /// The same of what this computer does to the run: it is no part of it.
    pub(crate) fn say_of_host(&self, sentence: String) {
        self.say_as(Event::Host(sentence));
    }

    fn say_as(&self, event: Event) {
        let at = self.status().clock.committed;
        self.emit(at, StampTiming::Exact, None, event);
        // Whoever waits for the run looks at the watch again.
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn emit(
        &self,
        time: VirtualTime,
        timing: StampTiming,
        local: Option<LocalTicks>,
        event: Event,
    ) {
        self.emit_told(Happening {
            time,
            timing,
            local,
            slot: None,
            event,
        });
    }

    /// [`emit`](Self::emit), as a robot told it.
    pub(crate) fn emit_told(&self, happening: Happening) {
        self.store().push(happening);
    }

    /// The backend loaded and holds at time zero.
    pub(crate) fn loaded(&self, clock: Clock) {
        let mut status = self.status();
        // The load was given up and has ended after all.
        if status.finished {
            return;
        }
        status.state = SessionState::Paused;
        status.clock = clock.clone();
        status.metrics.sample(clock.committed.0);
        drop(status);
        self.emit(
            clock.committed,
            StampTiming::Exact,
            None,
            Event::State(SessionState::Paused),
        );
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn set_clock(&self, clock: Clock) {
        let mut status = self.status();
        status.metrics.sample(clock.committed.0);
        status.clock = clock;
    }

    pub(crate) fn publish(&self, observation: Observation) {
        self.status().observation = Arc::new(observation);
    }

    /// End the active run, or record a terminal state, and wake waiters.
    pub(crate) fn land(&self, state: SessionState, report: StopReport, timing: StampTiming) {
        let mut status = self.status();
        // What a run that was ended without a library says later changes nothing.
        let ended = matches!(status.state, SessionState::Stopped | SessionState::Failed);
        if ended && self.watch.given_up().is_some() {
            return;
        }
        status.clock = report.clock.clone();
        status.metrics.running(false);
        status.metrics.sample(report.clock.committed.0);
        if let Some(serial) = status.run.take() {
            status.runs.push_back((serial, report.clone()));
            if status.runs.len() > 64 {
                status.runs.pop_front();
            }
        }
        let changed = status.state != state;
        status.state = state;
        if matches!(state, SessionState::Stopped | SessionState::Failed) {
            for outcome in status.injections.values_mut() {
                if *outcome == InjectionStatus::Pending {
                    *outcome = InjectionStatus::Cancelled {
                        at: report.clock.committed,
                    };
                }
            }
        }
        let at = report.clock.committed;
        status.last_stop = Some(report);
        // Written before the state can be read, or a reader that sees it and
        // drains the events misses this one. Lock order: status, store.
        if changed {
            self.emit(at, timing, None, Event::State(state));
        }
        drop(status);
        self.changed.notify_all();
        self.pulse.beat();
    }

    pub(crate) fn fail(&self, backend: &str, detail: String, clock: Clock) {
        // A worker ended on the user's word fails for that reason.
        let detail = self.watch.given_up().unwrap_or(detail);
        let error = SessionError::BackendFailure {
            backend: backend.into(),
            detail: detail.clone(),
        };
        self.emit(
            clock.committed,
            StampTiming::Exact,
            None,
            Event::Log(format!("{backend} failed: {detail}")),
        );
        self.land(
            SessionState::Failed,
            stop_report(StopReason::Failed(error), clock),
            StampTiming::Exact,
        );
    }

    pub(crate) fn injection(&self, id: u64, outcome: InjectionStatus) {
        lock(&self.status).injections.insert(id, outcome);
        self.changed.notify_all();
    }

    /// The owner thread is gone, whatever the reason.
    pub(crate) fn finished(&self) {
        let mut status = self.status();
        status.finished = true;
        status.metrics.running(false);
        drop(status);
        self.changed.notify_all();
        self.pulse.end();
    }

    pub(crate) fn set_counters(&self, counters: Vec<(String, u64)>) {
        self.status().metrics.counters = counters;
    }

    pub(crate) fn add_pace_wait(&self, wait: Duration) {
        self.status().metrics.pace_wait += wait;
    }
}

/// Marks the end of an owner thread on every path, a panic included, so
/// that no caller waits for an owner that is gone.
pub(crate) struct OwnerExit<'a> {
    pub shared: &'a Shared,
    pub backend: &'static str,
}

impl Drop for OwnerExit<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            let clock = self.shared.status().clock.clone();
            self.shared
                .fail(self.backend, Message::RunBroke.text(), clock);
        }
        self.shared.finished();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: u64 = 1_000_000_000;

    /// A run that was on for `active` seconds of wall time and is on again,
    /// with its samples as (virtual, wall) seconds.
    fn resumed(active: u64, samples: &[(u64, u64)]) -> Metrics {
        let mut m = Metrics {
            active: Duration::from_secs(active),
            ..Metrics::default()
        };
        m.running(true);
        m.samples = samples.iter().map(|&(v, w)| (v * S, w * S)).collect();
        m
    }

    #[test]
    fn no_speed_is_measured_before_a_full_second_after_a_start_or_resume() {
        // The one sample since the start is not a second old: what it took to
        // start is not held against the run.
        let m = resumed(0, &[(1, 1)]);
        assert_eq!(m.latest_base((2 * S, S + S / 2)), None);
        assert_eq!(m.latest_base((3 * S, 2 * S)), Some((S, S)));
        // What was sampled before the pause is not measured from either.
        let m = resumed(10, &[(8, 8), (9, 9), (10, 11)]);
        assert_eq!(m.latest_base((11 * S, 11 * S + S / 2)), None);
        assert_eq!(m.latest_base((12 * S, 12 * S)), Some((10 * S, 11 * S)));
    }

    #[test]
    fn a_change_of_speed_begins_the_measure_anew() {
        let mut m = resumed(0, &[(1, 1), (2, 2)]);
        m.active = Duration::from_secs(3);
        m.measure_anew();
        // Published before the run went on.
        m.samples.push_back((2 * S, 7 * S / 2));
        assert_eq!(m.latest_base((4 * S, 9 * S / 2)), None);
        m.samples.push_back((5 * S, 4 * S));
        assert_eq!(m.latest_base((9 * S, 5 * S)), Some((5 * S, 4 * S)));
    }
}
