// SPDX-License-Identifier: Apache-2.0
//! Physics threads and the one that waits for the next run: settling a body on
//! the floor takes long enough to be felt at a start, so the next one of the
//! model used last is settled ahead.

use super::*;
use crate::library_runner::stuck_library;
use std::sync::Mutex;

/// What a run gives the thread that will be its physics.
pub(super) struct Run {
    pub robot: std::sync::Arc<description::Robot>,
    pub readouts: std::sync::Arc<Readouts>,
    pub bench: bool,
    pub requests: mpsc::Receiver<Request>,
    pub replies: mpsc::SyncSender<Reply>,
}

/// A physics thread with the body of `model` settled, waiting for its run. It
/// ends if it is dropped.
pub(crate) struct Waiting {
    model: description::Model,
    run: mpsc::Sender<Run>,
    thread: thread::JoinHandle<()>,
}

impl Waiting {
    pub(super) fn spawn(model: description::Model) -> std::io::Result<Self> {
        let (run, given) = mpsc::channel::<Run>();
        let of = model.clone();
        let builder = thread::Builder::new().name("sweepersim-physics".into());
        let thread = stuck_library::spawn_beside_load(builder, move || {
            let mut worker = Worker::with_model(&of);
            let Ok(Run {
                robot,
                readouts,
                bench,
                requests,
                replies,
            }) = given.recv()
            else {
                return;
            };
            worker.cleaning = robot.motor_feedback.as_ref().and_then(|m| m.cleaning);
            worker.truth = true_pose::Writer::begin(readouts.truth.clone());
            worker.viewer = Some(Viewer::new(readouts, worker.truth.identity().0, bench));
            loop {
                let Ok(req) = crate::waits::next_work(&requests) else {
                    break;
                };
                let shutdown = matches!(req, Request::Shutdown);
                let posted = matches!(req, Request::Ahead { .. });
                let reply = worker.handle(req);
                if !posted {
                    let _ = replies.send(reply);
                }
                if shutdown {
                    break;
                }
            }
        })?;
        Ok(Self { model, run, thread })
    }

    /// Give the thread its run.
    pub(super) fn run(self, run: Run) -> thread::JoinHandle<()> {
        // A thread that is gone says so at the first request.
        let _ = self.run.send(run);
        self.thread
    }
}

/// At most one thread that waits.
pub(crate) struct Spare(Mutex<Option<Waiting>>);

/// The one of the process.
pub(crate) static SPARE: Spare = Spare::new();

/// The bodies that a run had to settle itself.
#[cfg(test)]
pub(crate) static COLD: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

impl Spare {
    pub(super) const fn new() -> Self {
        Self(Mutex::new(None))
    }

    /// The waiting one if its body is of `model`, else a new one.
    pub(super) fn take_or_spawn(&self, model: &description::Model) -> Waiting {
        self.take(model).unwrap_or_else(|| {
            #[cfg(test)]
            COLD.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            Waiting::spawn(model.clone()).expect("failed to spawn sweepersim-physics thread")
        })
    }

    /// The waiting one, if its body is of `model`.
    pub(crate) fn take(&self, model: &description::Model) -> Option<Waiting> {
        self.0
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .take_if(|waiting| waiting.model == *model)
    }

    /// Settle a body of `model` for the next run.
    pub(super) fn prepare(&self, model: description::Model) {
        let mut waiting = self.0.lock().unwrap_or_else(|e| e.into_inner());
        if waiting.as_ref().map_or(true, |w| w.model != model) {
            // Without the thread the next run makes its own.
            *waiting = Waiting::spawn(model).ok();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_next_body_is_settled_ahead_for_the_same_model_alone() {
        let s50 = description::s50().model.clone();
        let other = crate::description::resolve_value("roborock_s6_pure")
            .unwrap()
            .robot
            .model;
        let spare = Spare::new();
        assert!(spare.take(&s50).is_none());
        spare.prepare(s50.clone());
        assert!(spare.take(&other).is_none());
        assert!(spare.take(&s50).is_some());
        assert!(spare.take(&s50).is_none());
    }
}
