// SPDX-License-Identifier: Apache-2.0
//! The calls into what is not the engine's own, a worker process or a library.
//! One that does not return within a limit is told in the run's console, and
//! again when it returns. Nothing is ended for being slow: only a user's Stop
//! gives such a call up.

use crate::messages::Message;
use std::sync::mpsc::{Receiver, RecvError, RecvTimeoutError};
use std::{
    cell::RefCell,
    sync::{
        atomic::{AtomicBool, AtomicU64, Ordering},
        Arc, Mutex, MutexGuard, Weak,
    },
    time::{Duration, Instant},
};
use sweepersim_worker_link::{endpoint::AWAKE, speed::full_speed};

/// The next thing a thread of a run is given to do. The thread asks for
/// [`full_speed`] while its work keeps coming, and gives it back when none
/// comes for longer than a run's pauses between two steps.
pub(crate) fn next_work<T>(from: &Receiver<T>) -> Result<T, RecvError> {
    let got = match from.recv_timeout(AWAKE) {
        Ok(work) => Ok(work),
        Err(RecvTimeoutError::Disconnected) => Err(RecvError),
        Err(RecvTimeoutError::Timeout) => {
            full_speed(false);
            from.recv()
        }
    };
    if got.is_ok() {
        full_speed(true);
    }
    got
}

static LIMIT_MS: AtomicU64 = AtomicU64::new(10_000);

fn limit() -> Duration {
    Duration::from_millis(LIMIT_MS.load(Ordering::Relaxed))
}

/// How long a call may take before the session says that it does not answer:
/// ten seconds, unless a program or a test has a limit of its own.
#[doc(hidden)]
pub fn set_wait_limit(limit: Duration) {
    LIMIT_MS.store(limit.as_millis() as u64, Ordering::Relaxed);
}

fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// What the monitor last saw of a call.
#[derive(Default)]
struct Seen {
    count: u64,
    since: Option<Instant>,
    told: bool,
}

/// One thing that is called into, by the name a user knows it by.
pub(crate) struct Call {
    what: String,
    /// Odd while a call is in progress.
    count: AtomicU64,
    give_up: Arc<AtomicBool>,
    seen: Mutex<Seen>,
}

impl Call {
    /// The call that lasts as long as what is returned.
    pub(crate) fn enter(&self) -> Waiting<'_> {
        self.count.fetch_add(1, Ordering::Release);
        Waiting(self)
    }

    /// Set once nobody waits for this any more.
    pub(crate) fn give_up(&self) -> Arc<AtomicBool> {
        self.give_up.clone()
    }

    fn overdue(&self) -> bool {
        let seen = lock(&self.seen);
        seen.told && seen.count == self.count.load(Ordering::Acquire)
    }
}

pub(crate) struct Waiting<'a>(&'a Call);

impl Drop for Waiting<'_> {
    fn drop(&mut self) {
        self.0.count.fetch_add(1, Ordering::Release);
    }
}

/// The calls of one session.
#[derive(Default)]
pub(crate) struct Watch {
    calls: Mutex<Vec<Weak<Call>>>,
    /// What the run was ended without, once it was.
    given_up: Mutex<Option<String>>,
}

impl Watch {
    fn calls(&self) -> Vec<Arc<Call>> {
        let mut calls = lock(&self.calls);
        calls.retain(|call| call.strong_count() > 0);
        calls.iter().filter_map(Weak::upgrade).collect()
    }

    /// The sentences for what has begun or ceased to be overdue since the
    /// last look.
    pub(crate) fn look(&self, now: Instant) -> Vec<String> {
        let mut said = Vec::new();
        for call in self.calls() {
            let count = call.count.load(Ordering::Acquire);
            let mut seen = lock(&call.seen);
            let lasted = seen
                .since
                .map_or(Duration::ZERO, |since| now.saturating_duration_since(since));
            let (what, seconds) = (call.what.as_str(), lasted.as_secs());
            if count != seen.count {
                if seen.told {
                    said.push(Message::WaitBack { what, seconds }.text());
                }
                *seen = Seen {
                    count,
                    since: Some(now),
                    told: false,
                };
            } else if count % 2 == 1 && !seen.told && lasted >= limit() {
                seen.told = true;
                said.push(Message::WaitOverdue { what, seconds }.text());
            }
        }
        said
    }

    /// The sentence for a call that is overdue now.
    pub(crate) fn overdue(&self) -> Option<String> {
        let call = self.calls().into_iter().find(|call| call.overdue())?;
        let what = call.what.as_str();
        Some(
            Message::WaitOverdue {
                what,
                seconds: limit().as_secs(),
            }
            .text(),
        )
    }

    /// Stop waiting for what is overdue: a worker is ended, and the run's error
    /// is the sentence returned. `None` where nothing is overdue any more.
    pub(crate) fn give_up(&self) -> Option<String> {
        let calls = self.calls();
        let overdue: Vec<_> = calls.iter().filter(|call| call.overdue()).collect();
        let why = Message::WaitGivenUp {
            what: &overdue.first()?.what,
        }
        .text();
        *lock(&self.given_up) = Some(why.clone());
        for call in overdue {
            call.give_up.store(true, Ordering::Relaxed);
        }
        Some(why)
    }

    pub(crate) fn given_up(&self) -> Option<String> {
        lock(&self.given_up).clone()
    }

    /// Forget the end of an earlier run.
    pub(crate) fn begin(&self) {
        *lock(&self.given_up) = None;
    }
}

thread_local!(static CURRENT: RefCell<Option<Arc<Watch>>> = const { RefCell::new(None) });

/// The watch of the session this thread works for, to hand to a thread it
/// starts.
pub(crate) fn current() -> Option<Arc<Watch>> {
    CURRENT.with(|current| current.borrow().clone())
}

/// What this thread calls into from now on is watched by `watch`.
pub(crate) fn follow(watch: Option<Arc<Watch>>) {
    CURRENT.with(|current| *current.borrow_mut() = watch);
}

/// A new thing to call into, watched by the session of this thread, if any.
pub(crate) fn call(what: String) -> Arc<Call> {
    let call = Arc::new(Call {
        what,
        count: AtomicU64::new(0),
        give_up: Arc::default(),
        seen: Mutex::default(),
    });
    if let Some(watch) = current() {
        lock(&watch.calls).push(Arc::downgrade(&call));
    }
    call
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_comes_late_comes_as_what_comes_at_once() {
        let (give, take) = std::sync::mpsc::sync_channel(1);
        let sender = std::thread::spawn(move || {
            for n in 0..40u32 {
                // Some gaps outlast the wait at full speed, some none.
                if n % 8 == 0 {
                    std::thread::sleep(AWAKE * 2);
                }
                give.send(n).unwrap();
            }
        });
        let got: Vec<u32> = std::iter::from_fn(|| next_work(&take).ok()).collect();
        assert_eq!(got, (0..40).collect::<Vec<_>>());
        sender.join().unwrap();
    }

    #[test]
    fn a_long_call_is_told_once_and_again_when_it_returns() {
        let watch = Arc::new(Watch::default());
        follow(Some(watch.clone()));
        let call = call("The thing".into());
        follow(None);
        let start = Instant::now();
        let later = |seconds| start + Duration::from_secs(seconds);
        let waiting = call.enter();
        assert!(watch.look(later(0)).is_empty() && watch.overdue().is_none());
        assert_eq!(watch.look(later(11)).len(), 1);
        assert!(watch.look(later(30)).is_empty(), "once");
        assert!(watch.overdue().unwrap().contains("The thing"));
        assert!(
            !call.give_up().load(Ordering::Relaxed),
            "nothing is ended for being slow"
        );
        drop(waiting);
        assert!(watch.overdue().is_none());
        let back = watch.look(later(31));
        assert!(back.len() == 1 && back[0].contains("The thing"), "{back:?}");
    }
}
