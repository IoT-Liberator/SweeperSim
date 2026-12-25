// SPDX-License-Identifier: Apache-2.0
//! What a reader of a run waits on: a count that rises whenever the run may
//! have something new. Beating takes a lock only while somebody waits.

use std::sync::{
    atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering::SeqCst},
    Condvar, Mutex,
};

#[derive(Default)]
pub(crate) struct Pulse {
    beats: AtomicU64,
    waiting: AtomicUsize,
    ended: AtomicBool,
    lock: Mutex<()>,
    changed: Condvar,
}

impl Pulse {
    pub(crate) fn beat(&self) {
        self.beats.fetch_add(1, SeqCst);
        self.wake();
    }

    /// No beat follows.
    pub(crate) fn end(&self) {
        self.ended.store(true, SeqCst);
        self.wake();
    }

    /// The run begins anew.
    pub(crate) fn reopen(&self) {
        self.ended.store(false, SeqCst);
    }

    fn wake(&self) {
        if self.waiting.load(SeqCst) > 0 {
            // A waiter holds the lock from its look until it sleeps.
            drop(self.lock.lock().unwrap_or_else(|e| e.into_inner()));
            self.changed.notify_all();
        }
    }

    /// Wait until the count is past `after` and give it; `None` once the run
    /// has ended and `after` is its last count.
    pub(crate) fn wait(&self, after: u64) -> Option<u64> {
        let mut guard = self.lock.lock().unwrap_or_else(|e| e.into_inner());
        self.waiting.fetch_add(1, SeqCst);
        let count = loop {
            let ended = self.ended.load(SeqCst);
            let count = self.beats.load(SeqCst);
            if count > after {
                break Some(count);
            }
            if ended {
                break None;
            }
            guard = self.changed.wait(guard).unwrap_or_else(|e| e.into_inner());
        };
        self.waiting.fetch_sub(1, SeqCst);
        count
    }
}
