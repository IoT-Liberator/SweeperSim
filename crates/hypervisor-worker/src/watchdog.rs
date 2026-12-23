// SPDX-License-Identifier: Apache-2.0
//! Forces a vCPU out at a host time, from a thread of its own, for both
//! hypervisors. Moving the time later costs one atomic store, so arming on
//! every entry is cheap.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::*};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// The thread sleeps until this long before the deadline and spins the rest:
/// a timed sleep alone may be coalesced far past it.
const SPIN_NS: u64 = 200_000;
const NEVER: u64 = u64::MAX;

type Fire = Box<dyn Fn() + Send + Sync>;

struct Shared {
    epoch: Instant,
    /// Nanoseconds after `epoch` to fire at.
    at: AtomicU64,
    /// What the thread is sleeping towards.
    sleeping_to: AtomicU64,
    quit: AtomicBool,
    /// Held while firing on request; `false` once the vCPU is going away.
    alive: Mutex<bool>,
    wake: Condvar,
    fire: Fire,
}

impl Shared {
    fn now(&self) -> u64 {
        self.epoch.elapsed().as_nanos() as u64
    }

    fn serve(&self) {
        crate::watchdog_priority();
        let mut held = self.alive.lock().unwrap_or_else(|e| e.into_inner());
        while !self.quit.load(SeqCst) {
            let at = self.at.load(SeqCst);
            self.sleeping_to.store(at, SeqCst);
            // `arm` may have stored an earlier time before it could see
            // `sleeping_to`.
            if self.at.load(SeqCst) < at {
                continue;
            }
            if at == NEVER {
                held = self.wake.wait(held).unwrap_or_else(|e| e.into_inner());
                continue;
            }
            let now = self.now();
            if at > now.saturating_add(SPIN_NS) {
                let sleep = Duration::from_nanos((at - now - SPIN_NS).min(1_000_000_000));
                held = self
                    .wake
                    .wait_timeout(held, sleep)
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
                continue;
            }
            while self.now() < at && self.at.load(SeqCst) == at {
                std::hint::spin_loop();
            }
            if self.at.compare_exchange(at, NEVER, SeqCst, SeqCst).is_ok() {
                (self.fire)();
            }
        }
    }
}

/// A handle that fires at once, from any thread, for as long as the vCPU lives.
#[derive(Clone)]
pub struct Trigger(Arc<Shared>);

impl sweepersim_cpu::vcpu::Kick for Trigger {
    fn kick(&self) {
        let alive = self.0.alive.lock().unwrap_or_else(|e| e.into_inner());
        if *alive {
            (self.0.fire)();
        }
    }
}

pub struct Watchdog {
    shared: Arc<Shared>,
    thread: Option<JoinHandle<()>>,
}

impl Watchdog {
    /// `fire` must make the vCPU leave `run`, or its next `run` if it is not
    /// inside one.
    pub fn new(fire: impl Fn() + Send + Sync + 'static) -> Result<Self, String> {
        let shared = Arc::new(Shared {
            epoch: Instant::now(),
            at: AtomicU64::new(NEVER),
            sleeping_to: AtomicU64::new(NEVER),
            quit: AtomicBool::new(false),
            alive: Mutex::new(true),
            wake: Condvar::new(),
            fire: Box::new(fire),
        });
        let served = shared.clone();
        let thread = std::thread::Builder::new()
            .name("vcpu-deadline".into())
            .spawn(move || served.serve())
            .map_err(|e| format!("start the deadline thread: {e}"))?;
        Ok(Self {
            shared,
            thread: Some(thread),
        })
    }

    /// Fire `ns` from now, replacing any earlier arrangement.
    pub fn arm(&self, ns: u64) {
        let at = self.shared.now().saturating_add(ns);
        self.shared.at.store(at, SeqCst);
        if at < self.shared.sleeping_to.load(SeqCst) {
            let _held = self.shared.alive.lock().unwrap_or_else(|e| e.into_inner());
            self.shared.wake.notify_one();
        }
    }

    pub fn disarm(&self) {
        self.shared.at.store(NEVER, SeqCst);
    }

    pub fn trigger(&self) -> Trigger {
        Trigger(self.shared.clone())
    }
}

/// Ends the thread; drop before the vCPU is destroyed.
impl Drop for Watchdog {
    fn drop(&mut self) {
        self.shared.quit.store(true, SeqCst);
        {
            let mut alive = self.shared.alive.lock().unwrap_or_else(|e| e.into_inner());
            *alive = false;
            self.shared.wake.notify_one();
        }
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::AtomicU32;
    use sweepersim_cpu::vcpu::Kick;

    #[test]
    fn fires_once_at_the_armed_time_and_not_after_drop() {
        let fired = Arc::new(AtomicU32::new(0));
        let count = fired.clone();
        let dog = Watchdog::new(move || {
            count.fetch_add(1, SeqCst);
        })
        .unwrap();
        let began = Instant::now();
        dog.arm(3_600_000_000_000);
        dog.arm(5_000_000);
        while fired.load(SeqCst) == 0 {
            assert!(began.elapsed() < Duration::from_secs(20), "never fired");
            std::thread::yield_now();
        }
        assert!(began.elapsed() >= Duration::from_millis(5));
        let trigger = dog.trigger();
        trigger.kick();
        assert_eq!(fired.load(SeqCst), 2);
        drop(dog);
        trigger.kick();
        assert_eq!(fired.load(SeqCst), 2);
    }
}
