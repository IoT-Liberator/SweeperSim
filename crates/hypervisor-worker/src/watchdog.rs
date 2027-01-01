// SPDX-License-Identifier: MIT OR Apache-2.0
//! Forces a vCPU out at a host time, from a thread of its own, for both
//! hypervisors. A vCPU arms before every entry and does not disarm after it:
//! while the arrangement made is no later than the one asked for, arming is a
//! load, which the thread that spins on the time does not feel.

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering::*};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};
use sweepersim_error::{Context, Error};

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
    /// How long before the deadline the thread spins.
    spin_ns: u64,
    /// How often a new deadline has had to wake the thread.
    #[cfg(test)]
    woken: AtomicU64,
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
            if at > now.saturating_add(self.spin_ns) {
                let sleep = Duration::from_nanos((at - now - self.spin_ns).min(1_000_000_000));
                held = self
                    .wake
                    .wait_timeout(held, sleep)
                    .unwrap_or_else(|e| e.into_inner())
                    .0;
                continue;
            }
            // Not holding the lock: a kick must not wait for the deadline.
            drop(held);
            while self.now() < at && self.at.load(SeqCst) == at && !self.quit.load(SeqCst) {
                std::hint::spin_loop();
            }
            held = self.alive.lock().unwrap_or_else(|e| e.into_inner());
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
    pub fn new(fire: impl Fn() + Send + Sync + 'static) -> Result<Self, Error> {
        Self::spinning(SPIN_NS, fire)
    }

    fn spinning(spin_ns: u64, fire: impl Fn() + Send + Sync + 'static) -> Result<Self, Error> {
        let shared = Arc::new(Shared {
            epoch: Instant::now(),
            at: AtomicU64::new(NEVER),
            sleeping_to: AtomicU64::new(NEVER),
            quit: AtomicBool::new(false),
            spin_ns,
            #[cfg(test)]
            woken: AtomicU64::new(0),
            alive: Mutex::new(true),
            wake: Condvar::new(),
            fire: Box::new(fire),
        });
        let served = shared.clone();
        let thread = std::thread::Builder::new()
            .name("vcpu-deadline".into())
            .spawn(move || served.serve())
            .context("start the deadline thread")?;
        Ok(Self {
            shared,
            thread: Some(thread),
        })
    }

    /// Fire no later than `ns` from now. An arrangement to fire before that
    /// stays: the owner takes a firing that comes early as any other exit and
    /// arms again. None is left once it has fired, or after
    /// [`Watchdog::disarm`].
    pub fn arm(&self, ns: u64) {
        let at = self.shared.now().saturating_add(ns);
        if self.shared.at.load(SeqCst) <= at {
            return;
        }
        self.shared.at.store(at, SeqCst);
        // The thread wakes `spin_ns` before what it sleeps towards and looks
        // again: only a deadline that leaves less than half of that to spin,
        // or none, has to wake it.
        let sleeping_to = self.shared.sleeping_to.load(SeqCst);
        if at < sleeping_to.saturating_sub(self.shared.spin_ns / 2) {
            #[cfg(test)]
            self.shared.woken.fetch_add(1, SeqCst);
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

    fn until_asleep(dog: &Watchdog) {
        let began = Instant::now();
        while dog.shared.sleeping_to.load(SeqCst) == NEVER {
            assert!(began.elapsed() < Duration::from_secs(20), "never looked");
            std::thread::yield_now();
        }
    }

    /// A vCPU arms its deadline again on every entry, a little earlier or
    /// later than before: that wakes nobody.
    #[test]
    fn arming_the_same_deadline_again_wakes_nobody() {
        const HOUR: u64 = 3_600_000_000_000;
        let dog = Watchdog::new(|| ()).unwrap();
        dog.arm(HOUR);
        until_asleep(&dog);
        let slept_on = dog.shared.sleeping_to.load(SeqCst);
        for _ in 0..100 {
            // 50 us earlier than the thread sleeps towards.
            dog.arm(slept_on - 50_000 - dog.shared.now());
        }
        assert_eq!(dog.shared.woken.load(SeqCst), 1, "the first only");
        dog.arm(HOUR / 2);
        assert_eq!(dog.shared.woken.load(SeqCst), 2);
    }

    /// An earlier arrangement is kept; one that has fired is forgotten, or the
    /// vCPU that armed once would run on past every later deadline.
    #[test]
    fn a_later_deadline_changes_nothing_until_the_earlier_one_has_fired() {
        const HOUR: u64 = 3_600_000_000_000;
        let fired = Arc::new(AtomicU32::new(0));
        let count = fired.clone();
        let dog = Watchdog::new(move || {
            count.fetch_add(1, SeqCst);
        })
        .unwrap();
        dog.arm(HOUR);
        let kept = dog.shared.at.load(SeqCst);
        dog.arm(2 * HOUR);
        assert_eq!(dog.shared.at.load(SeqCst), kept);
        for round in 1..=100 {
            dog.arm(20_000);
            let began = Instant::now();
            while fired.load(SeqCst) < round {
                assert!(
                    began.elapsed() < Duration::from_secs(20),
                    "never fired again"
                );
                std::hint::spin_loop();
            }
        }
    }

    /// Another CPU kicks while it holds the devices: it must not wait for
    /// this one's deadline.
    #[test]
    fn a_kick_does_not_wait_for_a_spinning_thread() {
        let dog = Watchdog::spinning(u64::MAX / 2, || ()).unwrap();
        dog.arm(3_600_000_000_000);
        until_asleep(&dog);
        std::thread::sleep(Duration::from_millis(20));
        let trigger = dog.trigger();
        let (done, kicked) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            trigger.kick();
            done.send(())
        });
        let returned = kicked.recv_timeout(Duration::from_secs(10));
        dog.disarm();
        returned.expect("the kick waited for the thread");
    }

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
