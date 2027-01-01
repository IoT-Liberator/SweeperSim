// SPDX-License-Identifier: MIT OR Apache-2.0
//! The run loop of one CPU, and the threads of the CPUs beyond the first.

use super::shared::{Devices, Shared};
use super::Stop;
use crate::linux;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, MutexGuard};
use std::thread::JoinHandle;
use std::time::Duration;
use sweepersim_cpu::vcpu::{Exit, Kick, Sibling, Vcpu};
use sweepersim_error::{Context, Error};

/// Run CPU `index` until the counter reaches `deadline` or the run ends. A
/// failure, a panic included, ends it for every CPU.
pub(super) fn drive<V: Vcpu>(shared: &Shared, cpu: &mut V, index: usize, deadline: u64) {
    let served = catch_unwind(AssertUnwindSafe(|| serve(shared, cpu, index, deadline)));
    let why = match served {
        Ok(Ok(())) => return,
        Ok(Err(why)) => why,
        Err(panic) => {
            let text = panic
                .downcast_ref::<&str>()
                .copied()
                .or_else(|| panic.downcast_ref::<String>().map(String::as_str));
            Error::fault(format!(
                "CPU {index} panicked: {}",
                text.unwrap_or("unknown")
            ))
        }
    };
    shared.lock().finish(Err(why), &shared.wake);
}

fn serve<V: Vcpu>(shared: &Shared, cpu: &mut V, index: usize, deadline: u64) -> Result<(), Error> {
    let hz = cpu.counter_hz();
    let mut devices = shared.lock();
    loop {
        if devices.end.is_some() {
            return Ok(());
        }
        let now = cpu.counter();
        if !devices.cpus[index].on {
            if now >= deadline {
                return Ok(());
            }
            devices = sleep(shared, devices, deadline - now, hz);
            continue;
        }
        if let Some((entry, argument)) = devices.cpus[index].start.take() {
            linux::start(cpu, entry, argument)?;
        }
        let timer = cpu.timer()?;
        let due = timer.is_some_and(|at| now >= at);
        devices.seen(now);
        devices.lines(index, due);
        devices.rouse(index, &shared.wake);
        let pending = devices.pending(index);
        if now >= deadline {
            return Ok(());
        }
        // The guest is not left running past a device's own next change.
        let device = devices.extra.as_ref().and_then(|bus| bus.next_event());
        let until = device.map_or(deadline, |at| at.min(deadline));
        if devices.cpus[index].halted && !pending {
            // Nothing to run: what can happen next. An input can only arrive
            // between calls.
            let me = &mut devices.cpus[index];
            (me.asleep, me.timer) = (true, timer);
            let next = timer.map_or(until, |at| at.min(until)).max(now);
            if devices.cpus.iter().all(|c| !c.on || c.asleep) {
                // Nobody runs: jump there.
                let next = devices
                    .cpus
                    .iter()
                    .filter(|c| c.on)
                    .filter_map(|c| c.timer)
                    .fold(until, u64::min)
                    .max(now);
                if next == u64::MAX {
                    return Err(Error::fault(
                        "the guest waits for an interrupt that nothing will raise",
                    ));
                }
                devices.stats.idle_ticks += next - now;
                cpu.set_counter(next);
                // All are awake until each has looked at the new time.
                devices.cpus.iter_mut().for_each(|c| c.asleep = false);
                shared.wake.notify_all();
            } else {
                devices = sleep(shared, devices, next - now, hz);
                devices.cpus[index].asleep = false;
            }
            continue;
        }
        let me = &mut devices.cpus[index];
        (me.halted, me.in_guest, me.offered) = (false, true, pending);
        drop(devices);
        cpu.mask_timer(due);
        cpu.set_irq(pending)?;
        // Held from the access that asks for the CPU back until its exit has
        // been looked at.
        let mut held = None;
        let exit = cpu.run_serving(until, &mut |mmio| {
            // An emulator gives the CPU back only at the end of the block of
            // code it is in: what that block still accesses is served under
            // the lock already held.
            let asked_back = held.is_some();
            let mut devices = held.take().unwrap_or_else(|| shared.lock());
            devices.cpus[index].in_guest = false;
            devices.seen(mmio.counter);
            devices.stats.mmio += 1;
            let served = devices.access(index, mmio.address, mmio.size, mmio.access, mmio.pc);
            // After a quiet access everything is as it was when the guest
            // was entered, unless another CPU or the host has said otherwise
            // or a time has come: it goes on without another look.
            let as_before = !asked_back
                && matches!(served, Ok((_, true)))
                && !due
                && devices.end.is_none()
                && mmio.counter < until
                && devices.pending(index) == pending;
            if as_before {
                devices.cpus[index].in_guest = true;
            } else {
                held = Some(devices);
            }
            served.map(|(value, _)| (value, as_before))
        });
        devices = held.take().unwrap_or_else(|| shared.lock());
        devices.cpus[index].in_guest = false;
        devices.seen(cpu.counter());
        let exit = exit?;
        match exit {
            Exit::Mmio { .. } => {}
            Exit::Wfi => {
                devices.stats.wfi += 1;
                devices.cpus[index].halted = true;
            }
            Exit::Timer => devices.stats.timer_exits += 1,
            Exit::End { reset } => {
                let stop = if reset { Stop::Reset } else { Stop::PowerOff };
                devices.finish(Ok(stop), &shared.wake);
            }
            Exit::Call => {
                devices.stats.calls += 1;
                devices.call(cpu, &shared.wake)?;
            }
            Exit::Interrupted => devices.stats.interrupted += 1,
            Exit::Fault(why) => return Err(Error::fault(why)),
        }
    }
}

/// Wait until woken, but no longer than `ticks` of the counter.
fn sleep<'a>(
    shared: &Shared,
    devices: MutexGuard<'a, Devices>,
    ticks: u64,
    hz: u64,
) -> MutexGuard<'a, Devices> {
    let ns = u128::from(ticks) * 1_000_000_000 / u128::from(hz.max(1));
    let longest = Duration::from_nanos(ns.min(1_000_000_000) as u64);
    shared
        .wake
        .wait_timeout(devices, longest)
        .unwrap_or_else(|e| e.into_inner())
        .0
}

/// The thread of a CPU beyond the first. It runs when the machine does.
pub(super) struct Thread {
    pub(super) runs: Option<Sender<u64>>,
    pub(super) done: Receiver<()>,
    thread: Option<JoinHandle<()>>,
}

impl Thread {
    pub(super) fn new<V: Vcpu + 'static>(
        shared: Arc<Shared>,
        index: usize,
        make: Sibling<V>,
    ) -> Result<(Self, Arc<dyn Kick>), Error> {
        let (runs, orders) = channel::<u64>();
        let (ready, made) = channel();
        let (finished, done) = channel();
        let thread = std::thread::Builder::new()
            .name(format!("vcpu-{index}"))
            .spawn(move || {
                let mut cpu = match make() {
                    Ok(cpu) => cpu,
                    Err(why) => {
                        let _ = ready.send(Err(why));
                        return;
                    }
                };
                let _ = ready.send(Ok(cpu.kicker()));
                while let Ok(deadline) = orders.recv() {
                    drive(&shared, &mut cpu, index, deadline);
                    let _ = finished.send(());
                }
            })
            .context(format!("start the thread of CPU {index}"))?;
        let kick = made
            .recv()
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))??;
        let this = Self {
            runs: Some(runs),
            done,
            thread: Some(thread),
        };
        Ok((this, kick))
    }
}

impl Drop for Thread {
    fn drop(&mut self) {
        drop(self.runs.take());
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
