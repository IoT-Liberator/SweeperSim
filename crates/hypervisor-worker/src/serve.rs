// SPDX-License-Identifier: Apache-2.0
//! The simulator's worker protocol over a virtualised machine. A quantum is a
//! stretch of guest counter time, not a code budget: the guest runs only while
//! a `RUN_QUANTUM` is outstanding, so a host that stops asking has paused it.
//!
//! Protocol ticks are 24 MHz, as for the R16, whatever the host's counter.
//! `INIT`: the host has loaded RAM; `pc` is the entry and `r2` goes in X0 (the
//! device tree). `RUN_QUANTUM`: run for `step` ticks; `wake_limit` also bounds
//! the run when it is nearer. UART 0 is the PL011.

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
pub use worker::serve;

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
mod worker {
    use crate::linux;
    use crate::machine::{Machine, Stop, RAM_BASE};
    use crate::Native;
    use std::collections::VecDeque;
    use sweepersim_cpu::vcpu::{Reg, Vcpu};
    use sweepersim_worker_link::endpoint::WorkerArgs;
    use sweepersim_worker_link::layout::{Profile, PROFILE_A64_VIRT};
    use sweepersim_worker_link::proto::{
        caps, op, path, status, stop, BoardStatus, DrainReply, InitRequest, QuantumReply,
        QuantumRequest, Regs, NOTIFY_DECISION,
    };
    use sweepersim_worker_link::ring::{PushError, GUEST_POWER, UART_RX};
    use sweepersim_worker_link::{Event, IpcError, Payload, Worker};

    /// The protocol's tick.
    const TICK_HZ: u64 = 24_000_000;

    fn scale(value: u64, from: u64, to: u64) -> u64 {
        (u128::from(value) * u128::from(to) / u128::from(from.max(1))) as u64
    }

    pub const CAPS: u64 = caps::QUANTUM
        | caps::DECISION_NOTIFY
        | caps::REGS_READ
        | caps::REINIT
        | caps::RX_DELIVER_TX_DRAIN
        | caps::POWER_EVENTS;

    struct Guest {
        machine: Machine<Native>,
        /// Events the ring had no room for.
        waiting: VecDeque<Event>,
        ended: Option<Stop>,
    }

    impl Guest {
        fn ticks(&self, value: u64) -> u64 {
            scale(value, self.machine.hz(), TICK_HZ)
        }

        fn status(&mut self) -> Result<BoardStatus, String> {
            let mut s = BoardStatus {
                ticks: self.ticks(self.machine.now()),
                ..Default::default()
            };
            s.idle = self.ticks(self.machine.stats.idle_ticks);
            // The low words only: this status was made for the 32-bit board.
            s.pc = self.machine.cpu.reg(Reg::Pc)? as u32;
            s.cpsr = self.machine.cpu.reg(Reg::Pstate)? as u32;
            s.fifo_len[0] = u32::try_from(self.machine.uart.rx.len()).unwrap_or(u32::MAX);
            s.tx_overflow = self.waiting.len() as u64;
            Ok(s)
        }

        fn flush(&mut self, worker: &mut Worker) -> Result<u64, String> {
            let hz = self.machine.hz();
            let sent = self.machine.uart.tx.drain(..);
            self.waiting
                .extend(sent.map(|(at, byte)| Event::uart_tx(scale(at, hz, TICK_HZ), 0, byte)));
            while let Some(&event) = self.waiting.front() {
                match worker.tx().push(event) {
                    Ok(()) => {
                        self.waiting.pop_front();
                    }
                    Err(PushError::Full(_)) => break,
                    Err(error) => return Err(format!("worker-to-host ring: {error}")),
                }
            }
            Ok(self.waiting.len() as u64)
        }

        fn deliver(&mut self, worker: &mut Worker) -> Result<(), String> {
            let rx = &mut self.machine.uart.rx;
            let mut stray = None;
            worker
                .rx()
                .drain(|event| match (event.kind, event.port) {
                    (UART_RX, 0) => rx.push_back(event.value as u8),
                    _ => stray = Some(event),
                })
                .map_err(|e| e.to_string())?;
            match stray {
                Some(event) => Err(format!("unexpected event in the receive ring: {event:?}")),
                None => Ok(()),
            }
        }

        fn quantum(
            &mut self,
            request: &QuantumRequest,
            worker: &mut Worker,
        ) -> Result<QuantumReply, String> {
            let mut reply = QuantumReply::zeroed();
            reply.path = path::SLICE;
            self.deliver(worker)?;
            if request.flags & NOTIFY_DECISION != 0 {
                worker.decide(path::SLICE);
            }
            if self.ended.is_none() {
                let hz = self.machine.hz();
                let now = self.machine.now();
                let mut deadline = now.saturating_add(scale(request.step, TICK_HZ, hz));
                if request.wake_limit != 0 {
                    deadline = deadline.min(scale(request.wake_limit, TICK_HZ, hz).max(now));
                }
                let idle = self.machine.stats.idle_ticks;
                match self.machine.run_until(deadline) {
                    Ok(Stop::Deadline) => reply.stop = stop::BUDGET,
                    Ok(Stop::Idle) => reply.stop = stop::WFI,
                    Ok(Stop::Stopped) => reply.stop = stop::REQUESTED,
                    Ok(end @ (Stop::PowerOff | Stop::Reset)) => {
                        reply.stop = stop::REQUESTED;
                        self.ended = Some(end);
                        let tick = self.ticks(self.machine.now());
                        let value = u32::from(end == Stop::Reset);
                        self.waiting.push_back(Event {
                            tick,
                            kind: GUEST_POWER,
                            port: 0,
                            _pad: 0,
                            value,
                        });
                    }
                    Err(fault) => {
                        reply.stop = stop::FAULT;
                        reply.set_fault(&fault);
                    }
                }
                reply.idle_jump = self.ticks(self.machine.stats.idle_ticks - idle);
            } else {
                reply.stop = stop::REQUESTED;
            }
            self.flush(worker)?;
            reply.status = self.status()?;
            Ok(reply)
        }

        fn regs(&self) -> Result<Regs, String> {
            // Regs holds a 32-bit CPU; the low words of X0..X12 are given.
            let mut regs = Regs::default();
            for (n, slot) in regs.r.iter_mut().enumerate() {
                *slot = self.machine.cpu.reg(Reg::X(n as u8))? as u32;
            }
            regs.lr = self.machine.cpu.reg(Reg::X(30))? as u32;
            regs.pc = self.machine.cpu.reg(Reg::Pc)? as u32;
            regs.cpsr = self.machine.cpu.reg(Reg::Pstate)? as u32;
            regs.timer_value = scale(self.machine.now(), self.machine.hz(), TICK_HZ);
            Ok(regs)
        }
    }

    fn accept(profile: &Profile) -> Result<(), String> {
        if profile.id != PROFILE_A64_VIRT || profile.ram_base != RAM_BASE {
            return Err("this worker runs only the virtualised ARM64 profile".into());
        }
        Ok(())
    }

    fn open(worker: &Worker, init: &InitRequest) -> Result<Guest, String> {
        let (host, len) = worker.ram();
        // SAFETY: the shared region outlives the machine, which is dropped
        // before the worker; the host writes RAM only between commands.
        let mut machine = unsafe { Machine::over(Native::new()?, host, len)? };
        linux::start(&mut machine.cpu, u64::from(init.pc), u64::from(init.r2))?;
        Ok(Guest {
            machine,
            waiting: VecDeque::new(),
            ended: None,
        })
    }

    /// Serve the host until it sends `SHUTDOWN` or goes away.
    pub fn serve(args: &WorkerArgs) -> Result<(), IpcError> {
        let mut worker = Worker::attach(args, CAPS, accept)?;
        let mut guest: Option<Guest> = None;
        loop {
            let command = *worker.next()?;
            let opcode = command.opcode;
            if !matches!(opcode, op::INIT | op::SHUTDOWN)
                && command.generation != worker.generation()
            {
                worker.reply_text(status::STALE_GENERATION, "stale generation")?;
                continue;
            }
            if opcode == op::SHUTDOWN {
                drop(guest.take());
                worker.reply_empty(status::OK)?;
                worker.mark_exited();
                return Ok(());
            }
            if opcode == op::INIT {
                if command.generation <= worker.generation() {
                    worker.reply_text(status::BAD_REQUEST, "INIT needs a newer generation")?;
                    continue;
                }
                worker.set_generation(command.generation);
                drop(guest.take());
                match open(&worker, &command.get()).and_then(|mut g| Ok((g.status()?, g))) {
                    Ok((reply, opened)) => {
                        guest = Some(opened);
                        worker.reply(status::OK, &reply)?;
                    }
                    Err(e) => worker.reply_text(status::ENGINE_ERROR, &e)?,
                }
                continue;
            }
            let Some(guest) = guest.as_mut() else {
                worker.reply_empty(status::NOT_INITIALIZED)?;
                continue;
            };
            match opcode {
                op::RUN_QUANTUM => match guest.quantum(&command.get(), &mut worker) {
                    Ok(reply) => worker.reply(status::OK, &reply)?,
                    Err(e) => worker.reply_text(status::ENGINE_ERROR, &e)?,
                },
                op::DELIVER => match guest.deliver(&mut worker).and_then(|()| guest.status()) {
                    Ok(reply) => worker.reply(status::OK, &reply)?,
                    Err(e) => worker.reply_text(status::BAD_REQUEST, &e)?,
                },
                op::DRAIN => match guest.flush(&mut worker) {
                    Ok(waiting) => worker.reply(status::OK, &DrainReply { waiting })?,
                    Err(e) => worker.reply_text(status::BAD_REQUEST, &e)?,
                },
                op::READ_REGS => match guest.regs() {
                    Ok(regs) => worker.reply(status::OK, &regs)?,
                    Err(e) => worker.reply_text(status::ENGINE_ERROR, &e)?,
                },
                _ => worker.reply_empty(status::UNSUPPORTED)?,
            }
        }
    }
}
