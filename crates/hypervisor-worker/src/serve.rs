// SPDX-License-Identifier: MIT OR Apache-2.0
//! The simulator's worker protocol over a [`crate::machine::Machine`], on the
//! host's hypervisor or on a CPU the caller makes. A quantum is a
//! stretch of guest counter time, not a code budget: the guest runs only while
//! a `RUN_QUANTUM` is outstanding, so a host that stops asking has paused it.
//!
//! Protocol ticks are 24 MHz, as for the R16, whatever the host's counter.
//! `RUN_QUANTUM`: run for `step` ticks; `wake_limit` also bounds the run when
//! it is nearer. Once the guest has ended, a quantum is a fault.
//!
//! A `PIN` event in the host's ring puts a level on a pad of an `rk3308` board,
//! or lets it go, when the guest's counter reaches the event's tick: a change
//! whose moment the host knows needs no quantum that ends there.
//!
//! Profile `a64-virt`: the host has loaded RAM; `INIT`'s one line is
//! `entry PC TREE`, both addresses in hex or decimal. UART 0 is the PL011.
//!
//! Profile `rk3308`: the worker loads the guest itself. The lines of `INIT` are
//! `kernel`, `tree` and, if the board has one, `initrd` and `flash`, each with a
//! file; `bootargs`, added to the tree's own; `cpus`, 4 if unsaid; and the
//! parts, as `wiring` reads them. With a `flash`, `kernel` and `tree` may both
//! be left out: the guest then boots from the chip's boot partition. Ports 0 to
//! 4 are the chip's UARTs, and the points are the chip's pins and the parts'.

pub use worker::{serve_over, Cpu};

/// Serve the host on this computer's hypervisor.
#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
pub fn serve(
    args: &sweepersim_worker_link::endpoint::WorkerArgs,
) -> Result<(), sweepersim_worker_link::IpcError> {
    let cpu = Cpu {
        make: crate::Native::new,
        kernel_arguments: "",
        awaited: false,
    };
    serve_over(args, cpu)
}

mod worker {
    use crate::machine::{Machine, Stop, RAM_BASE};
    use crate::wiring::Wiring;
    use crate::{fdt, linux, rk3308};
    use std::collections::VecDeque;
    use sweepersim_chip_rockchip_rk3308::{boot, Nand, Pin};
    use sweepersim_cpu::vcpu::{Reg, Vcpu};
    use sweepersim_error::{Context, Error};
    use sweepersim_rockchip_nand::Geometry;
    use sweepersim_worker_link::endpoint::WorkerArgs;
    use sweepersim_worker_link::layout::{Profile, PROFILE_A64_VIRT, PROFILE_RK3308};
    use sweepersim_worker_link::proto::{
        caps, op, path, power, stop, BoardStatus, PointValue, QuantumReply, QuantumRequest, Regs,
        Text, Value, NOTIFY_DECISION,
    };
    use sweepersim_worker_link::ring::{PushError, GUEST_POWER, PIN, UART_RX};
    use sweepersim_worker_link::serve::Served;
    use sweepersim_worker_link::{Envelope, Event, IpcError, Payload, Worker};

    /// The protocol's tick.
    const TICK_HZ: u64 = 24_000_000;

    fn scale(value: u64, from: u64, to: u64) -> u64 {
        (u128::from(value) * u128::from(to) / u128::from(from.max(1))) as u64
    }

    /// When, in the chip's nanoseconds, a `PIN` event puts what on which pad.
    fn pad_change(event: &Event) -> Option<(u64, Pin, Option<bool>)> {
        let level = match event.pin_value()? {
            Value::Level(level) => Some(level),
            Value::Open => None,
            _ => return None,
        };
        // Rounded down, as the chip's time is from the counter's: at 24 MHz it
        // is the very tick of the counter.
        let at = scale(event.tick, TICK_HZ, 1_000_000_000);
        Some((at, Pin::numbered(event.value)?, level))
    }

    /// The chip and what is wired to it.
    struct Rk3308Board {
        chip: rk3308::Chip,
        wiring: Wiring,
    }

    impl Rk3308Board {
        const UARTS: usize = 5;

        fn chip(&self) -> std::sync::MutexGuard<'_, sweepersim_chip_rockchip_rk3308::Rk3308> {
            self.chip.lock().unwrap_or_else(|e| e.into_inner())
        }
    }

    struct Guest<V: Vcpu> {
        machine: Machine<V>,
        board: Option<Rk3308Board>,
        /// Events the ring had no room for.
        waiting: VecDeque<Event>,
        ended: Option<Stop>,
    }

    impl<V: Vcpu + 'static> Guest<V> {
        fn ticks(&self, value: u64) -> u64 {
            scale(value, self.machine.hz(), TICK_HZ)
        }

        fn status(&mut self) -> Result<BoardStatus, Error> {
            let mut s = BoardStatus {
                ticks: self.ticks(self.machine.now()),
                ..Default::default()
            };
            s.idle = self.ticks(self.machine.stats.idle_ticks);
            s.pc = self.machine.cpu.reg(Reg::Pc)?;
            s.cpsr = self.machine.cpu.reg(Reg::Pstate)?;
            s.tx_overflow = self.waiting.len() as u64;
            Ok(s)
        }

        /// Queue what the serial ports have sent.
        fn collect(&mut self) {
            match &self.board {
                None => {
                    let hz = self.machine.hz();
                    let sent = self.machine.uart.tx.drain(..);
                    self.waiting.extend(
                        sent.map(|(at, byte)| Event::uart_tx(scale(at, hz, TICK_HZ), 0, byte)),
                    );
                }
                Some(board) => {
                    let mut chip = board.chip();
                    for port in 0..Rk3308Board::UARTS {
                        let sent = chip.uart_take(port).into_iter();
                        self.waiting.extend(sent.map(|(ns, byte)| {
                            Event::uart_tx(scale(ns, 1_000_000_000, TICK_HZ), port as u8, byte)
                        }));
                    }
                }
            }
        }

        fn flush(&mut self, worker: &mut Worker) -> Result<u64, Error> {
            self.collect();
            while let Some(&event) = self.waiting.front() {
                match worker.tx().push(event) {
                    Ok(()) => {
                        self.waiting.pop_front();
                    }
                    Err(PushError::Full(_)) => break,
                    Err(error) => {
                        return Err(Error::fault(format!("worker-to-host ring: {error}")))
                    }
                }
            }
            Ok(self.waiting.len() as u64)
        }

        fn deliver(&mut self, worker: &mut Worker) -> Result<(), Error> {
            let rx = &mut self.machine.uart.rx;
            let mut chip = self.board.as_ref().map(|board| board.chip());
            let mut stray = None;
            worker
                .rx()
                .drain(
                    |event| match (event.kind, usize::from(event.port), &mut chip) {
                        (UART_RX, 0, None) => rx.push_back(event.value as u8),
                        (UART_RX, port, Some(chip)) if port < Rk3308Board::UARTS => {
                            chip.uart_receive(port, &[event.value as u8]);
                        }
                        (PIN, _, Some(chip)) => match pad_change(&event) {
                            Some((at, pin, level)) => chip.drive_at(at, pin, level),
                            None => stray = Some(event),
                        },
                        _ => stray = Some(event),
                    },
                )
                .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
            match stray {
                Some(event) => Err(Error::fault(format!(
                    "unexpected event in the receive ring: {event:?}"
                ))),
                None => Ok(()),
            }
        }

        /// Run to `deadline`. A board's parts are served every millisecond.
        fn run(&mut self, deadline: u64) -> Result<Stop, Error> {
            let Some(board) = &mut self.board else {
                return self.machine.run_until(deadline);
            };
            let hz = self.machine.hz();
            loop {
                let next = deadline.min(self.machine.now().saturating_add(hz / 1000));
                let stop = self.machine.run_until(next)?;
                let now = self.machine.now();
                board.wiring.step(
                    &mut board.chip.lock().unwrap_or_else(|e| e.into_inner()),
                    scale(now, hz, 1_000_000_000),
                );
                if !matches!(stop, Stop::Deadline | Stop::Idle) || now >= deadline {
                    return Ok(stop);
                }
            }
        }

        /// What stands on a point; open where there is none.
        fn value(&self, point: u32) -> Value {
            let read = |board: &Rk3308Board| board.wiring.get(&board.chip(), point).ok();
            self.board.as_ref().and_then(read).unwrap_or(Value::Open)
        }

        fn set(&mut self, point: u32, value: &Value) -> Result<(), Error> {
            let board = self
                .board
                .as_mut()
                .ok_or_else(|| Error::fault("this board has no points"))?;
            let mut chip = board.chip.lock().unwrap_or_else(|e| e.into_inner());
            board.wiring.set(&mut chip, point, value)
        }

        /// Look a point up, put a value on it or read it.
        fn point(&mut self, opcode: u32, command: &Envelope) -> Result<PointValue, Error> {
            let board = self
                .board
                .as_ref()
                .ok_or_else(|| Error::fault("this board has no points"))?;
            if opcode == op::POINT {
                let name = command.get::<Text>().as_string();
                return Ok(PointValue::new(board.wiring.point(&name)?, &Value::Open));
            }
            let request: PointValue = command.get();
            if opcode == op::GET_POINT {
                let value = board.wiring.get(&board.chip(), request.point)?;
                return Ok(PointValue::new(request.point, &value));
            }
            let value = request
                .value()
                .ok_or_else(|| Error::fault("a value of an unknown kind"))?;
            self.set(request.point, &value)?;
            Ok(PointValue::new(request.point, &value))
        }

        fn quantum(
            &mut self,
            request: &QuantumRequest,
            worker: &mut Worker,
        ) -> Result<QuantumReply, Error> {
            let mut reply = QuantumReply::zeroed();
            reply.path = path::SLICE;
            self.deliver(worker)?;
            for set in request.sets() {
                self.set(
                    set.point,
                    &set.value()
                        .ok_or_else(|| Error::fault("a value of an unknown kind"))?,
                )?;
            }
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
                match self.run(deadline) {
                    Ok(Stop::Deadline) => reply.stop = stop::BUDGET,
                    Ok(Stop::Idle) => reply.stop = stop::WFI,
                    Ok(end @ (Stop::PowerOff | Stop::Reset)) => {
                        reply.stop = stop::REQUESTED;
                        self.ended = Some(end);
                        let tick = self.ticks(self.machine.now());
                        let asked = if end == Stop::Reset {
                            power::RESET
                        } else {
                            power::OFF
                        };
                        // What the guest wrote before it ended comes first.
                        self.collect();
                        self.waiting
                            .push_back(Event::new(tick, GUEST_POWER, asked, 0));
                    }
                    Err(fault) => {
                        reply.stop = stop::FAULT;
                        reply.set_fault(&fault.to_string());
                    }
                }
                reply.idle_jump = self.ticks(self.machine.stats.idle_ticks - idle);
            } else {
                reply.stop = stop::FAULT;
                reply.set_fault("the guest has ended");
            }
            self.flush(worker)?;
            reply.status = self.status()?;
            reply.read_points(request, |point| self.value(point));
            Ok(reply)
        }

        fn regs(&self) -> Result<Regs, Error> {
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

    fn accept(profile: &Profile) -> Result<(), Error> {
        match profile.id {
            PROFILE_A64_VIRT if profile.ram_base == RAM_BASE => Ok(()),
            PROFILE_RK3308 if profile.ram_base == rk3308::RAM_BASE => Ok(()),
            _ => Err(Error::fault(
                "this worker runs the ARM64 and RK3308 profiles",
            )),
        }
    }

    /// A number as the board's text writes it.
    fn number(word: &str) -> Option<u64> {
        word.strip_prefix("0x").map_or_else(
            || word.parse().ok(),
            |hex| u64::from_str_radix(hex, 16).ok(),
        )
    }

    fn open<V: Vcpu + 'static>(cpu: V, worker: &Worker, text: &str) -> Result<Guest<V>, Error> {
        let words: Vec<&str> = text.split_whitespace().collect();
        let ["entry", pc, tree] = words[..] else {
            return Err(Error::fault("expected the line entry PC TREE"));
        };
        let (Some(pc), Some(tree)) = (number(pc), number(tree)) else {
            return Err(Error::fault(format!("unreadable {text:?}")));
        };
        let (host, len) = worker.ram();
        // SAFETY: the shared region outlives the machine, which is dropped
        // before the worker; the host writes RAM only between commands.
        let mut machine = unsafe { Machine::over(cpu, host, len)? };
        linux::start(&mut machine.cpu, pc, tree)?;
        Ok(Guest {
            machine,
            board: None,
            waiting: VecDeque::new(),
            ended: None,
        })
    }

    fn open_rk3308<V: Vcpu + 'static>(
        cpu: V,
        worker: &Worker,
        text: &str,
        kernel_arguments: &str,
    ) -> Result<Guest<V>, Error> {
        let (host, len) = worker.ram();
        // SAFETY: as in `open`.
        let mut machine = unsafe { Machine::over_map(cpu, host, len, rk3308::MAP)? };
        let (mut kernel, mut tree, mut flash, mut bootargs) = (None, None, None, "");
        let mut initrd = None;
        let mut cpus = 4;
        let mut parts = Vec::new();
        for line in text.lines().map(str::trim).filter(|l| !l.is_empty()) {
            let (key, rest) = line.split_once(' ').unwrap_or((line, ""));
            match key {
                "kernel" => kernel = Some(rest),
                "tree" => tree = Some(rest),
                "initrd" => initrd = Some(rest),
                "flash" => flash = Some(rest),
                "bootargs" => bootargs = rest,
                "cpus" => {
                    cpus = rest
                        .parse()
                        .map_err(|_| Error::fault(format!("cpus {rest}")))?
                }
                _ => parts.push(line),
            }
        }
        machine.set_cpus(cpus)?;
        let chip = rk3308::attach(&mut machine);
        let mut wiring = Wiring::default();
        {
            let mut chip = chip.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(path) = flash {
                let file = std::fs::File::options()
                    .read(true)
                    .write(true)
                    .open(path)
                    .context(path)?;
                chip.attach_nand(Nand::new(file).context(path)?);
            }
            for line in parts {
                wiring.add(&mut chip, line)?;
            }
        }
        let read = |what: &str, path: Option<&str>| {
            let path =
                path.ok_or_else(|| Error::fault(format!("the board needs a {what} line")))?;
            std::fs::read(path).context(path)
        };
        let (kernel, tree) = match (kernel, tree, flash) {
            // As the boot loader does: from the flash chip's own boot partition.
            (None, None, Some(flash)) => boot_partition(flash, len)?,
            _ => (read("kernel", kernel)?, read("tree", tree)?),
        };
        let own = fdt::Tree::parse(&tree)?
            .root
            .child("chosen")
            .get("bootargs")
            .map(|v| String::from_utf8_lossy(v).trim_end_matches('\0').to_owned())
            .unwrap_or_default();
        let bootargs = format!("{own} {bootargs} {kernel_arguments}");
        let memory = rk3308::LINUX_BASE..rk3308::RAM_BASE + len as u64;
        let initrd = initrd.map(|path| read("initrd", Some(path))).transpose()?;
        linux::load_with_tree(
            &mut machine,
            memory,
            &kernel,
            &tree,
            initrd.as_deref(),
            bootargs.trim(),
        )?;
        Ok(Guest {
            machine,
            board: Some(Rk3308Board { chip, wiring }),
            waiting: VecDeque::new(),
            ended: None,
        })
    }

    fn boot_partition(flash: &str, memory: usize) -> Result<(Vec<u8>, Vec<u8>), Error> {
        let failed = |e: std::io::Error| {
            let sentence = format!("{flash}: {e}");
            Error::io(sentence, e)
        };
        let raw = std::io::BufReader::new(std::fs::File::open(flash).map_err(failed)?);
        let mut disk = Vec::new();
        sweepersim_rockchip_nand::read(Geometry::RK3308_256MIB, raw, &mut disk).map_err(failed)?;
        let boot = boot::read(&disk, memory)?;
        Ok((boot.kernel.into_owned(), boot.tree.to_vec()))
    }

    /// What the guests of a worker run on.
    pub struct Cpu<F> {
        /// Makes the CPU of a guest.
        pub make: F,
        /// Added to the command line of a kernel the worker loads.
        pub kernel_arguments: &'static str,
        /// The CPU is what a run waits for, as an emulated one is: the worker
        /// does not sleep between the slices of one.
        pub awaited: bool,
    }

    /// Serve the host until it sends `SHUTDOWN` or goes away, with each guest
    /// on a CPU of `cpu`'s.
    pub fn serve_over<V: Vcpu + 'static>(
        args: &WorkerArgs,
        cpu: Cpu<impl Fn() -> Result<V, Error>>,
    ) -> Result<(), IpcError> {
        let Cpu {
            make,
            kernel_arguments,
            awaited,
        } = cpu;
        let mut worker = Worker::attach(args, caps::BOARD, accept)?;
        if awaited {
            worker.stay_awake();
        }
        sweepersim_worker_link::serve::serve(&mut worker, |worker, text| {
            let mut guest = if worker.profile().id == PROFILE_RK3308 {
                open_rk3308(make()?, worker, text, kernel_arguments)?
            } else {
                open(make()?, worker, text)?
            };
            let status = guest.status()?;
            Ok((guest, status))
        })
    }

    impl<V: Vcpu + 'static> Served for Guest<V> {
        fn quantum(
            &mut self,
            request: &QuantumRequest,
            worker: &mut Worker,
        ) -> Result<QuantumReply, Error> {
            self.quantum(request, worker)
        }

        fn deliver(&mut self, worker: &mut Worker) -> Result<BoardStatus, Error> {
            self.deliver(worker)?;
            self.status()
        }

        fn drain(&mut self, worker: &mut Worker) -> Result<u64, Error> {
            self.flush(worker)
        }

        fn regs(&self) -> Result<Regs, Error> {
            self.regs()
        }

        fn point(&mut self, opcode: u32, command: &Envelope) -> Result<PointValue, Error> {
            self.point(opcode, command)
        }
    }
}
