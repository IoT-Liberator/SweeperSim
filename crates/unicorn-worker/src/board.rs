// SPDX-License-Identifier: GPL-2.0-only
//! The worker's half of one board-loop iteration: receive FIFOs, interrupt
//! lines, IRQ entry, the WFI idle jump and the execution of a slice. The order
//! of these steps is what the vendor's system was seen to run with.

use crate::engine::{
    Dispatch, Engine, InvalidateCode, Ram, RegRead, Stop, TimerState, Uc, CPSR, LR, PC, R0, R1, R2,
    SP, SPSR,
};
use std::cell::UnsafeCell;
use std::collections::VecDeque;
use std::ffi::{c_int, c_void};
use std::path::Path;
use sweepersim_chip_allwinner_r16::{
    arisc::Arisc, disk::Disk, mmc::GuestMemory, BoardOutput, DeviceIo, SUPPLY_POINTS,
};
use sweepersim_cpu::{CpuBackend, Limit};
use sweepersim_error::Error;
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{
    path, power, stop, BoardStatus, Counters, Payload, QuantumReply, QuantumRequest, Regs, Value,
    TRACE_BUS, TRACE_READS,
};
use sweepersim_worker_link::ring::{
    Drainer, PushError, Pusher, ARISC_OVERFLOW, ARISC_SERVICE, GUEST_POWER, TWI_ACK, UART_RX,
};
use sweepersim_worker_link::Event;

/// Kernel virtual address of the first RAM byte.
const LOWMEM: u32 = 0xc000_0000;
const WFI: [u8; 4] = [0x03, 0xf0, 0x20, 0xe3];
/// Code budget of one slice (0.5 ms of AP time) unless the host sets another.
const SLICE_BYTES: i64 = 400_000;
/// The most the host may ask for: 64 times the default.
const MAX_SLICE_BYTES: u64 = 64 * SLICE_BYTES as u64;
/// Code budget of the step after an idle jump.
const IDLE_BYTES: i64 = 8;
const UART_IRQ: usize = 32;
const TIMER_IRQ: usize = 30;
/// PPI 11, the virtual timer. Only a guest with a device tree has it.
const VIRT_TIMER_IRQ: usize = 27;
/// Flattened device tree magic, as the first four bytes of the blob.
const DTB_MAGIC: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];
/// A generic guest's longest idle jump, 1 ms: what the MCU or the scanner
/// sent meanwhile is at most this late.
const GENERIC_IDLE_TICKS: u64 = 24_000;
/// A generic guest with an interrupt pending and IRQs masked runs one
/// translated block at a time (a budget of one byte ends after the first)
/// until it unmasks them, at most `MASKED_STEPS` blocks. An instruction that
/// changes the CPSR ends its block, so even a window of one instruction is
/// seen.
const MASKED_BYTES: i64 = 1;
const MASKED_STEPS: usize = 4096;
const SPURIOUS: usize = 1023;
// The OEM Image's /proc/cpuinfo show routine reads these kernel words.
// Its SID initialization routine is not run by this direct-kernel boot.
const CPUINFO_SHOW: u64 = 0xc001_31c0;
const CHIPID_RAM_OFFSET: usize = 0x0080_1250;
/// An ARM zImage carries this word at offset 0x24.
const ZIMAGE_MAGIC: [u8; 4] = [0x18, 0x28, 0x6f, 0x01];
/// How far past the load address an unpacked vendor kernel is searched for
/// timer instructions: up to the place of the board description.
const UNPACKED_WINDOW: usize = 0x0300_0000 - 0x8000;

/// Callback context. It lives in its own allocation so that no Rust borrow of
/// it is held while the engine runs and calls back into it.
struct Hooks {
    io: DeviceIo,
    low: *mut [u8],
    trace_bus: bool,
    trace_reads: bool,
    sid_ram: Ram,
    sid_seeded: bool,
    dispatch: Dispatch,
    stop: Stop,
    reg_read: RegRead,
    /// Guest exceptions by number; 2 is SVC.
    exceptions: [u64; 8],
    fault: Option<String>,
    mmio_base: u64,
    /// The engine's timer, read to stamp transmitted bytes.
    timer: *const TimerState,
    /// UART bytes and GPIO edges from this execution, in store order.
    sent: Vec<Event>,
    /// Guest RAM and the retiring of its translated code, for the eMMC's DMA.
    ram: Ram,
    invalidate: Option<InvalidateCode>,
    /// Entries of the kernel's load address so far; a compressed vendor
    /// kernel enters it twice, the second time unpacked.
    entries: u32,
    unpacked: bool,
}

/// The controller's view of guest memory: physical addresses in RAM.
struct Dma {
    uc: Uc,
    ram: Ram,
    invalidate: InvalidateCode,
}

impl Dma {
    fn offset(&self, address: u32, len: usize) -> Option<usize> {
        let at = usize::try_from(u64::from(address).checked_sub(self.ram.base)?).ok()?;
        (at <= self.ram.size && len <= self.ram.size - at).then_some(at)
    }
}

impl GuestMemory for Dma {
    fn read(&mut self, address: u32, into: &mut [u8]) -> bool {
        let Some(at) = self.offset(address, into.len()) else {
            return false;
        };
        // SAFETY: inside the mapping; the CPU is stopped in this store.
        unsafe {
            std::ptr::copy_nonoverlapping(self.ram.host.add(at), into.as_mut_ptr(), into.len())
        };
        true
    }

    fn write(&mut self, address: u32, from: &[u8]) -> bool {
        let Some(at) = self.offset(address, from.len()) else {
            return false;
        };
        // SAFETY: as for `read`.
        unsafe {
            std::ptr::copy_nonoverlapping(from.as_ptr(), self.ram.host.add(at), from.len());
            (self.invalidate)(self.uc, address.into(), from.len() as u64);
        }
        true
    }
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn kernel_entry(uc: Uc, _pc: u64, _size: u32, context: *mut c_void) {
    // SAFETY: `context` is the board's `Hooks`; no other reference to it is live in this callback.
    let hooks = unsafe { &mut *context.cast::<Hooks>() };
    hooks.entries += 1;
    if hooks.entries == 2 {
        // Hooks are added between executions.
        hooks.unpacked = true;
        let stop = hooks.stop;
        // SAFETY: `uc` is the running engine, whose hook this is.
        unsafe { stop(uc) };
    }
}

unsafe extern "C" fn seed_chipid(_uc: Uc, _pc: u64, _size: u32, context: *mut c_void) {
    let hooks = unsafe { &mut *context.cast::<Hooks>() };
    if hooks.sid_seeded {
        return;
    }
    if let Some(words) = hooks.io.sid_words() {
        for (i, word) in words.iter().enumerate() {
            unsafe {
                std::ptr::copy_nonoverlapping(
                    word.to_le_bytes().as_ptr(),
                    hooks.sid_ram.host.add(CHIPID_RAM_OFFSET + i * 4),
                    4,
                );
            }
        }
        hooks.sid_seeded = true;
    }
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn read_io(_uc: Uc, offset: u64, _size: u32, context: *mut c_void) -> u64 {
    // SAFETY: `context` is the board's `Hooks`; no other reference to it is live in this callback.
    let hooks = unsafe { &mut *context.cast::<Hooks>() };
    let address = (hooks.mmio_base + offset) as u32;
    let result = hooks.io.read(address);
    if hooks.trace_reads {
        if let Some(read) = hooks.io.completed_read(address, result) {
            // SAFETY: `timer` is the engine's `TimerState`, alive with it; read without making a
            // reference.
            let tick = unsafe { std::ptr::addr_of!((*hooks.timer).value).read() };
            let mut bytes = [read.meta; 7];
            bytes[1..].copy_from_slice(&read.data);
            hooks.sent.push(Event::bus_read(tick, read.circuit, &bytes));
        }
    }
    if hooks.trace_bus {
        if let Some(ack) = hooks.io.twi_ack(address, result) {
            // SAFETY: `timer` is the engine's `TimerState`, alive with it; read without making a
            // reference.
            let tick = unsafe { std::ptr::addr_of!((*hooks.timer).value).read() };
            let mut event = Event::new(tick, TWI_ACK, ack.status, ack.byte.into());
            event.data[0] = ack.bus;
            hooks.sent.push(event);
        }
    }
    result.into()
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn write_io(uc: Uc, offset: u64, size: u32, value: u64, context: *mut c_void) {
    // SAFETY: `context` is the board's `Hooks`; no other reference to it is live in this callback.
    let hooks = unsafe { &mut *context.cast::<Hooks>() };
    let address = (hooks.mmio_base + offset) as u32;
    // SAFETY: `timer` is the engine's `TimerState`, alive with it; read without making a reference.
    let tick = unsafe { std::ptr::addr_of!((*hooks.timer).value).read() };
    if hooks.io.emmc_handles(address) {
        let invalidate = hooks
            .invalidate
            .expect("checked when the card was attached");
        let mut memory = Dma {
            uc,
            ram: hooks.ram,
            invalidate,
        };
        hooks.io.write_emmc(address, value as u32, &mut memory);
    } else if Arisc::handles(address) {
        let old = hooks.io.dldo_outputs_mv();
        // The worker is single-threaded. Unicorn is inside this callback
        // and cannot access SRAM while the message is being processed.
        // SAFETY: the engine's low memory; the CPU that shares it is stopped in this store.
        let effects = hooks
            .io
            .write_arisc(address, value as u32, unsafe { &mut *hooks.low });
        for (index, value) in hooks.io.dldo_outputs_mv().into_iter().enumerate() {
            if value != old[index] {
                let volts = Value::Numbers(vec![f64::from(value) / 1000.0]);
                hooks
                    .sent
                    .push(Event::pin(tick, SUPPLY_POINTS + index as u32, &volts));
            }
        }
        // These events are part of the run log even when tracing is off.
        if let Some((port, status)) = effects.service {
            hooks
                .sent
                .push(Event::new(tick, ARISC_SERVICE, port, status.into()));
        }
        if let Some((port, value)) = effects.overflow {
            hooks
                .sent
                .push(Event::new(tick, ARISC_OVERFLOW, port, value));
        }
        if let Some((port, value)) = effects.power {
            // AXP restart, ARISC reboot mode 2; every other command ends in off.
            let asked = if matches!((port, value), (0x31, _) | (0x58, 2)) {
                power::RESET
            } else {
                power::OFF
            };
            hooks.sent.push(Event::new(
                tick,
                GUEST_POWER,
                asked,
                u32::from(port) << 8 | value,
            ));
            // Return from this execution so the normal flush/DRAIN path
            // delivers the reason. The host ends the run at this reply.
            let stop = hooks.stop;
            // SAFETY: `uc` is the running engine, whose hook this is.
            unsafe { stop(uc) };
        }
    } else {
        let sent = &mut hooks.sent;
        hooks
            .io
            .write_output_at(address, size as u8, value as u32, tick, &mut |output| {
                sent.push(match output {
                    BoardOutput::Uart(port) => Event::uart_tx(tick, port, value as u8),
                    BoardOutput::Pin { point, level } => {
                        Event::pin(tick, point, &level.map_or(Value::Open, Value::Level))
                    }
                });
            });
    }
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn on_interrupt(uc: Uc, number: u32, context: *mut c_void) {
    let context = context.cast::<Hooks>();
    let dispatch = {
        // SAFETY: `context` is the board's `Hooks`; this borrow ends before `dispatch` runs.
        let hooks = unsafe { &mut *context };
        if let Some(count) = hooks.exceptions.get_mut(number as usize) {
            *count += 1;
        }
        hooks.dispatch
    };
    // SVC and both aborts go through the ARM backend's own exception entry,
    // which owns FSR/FAR and the banked registers.
    // SAFETY: `uc` is the running engine, in its interrupt hook, and no borrow of `Hooks` is live.
    if matches!(number, 2..=4) && unsafe { dispatch(uc, number as c_int) } != 0 {
        return;
    }
    // SAFETY: `context` is the board's `Hooks`; `dispatch` has returned.
    let hooks = unsafe { &mut *context };
    hooks.fault = Some(format!("trap {number}"));
    let stop = hooks.stop;
    // SAFETY: `uc` is the running engine, whose hook this is.
    unsafe { stop(uc) };
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn on_unmapped(
    uc: Uc,
    access: c_int,
    address: u64,
    size: c_int,
    _value: i64,
    context: *mut c_void,
) -> bool {
    // SAFETY: `context` is the board's `Hooks`; no other reference to it is live in this callback.
    let hooks = unsafe { &mut *context.cast::<Hooks>() };
    let mut pc = 0u32;
    // SAFETY: `uc` is the running engine, and `pc` holds the 32 bits of PC.
    unsafe { (hooks.reg_read)(uc, PC, &mut pc) };
    hooks.fault = Some(format!("UNMAPPED {access} {address:#x} {size} {pc:#x}"));
    false
}

/// # Safety
/// Called only by Unicorn, with the `context` that `Board::open` registered: its `Hooks`.
unsafe extern "C" fn on_undefined(uc: Uc, context: *mut c_void) -> bool {
    let dispatch = {
        // SAFETY: `context` is the board's `Hooks`; no other reference to it is live in this
        // callback.
        let hooks = unsafe { &mut *context.cast::<Hooks>() };
        hooks.exceptions[1] += 1;
        hooks.dispatch
    };
    // SAFETY: `uc` is the running engine, in its invalid-instruction hook, and the borrow has
    // ended.
    unsafe { dispatch(uc, 1) != 0 }
}

/// The earliest point at which an armed, unmasked timer fires, at most one
/// idle step ahead.
fn next_deadline(timer: &TimerState) -> u64 {
    let mut next = timer.value.saturating_add(GENERIC_IDLE_TICKS);
    if timer.control == 1 {
        next = next.min(timer.deadline);
    }
    if timer.virt_control == 1 {
        next = next.min(timer.virt_deadline);
    }
    next
}

/// What the board's text says about the boot: the CPU's entry, where the host
/// put the kernel in RAM and how much code one slice may run.
#[derive(Default)]
pub struct Boot {
    pub pc: u32,
    pub r1: u32,
    pub r2: u32,
    pub cpsr: u32,
    pub kernel_offset: u64,
    pub kernel_len: u64,
    /// 0: the R16's default.
    pub slice_budget: u64,
}

/// The emulated SoC: CPU, timer and internal peripherals.
pub struct Board {
    // Declared first: the engine closes before the context its hooks use.
    engine: Engine,
    hooks: Box<UnsafeCell<Hooks>>,
    irq: u64,
    idle: u64,
    executed: u64,
    /// Code budget of one slice, from INIT: how much guest code 0.5 ms of AP
    /// time buys. The idle step after WFI keeps its own fixed budget.
    slice_bytes: i64,
    /// Transmitted bytes the TX ring had no room for, oldest first.
    overflow: VecDeque<Event>,
    /// The guest passed a device tree: it gets the architected timers and
    /// interrupt delivery as soon as it unmasks IRQs. The vendor kernel boots
    /// with ATAGs and keeps the board loop it was validated against.
    generic: bool,
    /// Load offset of a compressed vendor kernel whose timer instructions are
    /// still to be found.
    packed: Option<usize>,
}

/// Publishes the decision of a quantum to the host before it executes.
pub trait Decide {
    fn decide(&self, kind: u32);
}

impl Board {
    /// # Safety
    /// `ram.host` must stay valid until the board is dropped.
    pub unsafe fn open(
        unicorn_lib: &Path,
        shim_dir: &Path,
        sid_file: Option<&Path>,
        flash: Option<Disk>,
        circuits: &[Circuit],
        ram: Ram,
        mmio: (u64, u64),
        boot: &Boot,
    ) -> Result<Self, Error> {
        let slice_bytes = match boot.slice_budget {
            0 => SLICE_BYTES,
            budget @ 1..=MAX_SLICE_BYTES => budget as i64,
            budget => {
                return Err(Error::fault(format!(
                    "slice budget {budget} bytes is above {MAX_SLICE_BYTES}"
                )))
            }
        };
        let offset =
            usize::try_from(boot.kernel_offset).map_err(|_| Error::fault("kernel offset"))?;
        let len = usize::try_from(boot.kernel_len).map_err(|_| Error::fault("kernel length"))?;
        let generic = usize::try_from(u64::from(boot.r2).wrapping_sub(ram.base)).is_ok_and(|at| {
            at <= ram.size.saturating_sub(4)
                // SAFETY: `at + 4` is inside RAM, which is far larger than four bytes and valid as
                // the caller promised.
                && unsafe { std::slice::from_raw_parts(ram.host.add(at), 4) } == DTB_MAGIC
        });
        // A compressed kernel shows nothing to scan until it has unpacked.
        let packed = !generic
            && offset.checked_add(0x28).is_some_and(|end| end <= ram.size)
            // SAFETY: `offset + 0x28` is inside RAM (checked), which the caller keeps valid.
            && unsafe { std::slice::from_raw_parts(ram.host.add(offset + 0x24), 4) } == ZIMAGE_MAGIC;
        let scan = if packed { 0 } else { len };
        // SAFETY: the caller keeps RAM valid until the board, and with it the engine, is dropped.
        let mut engine =
            unsafe { Engine::open(unicorn_lib, shim_dir, ram, offset, scan, generic)? };
        engine.set_reg(CPSR, boot.cpsr)?;
        engine.set_reg(R1, boot.r1)?;
        engine.set_reg(R2, boot.r2)?;
        engine.set_reg(PC, boot.pc)?;
        let io = match sid_file {
            Some(path) => DeviceIo::with_sid_file(path)?,
            None => DeviceIo::new(),
        };
        let sid_enabled = io.sid_words().is_some();
        let mut io = io;
        for circuit in circuits {
            io.wire(circuit)?;
        }
        let invalidate = match flash {
            Some(disk) => {
                io.attach_emmc(disk);
                Some(engine.invalidator())
            }
            None => None,
        };
        let hooks = Box::new(UnsafeCell::new(Hooks {
            io,
            low: engine.low_ptr(),
            trace_bus: false,
            trace_reads: false,
            sid_ram: ram,
            sid_seeded: false,
            dispatch: engine.dispatch,
            stop: engine.stop,
            reg_read: engine.reg_read,
            exceptions: [0; 8],
            fault: None,
            mmio_base: mmio.0,
            timer: engine.timer_ptr(),
            sent: Vec::with_capacity(4096),
            ram,
            invalidate,
            entries: 0,
            unpacked: false,
        }));
        // Bound again after `hooks`, so that an early return closes the engine first.
        let mut engine = engine;
        // The box keeps its address when the board moves.
        // SAFETY: `hooks` is on the heap and outlives the engine, on errors too; and the callbacks
        // match the hook types.
        unsafe {
            engine.install_io(
                mmio,
                hooks.get().cast(),
                read_io,
                write_io,
                on_interrupt,
                on_unmapped,
                on_undefined,
            )?;
            if sid_enabled {
                engine.trace_pc(CPUINFO_SHOW, seed_chipid, hooks.get().cast())?;
            }
            if packed {
                engine.trace_pc(ram.base + offset as u64, kernel_entry, hooks.get().cast())?;
            }
        }
        let packed = packed.then_some(offset);
        Ok(Self {
            engine,
            hooks,
            irq: 0,
            idle: 0,
            executed: 0,
            slice_bytes,
            overflow: VecDeque::new(),
            generic,
            packed,
        })
    }

    fn io(&mut self) -> &mut DeviceIo {
        // Only called between engine runs, when no callback can be active.
        &mut self.hooks.get_mut().io
    }

    /// What the host mirrors between quanta.
    pub fn status(&mut self) -> BoardStatus {
        let pc = self.engine.reg(PC).unwrap_or(0);
        let cpsr = self.engine.reg(CPSR).unwrap_or(0);
        let may_sleep = self.after_wfi(pc).into();
        let (ticks, idle, executed, irq, waiting) = (
            self.engine.timer().value,
            self.idle,
            self.executed,
            self.irq,
            self.overflow.len() as u64,
        );
        let hooks = self.hooks.get_mut();
        let io = &mut hooks.io;
        let mut uart_tx = [0; 8];
        uart_tx[..io.uart_tx.len()].copy_from_slice(&io.uart_tx);
        BoardStatus {
            ticks,
            idle,
            pc: pc.into(),
            cpsr: cpsr.into(),
            tx_overflow: waiting,
            may_sleep,
            counters: Counters {
                executed,
                irq,
                exceptions: hooks.exceptions,
                uart_tx,
            },
        }
    }

    /// The board's peripherals. Only between engine runs.
    pub fn devices(&mut self) -> &mut DeviceIo {
        self.io()
    }

    /// Append the host's receive bytes to the FIFOs, in ring order.
    pub fn deliver(&mut self, rx: &mut Drainer) -> Result<(), Error> {
        let io = &mut self.hooks.get_mut().io;
        let mut stray = None;
        rx.drain(|event| match (event.kind, usize::from(event.port)) {
            (UART_RX, port @ 0..=2) => io.queues[port].push_back(event.value as u8),
            _ => stray = Some(event),
        })
        .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        match stray {
            Some(event) => Err(Error::fault(format!(
                "unexpected event in the receive ring: {event:?}"
            ))),
            None => Ok(()),
        }
    }

    /// Move transmitted bytes into the ring; what does not fit waits here,
    /// in order, for `DRAIN`. Returns how many still wait, or why the ring
    /// cannot be trusted.
    pub fn flush(&mut self, tx: &mut Pusher) -> Result<u64, Error> {
        let sent = &mut self.hooks.get_mut().sent;
        self.overflow.extend(sent.drain(..));
        while let Some(&event) = self.overflow.front() {
            match tx.push(event) {
                Ok(()) => {
                    self.overflow.pop_front();
                }
                Err(PushError::Full(_)) => break,
                Err(error) => return Err(Error::fault(format!("worker-to-host ring: {error}"))),
            }
        }
        Ok(self.overflow.len() as u64)
    }

    /// One iteration from the receive FIFOs to the end of the execution.
    /// `Err` only for an engine failure before execution; execution faults
    /// are part of the reply.
    pub fn quantum(
        &mut self,
        request: &QuantumRequest,
        rx: &mut Drainer,
        tx: &mut Pusher,
        decide: Option<&dyn Decide>,
    ) -> Result<QuantumReply, Error> {
        let mut reply = QuantumReply::zeroed();
        let ticks = self.engine.ticks() + request.step;
        self.engine.set_ticks(ticks);
        self.hooks.get_mut().trace_bus = request.flags & TRACE_BUS != 0;
        self.hooks.get_mut().trace_reads = request.flags & TRACE_READS != 0;
        let io = self.io();
        io.set_time(ticks);
        for set in request.sets() {
            if let Some(Value::Numbers(numbers)) = set.value() {
                io.set(set.point, &numbers);
            }
        }
        self.deliver(rx)?;

        let timer = self.engine.timer();
        let generic = self.generic;
        let io = self.io();
        for port in 0..3 {
            if io.ier(port) & 1 != 0 && !io.queues[port].is_empty() {
                io.gic.line(UART_IRQ + port, true);
            }
        }
        io.gic.line(
            TIMER_IRQ,
            timer.control == 1 && timer.value >= timer.deadline,
        );
        if generic {
            io.gic.line(
                VIRT_TIMER_IRQ,
                timer.virt_control == 1 && timer.value >= timer.virt_deadline,
            );
        }
        io.advance_timers(timer.value);
        let soc_timer = io.next_timer_interrupt();
        let deliverable = io.gic.best() != SPURIOUS;
        let mut masked = false;
        if deliverable {
            masked = !self.enter_irq()?;
        }

        // WFI returns to the host with the guest PC already advanced.
        // Resume through the block that re-enables interrupts before
        // delivering one.
        let pc = self.engine.reg(PC)?;
        if self.after_wfi(pc) && !(generic && deliverable) {
            if let Some(decide) = decide {
                decide.decide(path::IDLE);
            }
            if !deliverable {
                let timer = self.engine.timer();
                let next = if generic {
                    next_deadline(&timer)
                } else {
                    timer.deadline
                };
                let next = soc_timer.map_or(next, |at| at.min(next));
                let limit = if request.wake_limit == 0 {
                    u64::MAX
                } else {
                    request.wake_limit
                };
                let wake = next.min(limit).max(timer.value);
                reply.idle_jump = wake - timer.value;
                self.idle += reply.idle_jump;
                self.engine.set_ticks(wake);
            }
            reply.path = path::IDLE;
            // Without an interrupt a generic guest stays in its WFI: there is
            // nothing to run.
            if generic && !deliverable {
                reply.stop = stop::WFI;
            } else {
                self.execute(IDLE_BYTES, &mut reply);
            }
        } else {
            if let Some(decide) = decide {
                decide.decide(path::SLICE);
            }
            reply.path = path::SLICE;
            let mut budget = self.slice_bytes;
            if generic && masked {
                budget = self.run_to_unmask(budget, &mut reply)?;
            }
            if budget > 0 {
                self.execute(budget, &mut reply);
            }
        }
        self.flush(tx)?;
        reply.status = self.status();
        let io = self.io();
        reply.read_points(request, |point| io.value(point));
        Ok(reply)
    }

    /// Offer the pending interrupt to the CPU; `false` while it is masked.
    fn enter_irq(&mut self) -> Result<bool, Error> {
        let taken = self.engine.interrupt()?;
        self.irq += u64::from(taken);
        Ok(taken)
    }

    /// An interrupt is pending and the guest masked IRQs, as an idle loop does
    /// around its WFI. Run it in short steps and enter the interrupt as soon as
    /// it unmasks them: looking only between slices would miss every window
    /// that closes again within one, and a guest whose idle loop disables IRQs
    /// before WFI would never be interrupted. Returns what is left of the slice.
    fn run_to_unmask(&mut self, budget: i64, reply: &mut QuantumReply) -> Result<i64, Error> {
        let before = reply.consumed;
        let mut used = 0i64;
        for _ in 0..MASKED_STEPS {
            if used >= budget {
                break;
            }
            self.execute(MASKED_BYTES, reply);
            used = (reply.consumed - before) as i64;
            if matches!(reply.stop, stop::ENGINE_ERROR | stop::FAULT) {
                return Ok(0);
            }
            if self.enter_irq()? {
                break;
            }
        }
        Ok((budget - used).max(0))
    }

    fn after_wfi(&self, pc: u32) -> bool {
        (LOWMEM + 4..LOWMEM + 0x80_0000).contains(&pc)
            && self.engine.ram_at((pc - LOWMEM - 4) as usize, 4) == WFI
    }

    fn execute(&mut self, budget: i64, reply: &mut QuantumReply) {
        let mut run = self.engine.run(Limit::CodeBytes(budget));
        let mut left = self.engine.code_left();
        if run.is_ok()
            && self.packed.is_some()
            && std::mem::take(&mut self.hooks.get_mut().unpacked)
        {
            let offset = self.packed.take().expect("just checked");
            let window = UNPACKED_WINDOW.min(self.hooks.get_mut().ram.size - offset);
            run = self.engine.arm_timer(offset, window);
            if run.is_ok() && left > 0 {
                // The rest of this slice runs the unpacked kernel.
                let rest = left;
                run = self.engine.run(Limit::CodeBytes(rest));
                left = self.engine.code_left();
            }
        }
        let consumed = (budget - left).max(0) as u64;
        reply.consumed += consumed;
        self.executed += consumed;
        let fault = self.hooks.get_mut().fault.take();
        if let Err(error) = &run {
            reply.set_run_error(&error.to_string());
        }
        if let Some(fault) = &fault {
            reply.set_fault(fault);
        }
        reply.stop = if run.is_err() {
            stop::ENGINE_ERROR
        } else if fault.is_some() {
            stop::FAULT
        } else if left <= 0 {
            stop::BUDGET
        } else if self.engine.reg(PC).is_ok_and(|pc| self.after_wfi(pc)) {
            stop::WFI
        } else {
            stop::REQUESTED
        };
    }

    pub fn regs(&self) -> Result<Regs, Error> {
        let mut regs = Regs::default();
        for (i, slot) in regs.r.iter_mut().enumerate() {
            *slot = self.engine.reg(R0 + i as c_int)?;
        }
        regs.sp = self.engine.reg(SP)?;
        regs.lr = self.engine.reg(LR)?;
        regs.pc = self.engine.reg(PC)?;
        regs.cpsr = self.engine.reg(CPSR)?;
        regs.spsr = self.engine.reg(SPSR)?;
        let timer = self.engine.timer();
        (regs.timer_value, regs.timer_deadline, regs.timer_control) =
            (timer.value, timer.deadline, timer.control);
        Ok(regs)
    }
}
