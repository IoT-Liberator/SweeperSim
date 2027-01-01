// SPDX-License-Identifier: GPL-2.0-only
//! [`Vcpu`] on Unicorn: the run loop, the device accesses and the clock.

use crate::library::{Shim, Uc, Unicorn};
use std::ffi::{c_int, c_void, CStr};
use std::ptr;
use std::sync::atomic::{AtomicBool, Ordering::Relaxed};
use std::sync::Arc;
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Mmio, Reg, Serve, Vcpu};
use sweepersim_cpu::Written;
use sweepersim_error::Error;

/// The RK3308's counter.
const HZ: u64 = 24_000_000;

/// How the emulated CPU's time passes.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// Guest instructions a simulated second.
    ///
    /// The K10+'s own programs never leave the CPU idle. At 300 million a
    /// second they are starved and the firmware reports an error; somewhere
    /// below 600 million they begin to work; at 1200 million the robot's first
    /// 100 s cleaning in a bathroom cover 3.7 m, against 4.75 m virtualised.
    pub rate: u64,
    /// Ticks the counter moves after each round of a thread that polls by
    /// system calls; 0: none. At 2400, 100 us, such threads of the K10+ spare
    /// a third of the instructions of a second spent cleaning.
    pub poll_step: u64,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            rate: 1_200_000_000,
            poll_step: 2400,
        }
    }
}

/// `struct a64_clock` of `tools/unicorn/shims/a64.c`.
#[repr(C)]
#[derive(Default)]
struct Clock {
    /// The block budget: code bytes, 4 an instruction, that may still run.
    left: i64,
    given: i64,
    done: u64,
    offset: u64,
    hz: u64,
    rate: u64,
    /// The counter value this run ends at.
    limit: u64,
    cval: [u64; 2],
    ctl: [u32; 2],
    masked: u32,
    poll_step: u64,
}

impl Clock {
    /// As the shim counts.
    fn count(&self) -> u64 {
        let instructions = (self.done + (self.given - self.left) as u64) / 4;
        let ticks = u128::from(instructions) * u128::from(self.hz) / u128::from(self.rate);
        self.offset.wrapping_add(ticks as u64)
    }

    /// The virtual timer's compare value, if armed.
    fn armed(&self) -> Option<u64> {
        (self.ctl[0] & 3 == 1).then_some(self.cval[0])
    }
}

/// What the callbacks reach, through one raw pointer.
struct Context {
    unicorn: Arc<Unicorn>,
    shim: Shim,
    clock: Clock,
    /// Who serves device accesses, during a run that has one.
    serve: Option<*mut Serve<'static>>,
    error: Option<Error>,
    ram_end: u64,
    /// What bus masters have written into RAM past the emulator, whose
    /// translations of it are stale.
    written: Written,
    /// The guest made an HVC or SMC.
    called: bool,
    /// The access after which `serve` asked for the CPU back.
    asked_back: Option<Exit>,
}

/// Unicorn's numbers for the exceptions a hook is told of.
const UDEF: u32 = 1;
const HVC: u32 = 11;
const SMC: u32 = 13;
const PC: c_int = 32;

/// Retire the translated code of what bus masters have written. The guest must
/// not be given another block before this.
///
/// # Safety
/// `c` is the context of the engine whose handle `uc` is.
unsafe fn retire(uc: Uc, c: *mut Context) {
    // SAFETY: the caller's promise.
    unsafe {
        for range in (*c).written.take() {
            ((&(*c).unicorn).a64_written)(uc, range.start, range.end - range.start);
        }
    }
}

/// # Safety
/// `user` is the engine's `Context` and `uc` its handle, inside a run.
unsafe fn access(uc: Uc, user: *mut c_void, address: u64, size: u32, access: Access) -> u64 {
    let c = user.cast::<Context>();
    // SAFETY: the callback runs on the engine's thread, inside `a64_run`, and no
    // reference into the context is held over that.
    unsafe {
        let unicorn = &(*c).unicorn;
        let Some(serve) = (*c).serve else {
            (*c).error = Some(Error::fault(format!("unserved access at {address:#x}")));
            (unicorn.uc_emu_stop)(uc);
            return 0;
        };
        let mmio = Mmio {
            address,
            size: size as u8,
            access,
            pc: (unicorn.a64_reg)(uc, PC),
            counter: (*c).clock.count(),
        };
        let (value, go_on) = match (*serve)(mmio) {
            Ok(served) => served,
            Err(why) => {
                (*c).error = Some(why);
                (0, false)
            }
        };
        retire(uc, c);
        if !go_on {
            // `uc_emu_stop` would leave before this instruction completes, and
            // the access would be made twice: the block's end is where the run
            // can stop.
            (unicorn.a64_cut)(ptr::addr_of_mut!((*c).clock).cast(), 0);
            (unicorn.a64_irq)(uc, 0);
            (*c).asked_back = Some(Exit::Mmio {
                address,
                size: size as u8,
                access,
            });
        }
        value
    }
}

// Devices lie below RAM, at their own addresses, and above it, counted from its
// end.
unsafe extern "C" fn low_read(uc: Uc, at: u64, size: u32, user: *mut c_void) -> u64 {
    // SAFETY: registered with the engine's context.
    unsafe { access(uc, user, at, size, Access::Read) }
}

unsafe extern "C" fn low_write(uc: Uc, at: u64, size: u32, value: u64, user: *mut c_void) {
    // SAFETY: registered with the engine's context.
    unsafe { access(uc, user, at, size, Access::Write(value)) };
}

unsafe extern "C" fn high_read(uc: Uc, at: u64, size: u32, user: *mut c_void) -> u64 {
    // SAFETY: registered with the engine's context.
    unsafe {
        let base = (*user.cast::<Context>()).ram_end;
        access(uc, user, base + at, size, Access::Read)
    }
}

unsafe extern "C" fn high_write(uc: Uc, at: u64, size: u32, value: u64, user: *mut c_void) {
    // SAFETY: registered with the engine's context.
    unsafe {
        let base = (*user.cast::<Context>()).ram_end;
        access(uc, user, base + at, size, Access::Write(value));
    }
}

unsafe extern "C" fn exception(uc: Uc, number: u32, user: *mut c_void) {
    let c = user.cast::<Context>();
    // SAFETY: registered with the engine's context.
    unsafe {
        if number == HVC || number == SMC {
            (*c).called = true;
            ((&(*c).unicorn).uc_emu_stop)(uc);
        } else {
            ((&(*c).unicorn).a64_exception)(uc, number as c_int);
        }
    }
}

unsafe extern "C" fn undefined(uc: Uc, user: *mut c_void) -> bool {
    // SAFETY: registered with the engine's context.
    unsafe { exception(uc, UDEF, user) };
    true
}

struct Stop(Arc<AtomicBool>);

impl Kick for Stop {
    fn kick(&self) {
        self.0.store(true, Relaxed);
    }
}

pub struct Engine {
    unicorn: Arc<Unicorn>,
    uc: Uc,
    context: *mut Context,
    irq: bool,
    kicked: Arc<AtomicBool>,
    mapped: bool,
}

impl Engine {
    pub fn new(unicorn: Arc<Unicorn>, settings: Settings) -> Result<Self, Error> {
        if settings.rate < 1_000_000 {
            return Err(Error::fault(
                "an emulated CPU runs a million instructions a second or more",
            ));
        }
        let context = Box::into_raw(Box::new(Context {
            unicorn: unicorn.clone(),
            shim: ptr::null_mut(),
            clock: Clock {
                hz: HZ,
                rate: settings.rate,
                poll_step: settings.poll_step,
                ..Clock::default()
            },
            serve: None,
            error: None,
            ram_end: 0,
            written: Written::default(),
            called: false,
            asked_back: None,
        }));
        let mut engine = Self {
            unicorn,
            uc: ptr::null_mut(),
            context,
            irq: false,
            kicked: Arc::default(),
            mapped: false,
        };
        engine.set_up()?;
        Ok(engine)
    }

    fn set_up(&mut self) -> Result<(), Error> {
        let (unicorn, context) = (self.unicorn.clone(), self.context);
        // SAFETY: the handle and the context live as long as `self`.
        unsafe {
            // UC_ARCH_ARM64, UC_MODE_ARM.
            let opened = (unicorn.uc_open)(2, 0, &mut self.uc);
            self.check("uc_open", opened)?;
            let uc = self.uc;
            // UC_CTL_UC_PAGE_SIZE, write: translation pages as large as the
            // guest's smallest. Unicorn's default of 1 KiB makes every 4 KiB
            // page a large one, whose invalidation empties whole tables (a
            // Linux guest ran 15 % slower) and leaves code from the rest of the
            // page where it is still found.
            let page_size = 1 | (1 << 26) | (1 << 30);
            self.check("page size", (unicorn.uc_ctl)(uc, page_size, 4096 as c_int))?;
            // UC_CTL_CPU_MODEL, write: Cortex-A53.
            let cpu_model = 7 | (1 << 26) | (1 << 30);
            self.check("CPU model", (unicorn.uc_ctl)(uc, cpu_model, 1 as c_int))?;
            let clock = ptr::addr_of_mut!((*context).clock);
            // The first call that needs the machine builds it.
            let budget = (unicorn.a64_budget)(uc, ptr::addr_of_mut!((*clock).left));
            self.check("block budget", budget)?;
            (*context).shim = (unicorn.a64_open)(uc, clock.cast());
            if (*context).shim.is_null() {
                return Err(Error::fault(
                    "this Unicorn has no generic timer to take over",
                ));
            }
            let mut hook = 0;
            // UC_HOOK_INTR and UC_HOOK_INSN_INVALID, everywhere.
            let user = context.cast();
            for (kind, callback) in [
                (1, exception as *const c_void),
                (1 << 14, undefined as *const c_void),
            ] {
                let added = (unicorn.uc_hook_add)(uc, &mut hook, kind, callback, user, 1, 0);
                self.check("hook", added)?;
            }
        }
        Ok(())
    }

    fn check(&self, what: &str, code: c_int) -> Result<(), Error> {
        if code == 0 {
            return Ok(());
        }
        // SAFETY: a static NUL-terminated string.
        let why = unsafe { CStr::from_ptr((self.unicorn.uc_strerror)(code)) }.to_string_lossy();
        Err(Error::fault(format!("{what}: {why} ({code})")))
    }

    /// Everything below 4 GiB that is not RAM is a device.
    fn map_devices(&mut self, ram: u64, len: u64) -> Result<(), Error> {
        let user: *mut c_void = self.context.cast();
        let end = ram + len;
        // SAFETY: the context outlives the handle's use of it.
        unsafe {
            (*self.context).ram_end = end;
            if ram > 0 {
                let low = (self.unicorn.uc_mmio_map)(
                    self.uc,
                    0,
                    ram as usize,
                    low_read,
                    user,
                    low_write,
                    user,
                );
                self.check("devices below RAM", low)?;
            }
            let size = ((1u64 << 32) - end) as usize;
            let high =
                (self.unicorn.uc_mmio_map)(self.uc, end, size, high_read, user, high_write, user);
            self.check("devices above RAM", high)
        }
    }

    fn go(&mut self, deadline: u64) -> Result<Exit, Error> {
        let c = self.context;
        // SAFETY: the guest is not running; callbacks reach the context only
        // inside `a64_run`, and no reference into it is held over that.
        unsafe {
            let clock = ptr::addr_of_mut!((*c).clock);
            if self.kicked.swap(false, Relaxed) {
                return Ok(Exit::Interrupted);
            }
            let now = (*clock).count();
            let timer = (*clock).armed().filter(|_| (*clock).masked == 0);
            if timer.is_some_and(|at| now >= at) {
                return Ok(Exit::Timer);
            }
            // A second at most, so that the instructions of a run are a number.
            let limit = timer
                .map_or(deadline, |at| at.min(deadline))
                .min(now.saturating_add(HZ));
            if limit <= now {
                return Ok(Exit::Interrupted);
            }
            (*clock).limit = limit;
            (*clock).given = i64::MAX;
            (*clock).left = i64::MAX;
            (self.unicorn.a64_cut)(clock.cast(), limit);
            (self.unicorn.a64_irq)(self.uc, c_int::from(self.irq));
            retire(self.uc, c);
            (*c).called = false;
            (*c).asked_back = None;
            let code = (self.unicorn.a64_run)((*c).shim);
            (*clock).done += ((*clock).given - (*clock).left) as u64;
            (*clock).given = 0;
            (*clock).left = 0;
            if let Some(why) = (*c).error.take() {
                return Err(why);
            }
            self.check("the guest", code).map_err(|e| {
                let pc = (self.unicorn.a64_reg)(self.uc, PC);
                Error::fault(format!("{e}, pc {pc:#x}"))
            })?;
            if (*c).called {
                return Ok(Exit::Call);
            }
            if (self.unicorn.a64_halted)(self.uc) != 0 {
                return Ok(Exit::Wfi);
            }
            if let Some(exit) = (*c).asked_back.take() {
                return Ok(exit);
            }
            let due = (*clock).armed().is_some_and(|at| (*clock).count() >= at);
            Ok(if due && (*clock).masked == 0 {
                Exit::Timer
            } else {
                Exit::Interrupted
            })
        }
    }
}

impl Vcpu for Engine {
    unsafe fn map(&mut self, guest: u64, host: *mut u8, len: usize) -> Result<(), Error> {
        if self.mapped {
            return Err(Error::fault("this CPU takes one region of RAM"));
        }
        self.mapped = true;
        // SAFETY: the caller keeps the memory valid until the engine drops.
        // 7: read, write and execute.
        let mapped = unsafe { (self.unicorn.uc_mem_map_ptr)(self.uc, guest, len, 7, host.cast()) };
        self.check("RAM", mapped)?;
        self.map_devices(guest, len as u64)
    }

    fn written(&self) -> Option<Written> {
        // SAFETY: the engine's context.
        Some(unsafe { (*self.context).written.clone() })
    }

    fn reg(&self, reg: Reg) -> Result<u64, Error> {
        let n = number(reg)?;
        // SAFETY: a live handle and a register number the shim knows.
        Ok(unsafe { (self.unicorn.a64_reg)(self.uc, n) })
    }

    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), Error> {
        let n = number(reg)?;
        // SAFETY: as above.
        unsafe { (self.unicorn.a64_set_reg)(self.uc, n, value) };
        Ok(())
    }

    fn counter_hz(&self) -> u64 {
        HZ
    }

    fn counter(&self) -> u64 {
        // SAFETY: the engine's context.
        unsafe { (*self.context).clock.count() }
    }

    fn set_counter(&mut self, value: u64) {
        // SAFETY: the engine's context; the guest is not running.
        unsafe {
            let clock = &mut (*self.context).clock;
            clock.offset = clock.offset.wrapping_add(value.wrapping_sub(clock.count()));
        }
    }

    fn timer(&self) -> Result<Option<u64>, Error> {
        // SAFETY: the engine's context.
        Ok(unsafe { (*self.context).clock.armed() })
    }

    fn mask_timer(&mut self, masked: bool) {
        // SAFETY: the engine's context.
        unsafe { (*self.context).clock.masked = u32::from(masked) };
    }

    fn set_irq(&mut self, level: bool) -> Result<(), Error> {
        self.irq = level;
        Ok(())
    }

    /// An emulator has its device accesses served inside the run: one met here
    /// is an error.
    fn run(&mut self, deadline: u64) -> Result<Exit, Error> {
        self.go(deadline)
    }

    fn run_serving(&mut self, deadline: u64, serve: &mut Serve) -> Result<Exit, Error> {
        let serve: *mut Serve = serve;
        // SAFETY: the pointer is used only inside `go`, while `serve` is borrowed,
        // and is gone afterwards.
        unsafe {
            (*self.context).serve = Some(
                std::mem::transmute::<*mut Serve<'_>, *mut Serve<'static>>(serve),
            );
        }
        let exit = self.go(deadline);
        // SAFETY: the engine's context.
        unsafe { (*self.context).serve = None };
        exit
    }

    fn complete_read(&mut self, _value: u64) -> Result<(), Error> {
        Err(Error::fault(
            "an emulated CPU completes reads inside its run",
        ))
    }

    /// Taken at the next run: a machine of one CPU has nothing that would kick
    /// it while it runs.
    fn kicker(&self) -> Arc<dyn Kick> {
        Arc::new(Stop(self.kicked.clone()))
    }
}

fn number(reg: Reg) -> Result<c_int, Error> {
    match reg {
        Reg::X(n @ 0..=30) => Ok(c_int::from(n)),
        Reg::X(n) => Err(Error::fault(format!("no register X{n}"))),
        Reg::Pc => Ok(PC),
        Reg::Pstate => Ok(33),
    }
}

impl Drop for Engine {
    fn drop(&mut self) {
        // SAFETY: each closed once; the context is freed after them.
        unsafe {
            let shim = (*self.context).shim;
            if !self.uc.is_null() {
                (self.unicorn.uc_close)(self.uc);
            }
            if !shim.is_null() {
                (self.unicorn.a64_close)(shim);
            }
            drop(Box::from_raw(self.context));
        }
    }
}
