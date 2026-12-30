// SPDX-License-Identifier: Apache-2.0
//! Hypervisor.framework on Apple Silicon: one VM, AArch64 guests, one vCPU
//! or several, each on its own thread.
//! Declarations follow the SDK's `hv_vm.h`, `hv_vcpu.h` and `hv_vcpu_types.h`.
//!
//! The framework's GIC is not used: with it the kernel side serves WFI and the
//! timer, and the simulator would not own the clock. Interrupts come from the
//! machine's own controller through the vCPU's IRQ input.

use crate::watchdog::Watchdog;
use std::cell::Cell;
use std::ffi::c_void;
use std::marker::PhantomData;
use std::sync::atomic::{AtomicU64, Ordering::SeqCst};
use std::sync::{Arc, Mutex, MutexGuard};
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Reg, Sibling, Vcpu};
use sweepersim_error::Error;

type HvReturn = i32;
type HvVcpu = u64;

#[repr(C)]
struct ExitException {
    syndrome: u64,
    virtual_address: u64,
    physical_address: u64,
}

#[repr(C)]
struct ExitInfo {
    reason: u32,
    exception: ExitException,
}

const REASON_CANCELED: u32 = 0;
const REASON_EXCEPTION: u32 = 1;
const REASON_VTIMER: u32 = 2;

const HV_REG_X0: u32 = 0;
const HV_REG_PC: u32 = 31;
const HV_REG_CPSR: u32 = 34;
const SYS_MPIDR_EL1: u16 = 0xc005;
const SYS_CNTV_CTL: u16 = 0xdf19;
const SYS_CNTV_CVAL: u16 = 0xdf1a;
const MEMORY_RWX: u64 = 1 | 2 | 4;
const INTERRUPT_IRQ: u32 = 0;

fn ticks_to_ns(ticks: u64, hz: u64) -> u64 {
    (u128::from(ticks) * 1_000_000_000 / u128::from(hz)).min(u128::from(u64::MAX)) as u64
}

#[link(name = "Hypervisor", kind = "framework")]
unsafe extern "C" {
    fn hv_vm_create(config: *mut c_void) -> HvReturn;
    fn hv_vm_destroy() -> HvReturn;
    fn hv_vm_map(addr: *mut c_void, ipa: u64, size: usize, flags: u64) -> HvReturn;
    fn hv_vcpu_create(
        vcpu: *mut HvVcpu,
        exit: *mut *const ExitInfo,
        config: *mut c_void,
    ) -> HvReturn;
    fn hv_vcpu_destroy(vcpu: HvVcpu) -> HvReturn;
    fn hv_vcpu_run(vcpu: HvVcpu) -> HvReturn;
    fn hv_vcpu_get_exec_time(vcpu: HvVcpu, time: *mut u64) -> HvReturn;
    fn hv_vcpus_exit(vcpus: *mut HvVcpu, count: u32) -> HvReturn;
    fn hv_vcpu_get_reg(vcpu: HvVcpu, reg: u32, value: *mut u64) -> HvReturn;
    fn hv_vcpu_set_reg(vcpu: HvVcpu, reg: u32, value: u64) -> HvReturn;
    fn hv_vcpu_get_sys_reg(vcpu: HvVcpu, reg: u16, value: *mut u64) -> HvReturn;
    fn hv_vcpu_set_sys_reg(vcpu: HvVcpu, reg: u16, value: u64) -> HvReturn;
    fn hv_vcpu_set_pending_interrupt(vcpu: HvVcpu, kind: u32, pending: bool) -> HvReturn;
    fn hv_vcpu_set_vtimer_mask(vcpu: HvVcpu, masked: bool) -> HvReturn;
    fn hv_vcpu_set_vtimer_offset(vcpu: HvVcpu, offset: u64) -> HvReturn;
}

#[repr(C)]
struct Timebase {
    numer: u32,
    denom: u32,
}

unsafe extern "C" {
    fn mach_absolute_time() -> u64;
    fn mach_timebase_info(info: *mut Timebase) -> i32;
    fn pthread_set_qos_class_self_np(qos: u32, relative: i32) -> i32;
}

/// QOS_CLASS_USER_INTERACTIVE for the deadline thread.
pub(crate) fn watchdog_priority() {
    // SAFETY: changes only the calling thread's scheduling class.
    unsafe { pthread_set_qos_class_self_np(0x21, 0) };
}

fn check(what: &str, code: HvReturn) -> Result<(), Error> {
    let name = match code as u32 {
        0 => return Ok(()),
        0xfae9_4001 => "HV_ERROR",
        0xfae9_4002 => "HV_BUSY",
        0xfae9_4003 => "HV_BAD_ARGUMENT",
        0xfae9_4005 => "HV_NO_RESOURCES",
        0xfae9_4006 => "HV_NO_DEVICE",
        0xfae9_4007 => "HV_DENIED (is the program signed with com.apple.security.hypervisor?)",
        0xfae9_4008 => "HV_FAULT",
        0xfae9_400f => "HV_UNSUPPORTED",
        _ => "unknown",
    };
    Err(Error::fault(format!(
        "{what}: {name} ({:#010x})",
        code as u32
    )))
}

/// The framework allows one VM per process.
static VM: Mutex<()> = Mutex::new(());

thread_local! {
    /// This thread holds `VM`: waiting for it again would never end.
    static HOLDS_VM: Cell<bool> = const { Cell::new(false) };
}

/// Whether this process may create a VM now. Blocks while another is alive.
pub fn available() -> bool {
    if HOLDS_VM.get() {
        return true;
    }
    let _one = VM.lock().unwrap_or_else(|e| e.into_inner());
    // SAFETY: created and destroyed under the lock, with no vCPU.
    unsafe {
        if hv_vm_create(std::ptr::null_mut()) != 0 {
            return false;
        }
        hv_vm_destroy();
    }
    true
}

pub struct Hvf {
    vcpu: HvVcpu,
    exit: *const ExitInfo,
    watchdog: Option<Watchdog>,
    hz: u64,
    /// The guest counter while the guest is not running, unless it is shared.
    counter: u64,
    /// The host's counter less the guest's, where CPUs share one.
    offset: Option<Arc<AtomicU64>>,
    irq: bool,
    timer_masked: bool,
    /// Of the read being served: its register, whether it sign-extends,
    /// whether it is 64-bit, and its size.
    pending_read: Option<(u8, bool, bool, u8)>,
    /// Trapped system register accesses answered with zero / ignored.
    pub trapped_sys: u64,
    /// Held by the CPU that made the VM.
    one: Option<MutexGuard<'static, ()>>,
    /// A vCPU belongs to the thread that created it.
    _thread_bound: PhantomData<*const ()>,
}

impl Hvf {
    /// Waits while another thread of the process has a VM.
    pub fn new() -> Result<Self, Error> {
        if HOLDS_VM.get() {
            return Err(Error::fault(
                "this thread already has a VM, and a process can have only one",
            ));
        }
        let one = VM.lock().unwrap_or_else(|e| e.into_inner());
        let mut timebase = Timebase { numer: 0, denom: 0 };
        // SAFETY: `timebase` is a writable `mach_timebase_info` record.
        unsafe { mach_timebase_info(&mut timebase) };
        if timebase.numer == 0 {
            return Err(Error::fault("mach_timebase_info failed"));
        }
        let hz = 1_000_000_000u64 * u64::from(timebase.denom) / u64::from(timebase.numer);
        // SAFETY: the only VM of the process, guarded by `VM`.
        check("hv_vm_create", unsafe {
            hv_vm_create(std::ptr::null_mut())
        })?;
        let cpu = Self::create(0, hz);
        match cpu {
            Ok(mut cpu) => {
                HOLDS_VM.set(true);
                cpu.one = Some(one);
                Ok(cpu)
            }
            Err(e) => {
                // SAFETY: the VM made above, which has no vCPU: `create` failed.
                unsafe { hv_vm_destroy() };
                Err(e)
            }
        }
    }

    /// vCPU `index` of the process's VM, on the calling thread.
    fn create(index: u32, hz: u64) -> Result<Self, Error> {
        let mut vcpu = 0;
        let mut exit = std::ptr::null();
        // SAFETY: `vcpu` and `exit` are writable, and a null configuration is the default.
        check("hv_vcpu_create", unsafe {
            hv_vcpu_create(&mut vcpu, &mut exit, std::ptr::null_mut())
        })?;
        // SAFETY: `vcpu` was just created on this thread.
        let watchdog = check("set MPIDR_EL1", unsafe {
            hv_vcpu_set_sys_reg(vcpu, SYS_MPIDR_EL1, 0x8000_0000 | u64::from(index))
        })
        .and_then(|()| {
            Watchdog::new(move || {
                let mut id = vcpu;
                // SAFETY: the watchdog is dropped before the vCPU.
                unsafe { hv_vcpus_exit(&mut id, 1) };
            })
        });
        let watchdog = match watchdog {
            Ok(watchdog) => watchdog,
            Err(e) => {
                // SAFETY: this thread made the vCPU, and nothing else holds it.
                unsafe { hv_vcpu_destroy(vcpu) };
                return Err(e);
            }
        };
        // QOS_CLASS_USER_INITIATED for the vCPU thread.
        // SAFETY: changes only the calling thread's scheduling class.
        unsafe { pthread_set_qos_class_self_np(0x19, 0) };
        Ok(Self {
            vcpu,
            exit,
            watchdog: Some(watchdog),
            hz,
            counter: 0,
            offset: None,
            irq: false,
            timer_masked: false,
            pending_read: None,
            trapped_sys: 0,
            one: None,
            _thread_bound: PhantomData,
        })
    }

    /// CPU time the vCPU has executed.
    pub fn exec_time_ns(&self) -> Result<u64, Error> {
        let mut ticks = 0;
        // SAFETY: `self.vcpu` is live and of this thread; the result is writable.
        check("hv_vcpu_get_exec_time", unsafe {
            hv_vcpu_get_exec_time(self.vcpu, &mut ticks)
        })?;
        Ok(ticks_to_ns(ticks, self.hz))
    }

    fn sys(&self, reg: u16) -> Result<u64, Error> {
        let mut value = 0;
        // SAFETY: `self.vcpu` is live and of this thread; the result is writable.
        check("hv_vcpu_get_sys_reg", unsafe {
            hv_vcpu_get_sys_reg(self.vcpu, reg, &mut value)
        })?;
        Ok(value)
    }

    fn gpr(&self, n: u8) -> Result<u64, Error> {
        if n == 31 {
            return Ok(0); // XZR as a source.
        }
        self.reg(Reg::X(n))
    }

    fn advance(&mut self, by: u64) -> Result<(), Error> {
        let pc = self.reg(Reg::Pc)?;
        self.set_reg(Reg::Pc, pc + by)
    }

    fn exception(&mut self) -> Result<Exit, Error> {
        // SAFETY: the framework wrote the exit record before `run` returned.
        let (syndrome, address, far) = unsafe {
            let e = &(*self.exit).exception;
            (e.syndrome, e.physical_address, e.virtual_address)
        };
        let class = (syndrome >> 26) & 0x3f;
        let length = if syndrome & (1 << 25) != 0 { 4 } else { 2 };
        match class {
            // WFI; or WFE, which waits for another CPU's store: the guest
            // goes on and looks again.
            0x01 => {
                self.advance(length)?;
                Ok(if syndrome & 1 == 0 {
                    Exit::Wfi
                } else {
                    Exit::Interrupted
                })
            }
            // HVC: PC is already past it. SMC: it is not.
            0x16 => Ok(Exit::Call),
            0x17 => {
                self.advance(4)?;
                Ok(Exit::Call)
            }
            // MSR, MRS or system instruction the framework leaves to us:
            // read as zero, write ignored, except the physical counter.
            0x18 => {
                let rt = ((syndrome >> 5) & 31) as u8;
                if syndrome & 1 != 0 && rt != 31 {
                    let encoding = syndrome & 0x3f_fc1e;
                    // op0=3 op1=3 CRn=14 CRm=0 op2=1: CNTPCT_EL0.
                    let physical_counter = (3 << 20) | (1 << 17) | (3 << 14) | (14 << 10);
                    let value = if encoding == physical_counter {
                        self.counter()
                    } else {
                        0
                    };
                    self.set_reg(Reg::X(rt), value)?;
                }
                self.trapped_sys += 1;
                self.advance(4)?;
                // Nothing for the machine to do; it enters again.
                Ok(Exit::Interrupted)
            }
            // Data abort from a lower level: a device access.
            0x24 => {
                let pc = self.reg(Reg::Pc)?;
                if syndrome & (1 << 7) != 0 {
                    return Ok(Exit::Fault(format!(
                        "page-table walk into {address:#x}, pc {pc:#x}"
                    )));
                }
                if syndrome & (1 << 24) == 0 {
                    return Ok(Exit::Fault(format!(
                        "access to {address:#x} (va {far:#x}) by an instruction the CPU does not describe \
                         (pair or writeback load/store on a device or unmapped address), pc {pc:#x}"
                    )));
                }
                let size = 1u8 << ((syndrome >> 22) & 3);
                let rt = ((syndrome >> 16) & 31) as u8;
                let access = if syndrome & (1 << 6) != 0 {
                    let mask = if size == 8 {
                        u64::MAX
                    } else {
                        (1u64 << (8 * size)) - 1
                    };
                    Access::Write(self.gpr(rt)? & mask)
                } else {
                    let signed = syndrome & (1 << 21) != 0;
                    let wide = syndrome & (1 << 15) != 0;
                    self.pending_read = Some((rt, signed, wide, size));
                    Access::Read
                };
                self.advance(length)?;
                Ok(Exit::Mmio {
                    address,
                    size,
                    access,
                })
            }
            0x20 => {
                let pc = self.reg(Reg::Pc)?;
                Ok(Exit::Fault(format!(
                    "instruction fetch from unmapped {address:#x}, pc {pc:#x}"
                )))
            }
            _ => {
                let pc = self.reg(Reg::Pc)?;
                Ok(Exit::Fault(format!(
                    "exception class {class:#x}, syndrome {syndrome:#x}, pc {pc:#x}"
                )))
            }
        }
    }
}

impl Vcpu for Hvf {
    /// # Safety
    /// As [`Vcpu::map`]: the memory stays valid and unmoved while the VM runs guests.
    unsafe fn map(&mut self, guest: u64, host: *mut u8, len: usize) -> Result<(), Error> {
        // SAFETY: the caller keeps `len` bytes at `host` valid while the guest can reach them.
        check("hv_vm_map", unsafe {
            hv_vm_map(host.cast(), guest, len, MEMORY_RWX)
        })
    }

    fn reg(&self, reg: Reg) -> Result<u64, Error> {
        let mut value = 0;
        let id = hv_reg(reg)?;
        // SAFETY: `self.vcpu` is live and of this thread; `value` is writable.
        check("hv_vcpu_get_reg", unsafe {
            hv_vcpu_get_reg(self.vcpu, id, &mut value)
        })?;
        Ok(value)
    }

    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), Error> {
        let id = hv_reg(reg)?;
        // SAFETY: `self.vcpu` is live and of this thread.
        check("hv_vcpu_set_reg", unsafe {
            hv_vcpu_set_reg(self.vcpu, id, value)
        })
    }

    fn counter_hz(&self) -> u64 {
        self.hz
    }

    fn counter(&self) -> u64 {
        match &self.offset {
            // SAFETY: no arguments.
            Some(offset) => unsafe { mach_absolute_time() }.wrapping_sub(offset.load(SeqCst)),
            None => self.counter,
        }
    }

    fn set_counter(&mut self, value: u64) {
        match &self.offset {
            Some(offset) => {
                // SAFETY: no arguments.
                let now = unsafe { mach_absolute_time() };
                offset.store(now.wrapping_sub(value), SeqCst);
            }
            None => self.counter = value,
        }
    }

    fn timer(&self) -> Result<Option<u64>, Error> {
        // ENABLE set, IMASK clear.
        if self.sys(SYS_CNTV_CTL)? & 3 != 1 {
            return Ok(None);
        }
        Ok(Some(self.sys(SYS_CNTV_CVAL)?))
    }

    fn mask_timer(&mut self, masked: bool) {
        self.timer_masked = masked;
    }

    fn set_irq(&mut self, level: bool) -> Result<(), Error> {
        self.irq = level;
        Ok(())
    }

    fn run(&mut self, deadline: u64) -> Result<Exit, Error> {
        // Not judged by the counter now: a timer that fell due since the
        // machine looked would be masked without anyone having seen it.
        let counter = self.counter();
        // SAFETY: `self.vcpu` is live and of this thread; the argument is a value.
        check("hv_vcpu_set_vtimer_mask", unsafe {
            hv_vcpu_set_vtimer_mask(self.vcpu, self.timer_masked)
        })?;
        // Pending interrupts are cleared by every return from run.
        // SAFETY: `self.vcpu` is live and of this thread; the argument is a value.
        check("hv_vcpu_set_pending_interrupt", unsafe {
            hv_vcpu_set_pending_interrupt(self.vcpu, INTERRUPT_IRQ, self.irq)
        })?;
        // CNTVCT = mach_absolute_time - offset: resume where the guest left,
        // or where the CPUs' shared counter is.
        let offset = match &self.offset {
            Some(offset) => offset.load(SeqCst),
            // SAFETY: no arguments.
            None => unsafe { mach_absolute_time() }.wrapping_sub(self.counter),
        };
        // SAFETY: `self.vcpu` is live and of this thread; the argument is a value.
        check("hv_vcpu_set_vtimer_offset", unsafe {
            hv_vcpu_set_vtimer_offset(self.vcpu, offset)
        })?;
        let watchdog = self
            .watchdog
            .as_ref()
            .ok_or_else(|| Error::fault("the vCPU is gone"))?;
        match deadline {
            u64::MAX => watchdog.disarm(),
            at => watchdog.arm(ticks_to_ns(at.saturating_sub(counter), self.hz)),
        }
        // SAFETY: `self.vcpu` is live and of this thread; the guest reaches only what `map` was
        // given.
        let ran = unsafe { hv_vcpu_run(self.vcpu) };
        // SAFETY: no arguments.
        self.counter = unsafe { mach_absolute_time() }.wrapping_sub(offset);
        watchdog.disarm();
        check("hv_vcpu_run", ran)?;
        // SAFETY: the exit record of this vCPU, written before `hv_vcpu_run` returned.
        match unsafe { (*self.exit).reason } {
            REASON_CANCELED => Ok(Exit::Interrupted),
            REASON_VTIMER => Ok(Exit::Timer),
            REASON_EXCEPTION => self.exception(),
            other => Ok(Exit::Fault(format!("unknown exit reason {other}"))),
        }
    }

    fn complete_read(&mut self, value: u64) -> Result<(), Error> {
        let (rt, signed, wide, size) = self
            .pending_read
            .take()
            .ok_or_else(|| Error::fault("no read to complete"))?;
        if rt == 31 {
            return Ok(());
        }
        let shift = 64 - 8 * u32::from(size);
        let mut value = if signed {
            (((value << shift) as i64) >> shift) as u64
        } else {
            (value << shift) >> shift
        };
        if !wide {
            value &= 0xffff_ffff;
        }
        self.set_reg(Reg::X(rt), value)
    }

    fn sibling(&mut self, index: u32, offset: Arc<AtomicU64>) -> Result<Sibling<Self>, Error> {
        let counter = self.counter();
        self.offset = Some(offset.clone());
        self.set_counter(counter);
        let hz = self.hz;
        Ok(Box::new(move || {
            let mut cpu = Self::create(index, hz)?;
            cpu.offset = Some(offset);
            Ok(cpu)
        }))
    }

    fn kicker(&self) -> Arc<dyn Kick> {
        match &self.watchdog {
            Some(watchdog) => Arc::new(watchdog.trigger()),
            None => unreachable!("taken only by drop"),
        }
    }
}

fn hv_reg(reg: Reg) -> Result<u32, Error> {
    match reg {
        Reg::X(n @ 0..=30) => Ok(HV_REG_X0 + u32::from(n)),
        Reg::X(n) => Err(Error::fault(format!("no register X{n}"))),
        Reg::Pc => Ok(HV_REG_PC),
        Reg::Pstate => Ok(HV_REG_CPSR),
    }
}

impl Drop for Hvf {
    fn drop(&mut self) {
        drop(self.watchdog.take());
        // SAFETY: the watchdog, the only other user of the vCPU, is gone; this is the thread that
        // made it.
        unsafe {
            hv_vcpu_destroy(self.vcpu);
        }
        if self.one.is_some() {
            // SAFETY: this CPU made the VM; the machine dropped the other CPUs before it.
            unsafe { hv_vm_destroy() };
            HOLDS_VM.set(false);
        }
    }
}
