// SPDX-License-Identifier: Apache-2.0
//! KVM on an ARM64 Linux host: one VM, one vCPU, an AArch64 guest or, where
//! the cores have AArch32 at EL1, a 32-bit one.
//!
//! **Untested: compiled and linked for aarch64-linux, never run.** Numbers and
//! structures follow `linux/kvm.h`, `asm/kvm.h` and `Documentation/virt/kvm`
//! of Linux 6.18.
//!
//! No in-kernel interrupt controller is created, so the machine's own GIC
//! serves the guest and the CPU line is driven with `KVM_IRQ_LINE`. Unlike
//! Hypervisor.framework, KVM waits out WFI inside `KVM_RUN`: an idle guest
//! spends host time, and [`Exit::Wfi`] is never reported.

use crate::watchdog::Watchdog;
use std::ffi::{c_int, c_ulong, c_void};
use std::fs::File;
use std::marker::PhantomData;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::sync::atomic::{AtomicU8, Ordering::SeqCst};
use std::sync::Arc;
use sweepersim_cpu::vcpu::{Access, Exit, Kick, Reg, Vcpu};
use sweepersim_error::{Context, Error};

unsafe extern "C" {
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
    fn mmap(
        addr: *mut c_void,
        len: usize,
        prot: c_int,
        flags: c_int,
        fd: c_int,
        offset: i64,
    ) -> *mut c_void;
    fn munmap(addr: *mut c_void, len: usize) -> c_int;
    fn pthread_self() -> usize;
    fn pthread_kill(thread: usize, signal: c_int) -> c_int;
    fn signal(signum: c_int, handler: extern "C" fn(c_int)) -> usize;
}

const fn request(direction: c_ulong, number: c_ulong, size: usize) -> c_ulong {
    (direction << 30) | ((size as c_ulong) << 16) | (0xae << 8) | number
}
const fn io(number: c_ulong) -> c_ulong {
    request(0, number, 0)
}
const fn iow<T>(number: c_ulong) -> c_ulong {
    request(1, number, std::mem::size_of::<T>())
}
const fn ior<T>(number: c_ulong) -> c_ulong {
    request(2, number, std::mem::size_of::<T>())
}

#[repr(C)]
struct MemoryRegion {
    slot: u32,
    flags: u32,
    guest_phys_addr: u64,
    memory_size: u64,
    userspace_addr: u64,
}

#[repr(C)]
struct OneReg {
    id: u64,
    addr: u64,
}

#[repr(C)]
struct IrqLevel {
    irq: u32,
    level: u32,
}

#[repr(C)]
#[derive(Default)]
struct VcpuInit {
    target: u32,
    features: [u32; 7],
}

const GET_API_VERSION: c_ulong = io(0x00);
const CREATE_VM: c_ulong = io(0x01);
const CHECK_EXTENSION: c_ulong = io(0x03);
const GET_VCPU_MMAP_SIZE: c_ulong = io(0x04);
const CREATE_VCPU: c_ulong = io(0x41);
const RUN: c_ulong = io(0x80);
const SET_USER_MEMORY_REGION: c_ulong = iow::<MemoryRegion>(0x46);
const IRQ_LINE: c_ulong = iow::<IrqLevel>(0x61);
const GET_ONE_REG: c_ulong = iow::<OneReg>(0xab);
const SET_ONE_REG: c_ulong = iow::<OneReg>(0xac);
const ARM_VCPU_INIT: c_ulong = iow::<VcpuInit>(0xae);
const ARM_PREFERRED_TARGET: c_ulong = ior::<VcpuInit>(0xaf);

const CAP_ARM_EL1_32BIT: c_ulong = 93;
const CAP_IMMEDIATE_EXIT: c_ulong = 136;
const CAP_ARM_USER_IRQ: c_ulong = 144;

const FEATURE_EL1_32BIT: u32 = 1;
const FEATURE_PSCI_0_2: u32 = 2;

const EXIT_MMIO: u32 = 6;
const EXIT_SHUTDOWN: u32 = 8;
const EXIT_FAIL_ENTRY: u32 = 9;
const EXIT_INTR: u32 = 10;
const EXIT_INTERNAL_ERROR: u32 = 17;
const EXIT_SYSTEM_EVENT: u32 = 24;
const SYSTEM_EVENT_SHUTDOWN: u32 = 1;
const SYSTEM_EVENT_RESET: u32 = 2;

// Offsets in `struct kvm_run`.
const RUN_IMMEDIATE_EXIT: usize = 1;
const RUN_EXIT_REASON: usize = 8;
const RUN_UNION: usize = 32;
const MMIO_DATA: usize = RUN_UNION + 8;
const MMIO_LEN: usize = RUN_UNION + 16;
const MMIO_IS_WRITE: usize = RUN_UNION + 20;

const REG_ARM64: u64 = 0x6000_0000_0000_0000;
const REG_SIZE_U64: u64 = 0x0030_0000_0000_0000;
const REG_CORE: u64 = 0x0010 << 16;
const REG_SYSREG: u64 = 0x0013 << 16;

const fn sysreg(op0: u64, op1: u64, crn: u64, crm: u64, op2: u64) -> u64 {
    REG_ARM64
        | REG_SIZE_U64
        | REG_SYSREG
        | (op0 << 14)
        | (op1 << 11)
        | (crn << 7)
        | (crm << 3)
        | op2
}
// As the UAPI has them: CVAL and CNT carry each other's encodings.
const TIMER_CTL: u64 = sysreg(3, 3, 14, 3, 1);
const TIMER_CVAL: u64 = sysreg(3, 3, 14, 0, 2);
const TIMER_CNT: u64 = sysreg(3, 3, 14, 3, 2);

/// Offsets in `struct kvm_regs`, in 32-bit words. An AArch32 guest's R0..R12
/// are the first thirteen, its PC and CPSR are `pc` and `pstate`.
fn core_reg(reg: Reg) -> Result<u64, Error> {
    let words = match reg {
        Reg::X(n @ 0..=30) => u64::from(n) * 2,
        Reg::X(n) => return Err(Error::fault(format!("no register X{n}"))),
        Reg::Pc => 64,
        Reg::Pstate => 66,
    };
    Ok(REG_ARM64 | REG_SIZE_U64 | REG_CORE | words)
}

fn os(what: &str) -> Error {
    let e = std::io::Error::last_os_error();
    Error::io(format!("{what}: {e}"), e)
}

fn check(what: &str, result: c_int) -> Result<c_int, Error> {
    if result < 0 {
        Err(os(what))
    } else {
        Ok(result)
    }
}

fn open() -> Result<File, Error> {
    let kvm = File::options()
        .read(true)
        .write(true)
        .open("/dev/kvm")
        .context("/dev/kvm")?;
    // SAFETY: the request takes no pointer.
    let version = check("KVM_GET_API_VERSION", unsafe {
        ioctl(kvm.as_raw_fd(), GET_API_VERSION, 0u64)
    })?;
    if version != 12 {
        return Err(Error::fault(format!("KVM API version {version}, not 12")));
    }
    Ok(kvm)
}

fn extension(fd: c_int, capability: c_ulong) -> bool {
    // SAFETY: the request takes a number, no pointer.
    unsafe { ioctl(fd, CHECK_EXTENSION, capability) > 0 }
}

/// Whether KVM opens, and whether its guests may be AArch32 at EL1.
pub fn probe() -> (bool, bool) {
    match open() {
        Ok(kvm) => (true, extension(kvm.as_raw_fd(), CAP_ARM_EL1_32BIT)),
        Err(_) => (false, false),
    }
}

/// The signal only has to interrupt `KVM_RUN`.
extern "C" fn nothing(_: c_int) {}
const SIGUSR1: c_int = 10;

pub struct Kvm {
    // Declared first: the thread that signals ends before the vCPU goes.
    watchdog: Option<Watchdog>,
    run: *mut u8,
    run_len: usize,
    vcpu: OwnedFd,
    vm: OwnedFd,
    hz: u64,
    counter: u64,
    irq: bool,
    pending_read: bool,
    slots: u32,
    /// A vCPU belongs to the thread that created it.
    _thread_bound: PhantomData<*const ()>,
}

fn counter_frequency() -> u64 {
    let hz: u64;
    // SAFETY: CNTFRQ_EL0 is readable at EL0.
    unsafe { std::arch::asm!("mrs {}, cntfrq_el0", out(reg) hz, options(nomem, nostack)) };
    hz
}

impl Kvm {
    pub fn new() -> Result<Self, Error> {
        Self::create(false)
    }

    /// A vCPU that runs AArch32 at EL1.
    pub fn new_aarch32() -> Result<Self, Error> {
        Self::create(true)
    }

    fn create(aarch32: bool) -> Result<Self, Error> {
        let kvm = open()?;
        let fd = kvm.as_raw_fd();
        for (capability, name) in [
            (CAP_ARM_USER_IRQ, "KVM_CAP_ARM_USER_IRQ"),
            (CAP_IMMEDIATE_EXIT, "KVM_CAP_IMMEDIATE_EXIT"),
        ] {
            if !extension(fd, capability) {
                return Err(Error::fault(format!("this kernel lacks {name}")));
            }
        }
        if aarch32 && !extension(fd, CAP_ARM_EL1_32BIT) {
            return Err(Error::fault("this host's cores have no AArch32 at EL1"));
        }
        // SAFETY: the request takes a number and returns a new descriptor.
        let vm = check("KVM_CREATE_VM", unsafe { ioctl(fd, CREATE_VM, 0u64) })?;
        // SAFETY: a new descriptor that is ours.
        let vm = unsafe { OwnedFd::from_raw_fd(vm) };
        // SAFETY: the request takes a number and returns a new descriptor.
        let vcpu = check("KVM_CREATE_VCPU", unsafe {
            ioctl(vm.as_raw_fd(), CREATE_VCPU, 0u64)
        })?;
        // SAFETY: as above.
        let vcpu = unsafe { OwnedFd::from_raw_fd(vcpu) };
        let mut init = VcpuInit::default();
        // SAFETY: `init` is the `kvm_vcpu_init` the request reads or writes, live for the call.
        check("KVM_ARM_PREFERRED_TARGET", unsafe {
            ioctl(vm.as_raw_fd(), ARM_PREFERRED_TARGET, &mut init)
        })?;
        init.features[0] |= 1 << FEATURE_PSCI_0_2;
        if aarch32 {
            init.features[0] |= 1 << FEATURE_EL1_32BIT;
        }
        // SAFETY: `init` is the `kvm_vcpu_init` the request reads or writes, live for the call.
        check("KVM_ARM_VCPU_INIT", unsafe {
            ioctl(vcpu.as_raw_fd(), ARM_VCPU_INIT, &init)
        })?;
        // SAFETY: the request takes a number.
        let size = check("KVM_GET_VCPU_MMAP_SIZE", unsafe {
            ioctl(fd, GET_VCPU_MMAP_SIZE, 0u64)
        })?;
        let run_len = size as usize;
        // PROT_READ | PROT_WRITE, MAP_SHARED.
        // SAFETY: a new mapping where the kernel chooses; the result is checked.
        let run = unsafe { mmap(std::ptr::null_mut(), run_len, 3, 1, vcpu.as_raw_fd(), 0) };
        if run as isize == -1 {
            return Err(os("map the vCPU's run structure"));
        }
        let run = run.cast::<u8>();
        // SAFETY: the handler does nothing, so it is async-signal-safe.
        unsafe { signal(SIGUSR1, nothing) };
        // SAFETY: no arguments.
        let thread = unsafe { pthread_self() };
        let flag = run as usize + RUN_IMMEDIATE_EXIT;
        let watchdog = Watchdog::new(move || {
            // SAFETY: the run structure stays mapped, and the thread alive,
            // while the watchdog lives. The flag covers a signal that lands
            // before KVM_RUN is entered.
            unsafe {
                (*(flag as *const AtomicU8)).store(1, SeqCst);
                pthread_kill(thread, SIGUSR1);
            }
        });
        let watchdog = match watchdog {
            Ok(watchdog) => watchdog,
            Err(e) => {
                // SAFETY: the mapping made above, which nothing else holds.
                unsafe { munmap(run.cast(), run_len) };
                return Err(e);
            }
        };
        Ok(Self {
            watchdog: Some(watchdog),
            run,
            run_len,
            vcpu,
            vm,
            hz: counter_frequency(),
            counter: 0,
            irq: false,
            pending_read: false,
            slots: 0,
            _thread_bound: PhantomData,
        })
    }

    fn get(&self, id: u64) -> Result<u64, Error> {
        let mut value = 0u64;
        let reg = OneReg {
            id,
            addr: std::ptr::addr_of_mut!(value) as u64,
        };
        // SAFETY: `reg` points at `value`, which has the 8 bytes its 64-bit id names.
        check("KVM_GET_ONE_REG", unsafe {
            ioctl(self.vcpu.as_raw_fd(), GET_ONE_REG, &reg)
        })?;
        Ok(value)
    }

    fn put(&mut self, id: u64, value: u64) -> Result<(), Error> {
        let reg = OneReg {
            id,
            addr: std::ptr::addr_of!(value) as u64,
        };
        // SAFETY: `reg` points at `value`, 8 readable bytes, live for the call.
        check("KVM_SET_ONE_REG", unsafe {
            ioctl(self.vcpu.as_raw_fd(), SET_ONE_REG, &reg)
        })?;
        Ok(())
    }

    /// Read a field of `struct kvm_run`, which the kernel writes.
    fn field<T: Copy>(&self, offset: usize) -> T {
        assert!(offset + std::mem::size_of::<T>() <= self.run_len);
        // SAFETY: inside the mapping (asserted); the offsets used are aligned and `T` is only
        // integers.
        unsafe { self.run.add(offset).cast::<T>().read_volatile() }
    }

    fn exit(&mut self) -> Exit {
        match self.field::<u32>(RUN_EXIT_REASON) {
            EXIT_MMIO => {
                let address = self.field::<u64>(RUN_UNION);
                let size = self.field::<u32>(MMIO_LEN).min(8) as u8;
                let access = if self.field::<u8>(MMIO_IS_WRITE) != 0 {
                    let mut data = self.field::<[u8; 8]>(MMIO_DATA);
                    data[usize::from(size)..].fill(0);
                    Access::Write(u64::from_le_bytes(data))
                } else {
                    self.pending_read = true;
                    Access::Read
                };
                Exit::Mmio {
                    address,
                    size,
                    access,
                }
            }
            // The level of the guest's timer changed.
            EXIT_INTR => Exit::Timer,
            EXIT_SYSTEM_EVENT => match self.field::<u32>(RUN_UNION) {
                SYSTEM_EVENT_SHUTDOWN => Exit::End { reset: false },
                SYSTEM_EVENT_RESET => Exit::End { reset: true },
                other => Exit::Fault(format!("system event {other}")),
            },
            EXIT_SHUTDOWN => Exit::End { reset: false },
            EXIT_FAIL_ENTRY => Exit::Fault(format!(
                "KVM could not enter the guest: {:#x}",
                self.field::<u64>(RUN_UNION)
            )),
            EXIT_INTERNAL_ERROR => Exit::Fault(format!(
                "KVM internal error {}",
                self.field::<u32>(RUN_UNION)
            )),
            other => Exit::Fault(format!("unexpected KVM exit {other}")),
        }
    }
}

impl Vcpu for Kvm {
    /// # Safety
    /// As [`Vcpu::map`]: the memory stays valid and unmoved while the VM runs guests.
    unsafe fn map(&mut self, guest: u64, host: *mut u8, len: usize) -> Result<(), Error> {
        let region = MemoryRegion {
            slot: self.slots,
            flags: 0,
            guest_phys_addr: guest,
            memory_size: len as u64,
            userspace_addr: host as u64,
        };
        // SAFETY: `region` is live for the call; the caller keeps the memory it names valid.
        check("KVM_SET_USER_MEMORY_REGION", unsafe {
            ioctl(self.vm.as_raw_fd(), SET_USER_MEMORY_REGION, &region)
        })?;
        self.slots += 1;
        Ok(())
    }

    fn reg(&self, reg: Reg) -> Result<u64, Error> {
        self.get(core_reg(reg)?)
    }

    fn set_reg(&mut self, reg: Reg, value: u64) -> Result<(), Error> {
        self.put(core_reg(reg)?, value)
    }

    fn counter_hz(&self) -> u64 {
        self.hz
    }

    fn counter(&self) -> u64 {
        self.counter
    }

    fn set_counter(&mut self, value: u64) {
        self.counter = value;
    }

    fn timer(&self) -> Result<Option<u64>, Error> {
        if self.get(TIMER_CTL)? & 3 != 1 {
            return Ok(None);
        }
        Ok(Some(self.get(TIMER_CVAL)?))
    }

    fn set_irq(&mut self, level: bool) -> Result<(), Error> {
        if level != self.irq {
            // KVM_ARM_IRQ_TYPE_CPU, vCPU 0, KVM_ARM_IRQ_CPU_IRQ.
            let line = IrqLevel {
                irq: 0,
                level: level.into(),
            };
            // SAFETY: `line` is the `kvm_irq_level` the request reads.
            check("KVM_IRQ_LINE", unsafe {
                ioctl(self.vm.as_raw_fd(), IRQ_LINE, &line)
            })?;
            self.irq = level;
        }
        Ok(())
    }

    fn run(&mut self, deadline: u64) -> Result<Exit, Error> {
        // Writing the counter sets its offset: resume where the guest left.
        self.put(TIMER_CNT, self.counter)?;
        let watchdog = self
            .watchdog
            .as_ref()
            .ok_or_else(|| Error::fault("the vCPU is gone"))?;
        match deadline {
            u64::MAX => watchdog.disarm(),
            at => {
                let ticks = at.saturating_sub(self.counter);
                let ns = u128::from(ticks) * 1_000_000_000 / u128::from(self.hz.max(1));
                watchdog.arm(ns.min(u128::from(u64::MAX)) as u64);
            }
        }
        // SAFETY: `KVM_RUN` takes no argument; the guest reaches only what `map` was given.
        let ran = unsafe { ioctl(self.vcpu.as_raw_fd(), RUN, 0u64) };
        let error = (ran < 0).then(std::io::Error::last_os_error);
        watchdog.disarm();
        // SAFETY: inside the mapping.
        unsafe { (*self.run.add(RUN_IMMEDIATE_EXIT).cast::<AtomicU8>()).store(0, SeqCst) };
        self.counter = self.get(TIMER_CNT)?;
        match error {
            None => Ok(self.exit()),
            Some(e) if e.kind() == std::io::ErrorKind::Interrupted => Ok(Exit::Interrupted),
            Some(e) => Err(Error::fault(format!("KVM_RUN: {e}"))),
        }
    }

    fn complete_read(&mut self, value: u64) -> Result<(), Error> {
        if !std::mem::take(&mut self.pending_read) {
            return Err(Error::fault("no read to complete"));
        }
        // SAFETY: inside the mapping; the next KVM_RUN takes the bytes.
        unsafe {
            self.run
                .add(MMIO_DATA)
                .cast::<[u8; 8]>()
                .write_volatile(value.to_le_bytes())
        };
        Ok(())
    }

    fn kicker(&self) -> Arc<dyn Kick> {
        match &self.watchdog {
            Some(watchdog) => Arc::new(watchdog.trigger()),
            None => unreachable!("taken only by drop"),
        }
    }
}

impl Drop for Kvm {
    fn drop(&mut self) {
        // The watchdog writes into the mapping: it ends first. A kick that
        // comes later does nothing.
        drop(self.watchdog.take());
        // SAFETY: the mapping made in `create`; the watchdog that wrote to it has ended.
        unsafe { munmap(self.run.cast(), self.run_len) };
    }
}
