// SPDX-License-Identifier: GPL-2.0-only
//! Single-threaded AArch32 engine and the local Unicorn 2.1.4 R16 shims.
//!
//! Guest RAM is not ours: it is the shared-memory region the host mapped,
//! handed to Unicorn with `uc_mem_map_ptr`, so the host reads it with no copy.

use std::ffi::{c_char, c_int, c_void, CStr};
#[cfg(unix)]
use std::mem;
use std::path::Path;
use std::ptr::NonNull;
#[cfg(unix)]
use std::{ffi::CString, os::unix::ffi::OsStrExt};
use std::{ptr, slice};
use sweepersim_chip_allwinner_r16::arisc::LOW_SIZE;
use sweepersim_cpu::{CpuBackend, Limit};
use sweepersim_error::{Context, Error};
use sweepersim_worker_link::shm::Mapping;

pub const R0: c_int = 66;
pub const R1: c_int = 67;
pub const R2: c_int = 68;
pub const R12: c_int = 78;
pub const CPSR: c_int = 3;
pub const LR: c_int = 10;
pub const PC: c_int = 11;
pub const SP: c_int = 12;
pub const SPSR: c_int = 13;

/// `UC_CTL_UC_PAGE_SIZE`, write, one argument; before anything else is set.
const PAGE_SIZE: u32 = 1 | (1 << 26) | (1 << 30);
const CPU_MODEL: u32 = 7 | (1 << 26) | (1 << 30);
const HOOK_INTR: c_int = 1;
const HOOK_CODE: c_int = 1 << 2;
const HOOK_MEM_INVALID: c_int = 0x3f << 4;
const HOOK_INSN_INVALID: c_int = 1 << 14;

pub type Uc = *mut c_void;
pub type Dispatch = unsafe extern "C" fn(Uc, c_int) -> c_int;
pub type Stop = unsafe extern "C" fn(Uc) -> c_int;
pub type RegRead = unsafe extern "C" fn(Uc, c_int, *mut u32) -> c_int;
pub type MmioRead = unsafe extern "C" fn(Uc, u64, u32, *mut c_void) -> u64;
pub type MmioWrite = unsafe extern "C" fn(Uc, u64, u32, u64, *mut c_void);
pub type Intr = unsafe extern "C" fn(Uc, u32, *mut c_void);
pub type Unmapped = unsafe extern "C" fn(Uc, c_int, u64, c_int, i64, *mut c_void) -> bool;
pub type Invalid = unsafe extern "C" fn(Uc, *mut c_void) -> bool;
pub type Code = unsafe extern "C" fn(Uc, u64, u32, *mut c_void);

type HookAdd =
    unsafe extern "C" fn(Uc, *mut usize, c_int, *mut c_void, *mut c_void, u64, u64, ...) -> c_int;
type MmioMap =
    unsafe extern "C" fn(Uc, u64, usize, MmioRead, *mut c_void, MmioWrite, *mut c_void) -> c_int;
pub type InvalidateCode = unsafe extern "C" fn(Uc, u64, u64);
type InstallGenericTimer = unsafe extern "C" fn(Uc, *mut TimerState, u32) -> c_int;
type InstallTimer = unsafe extern "C" fn(
    Uc,
    *mut TimerState,
    *const u8,
    usize,
    c_int,
    c_int,
    c_int,
    *mut *mut c_void,
) -> c_int;

/// Frequency of the board's counter.
const COUNTER_HZ: u32 = sweepersim_chip_allwinner_r16::TICKS_PER_SECOND as u32;

/// Shared with `tools/unicorn/shims/timer.rs`, which keeps the layout of the first four
/// fields, and with `tools/unicorn/shims/arm_dispatch.c`, which uses all of them.
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct TimerState {
    pub value: u64,
    pub control: u32,
    pub deadline: u64,
    pub calls: u64,
    /// The virtual timer; only the generic guest timer drives it.
    pub virt_control: u32,
    pub virt_deadline: u64,
}

#[repr(C)]
#[derive(Default)]
struct ClockBudget {
    left: i64,
    hook: usize,
}

#[cfg(unix)]
unsafe extern "C" {
    fn getpagesize() -> c_int;
    fn dlopen(path: *const c_char, flags: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, name: *const c_char) -> *mut c_void;
    fn dlerror() -> *const c_char;
    fn dlclose(handle: *mut c_void) -> c_int;
}

#[cfg(unix)]
fn loader_error() -> String {
    // SAFETY: `dlerror` returns null or a NUL-terminated string, copied before another loader call.
    unsafe {
        let error = dlerror();
        if error.is_null() {
            "dynamic loader error".into()
        } else {
            CStr::from_ptr(error).to_string_lossy().into_owned()
        }
    }
}

#[cfg(unix)]
struct Library(*mut c_void);

#[cfg(unix)]
impl Library {
    fn open(path: &Path, global: bool) -> Result<Self, Error> {
        let path = path.canonicalize().context(path.display())?;
        let name = CString::new(path.as_os_str().as_bytes())
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        // Unicorn must be global for the shims' imports. The Darwin bits
        // would select RTLD_DEEPBIND / RTLD_NOLOAD on Linux x86_64.
        #[cfg(target_os = "linux")]
        let flags = {
            const RTLD_NOW: c_int = 2;
            const RTLD_GLOBAL: c_int = 0x100;
            const RTLD_LOCAL: c_int = 0;
            RTLD_NOW | if global { RTLD_GLOBAL } else { RTLD_LOCAL }
        };
        #[cfg(not(target_os = "linux"))]
        let flags = 2 | if global { 8 } else { 4 };
        // SAFETY: `name` is NUL-terminated; the library's initialisers are trusted: it is one of
        // ours.
        let handle = unsafe { dlopen(name.as_ptr(), flags) };
        if handle.is_null() {
            Err(Error::fault(format!(
                "{}: {}",
                path.display(),
                loader_error()
            )))
        } else {
            Ok(Self(handle))
        }
    }

    /// # Safety
    /// `T` is the function pointer type of the symbol's C signature, and is not called after `self`
    /// drops.
    unsafe fn symbol<T: Copy>(&self, name: &str) -> Result<T, Error> {
        let key = CString::new(name).map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        // SAFETY: the handle is open while `self` lives, and `key` is NUL-terminated.
        let address = unsafe { dlsym(self.0, key.as_ptr()) };
        if address.is_null() {
            return Err(Error::fault(format!("{name}: {}", loader_error())));
        }
        assert_eq!(mem::size_of::<T>(), mem::size_of_val(&address));
        // SAFETY: `T` has the address's size (asserted), and the caller vouches for the signature.
        Ok(unsafe { mem::transmute_copy(&address) })
    }
}

#[cfg(windows)]
struct Library(libloading::Library);

#[cfg(windows)]
impl Library {
    fn open(path: &Path, _: bool) -> Result<Self, Error> {
        let path = path.canonicalize().context(path.display())?;
        // SAFETY: the libraries are Unicorn and our shims; their initialisers are trusted.
        unsafe { libloading::Library::new(&path) }
            .map(Self)
            .context(path.display())
    }

    /// # Safety
    /// `T` is the function pointer type of the symbol's C signature, and is not called after `self`
    /// drops.
    unsafe fn symbol<T: Copy>(&self, name: &str) -> Result<T, Error> {
        // SAFETY: the caller vouches for the signature `T`.
        unsafe { self.0.get::<T>(name.as_bytes()) }
            .map(|s| *s)
            .context(name)
    }
}

#[cfg(unix)]
impl Drop for Library {
    fn drop(&mut self) {
        // SAFETY: the handle is open, and `Engine` drops its libraries after its last call into
        // them.
        unsafe { dlclose(self.0) };
    }
}

/// Memory that Unicorn's hooks and the shims write through pointers they
/// keep across calls. It is owned as a raw allocation, every access (the
/// pointers handed to C, the engine's own reads and writes, the hooks') goes
/// through the one raw pointer `Box::into_raw` returned, and no Rust
/// reference to it is ever made, so no access can invalidate another's.
/// Freed when dropped, which `Engine` does after Unicorn and its hook
/// contexts are closed.
struct Raw<T>(NonNull<T>);

impl<T> Raw<T> {
    fn new(value: T) -> Self {
        Self(NonNull::new(Box::into_raw(Box::new(value))).expect("Box::into_raw is never null"))
    }

    fn ptr(&self) -> *mut T {
        self.0.as_ptr()
    }
}

impl<T> Drop for Raw<T> {
    fn drop(&mut self) {
        // SAFETY: allocated by Box::into_raw in `new`, freed only here.
        unsafe { drop(Box::from_raw(self.0.as_ptr())) };
    }
}

/// Where guest RAM is: the shared region, at the profile's guest address.
#[derive(Clone, Copy)]
pub struct Ram {
    pub host: *mut u8,
    pub base: u64,
    pub size: usize,
}

// Assert the alignment of both mappings at INIT, before calling Unicorn.
// Report an engine error to the host if the shared layout ever regresses.
fn assert_page_aligned(name: &str, host: *mut u8, guest: u64, size: usize) -> Result<(), Error> {
    #[cfg(unix)]
    // SAFETY: no arguments.
    let page = unsafe { getpagesize() } as usize;
    #[cfg(windows)]
    let page = {
        use windows_sys::Win32::System::SystemInformation::{GetSystemInfo, SYSTEM_INFO};
        let mut info = SYSTEM_INFO::default();
        // SAFETY: `info` is a writable `SYSTEM_INFO`.
        unsafe { GetSystemInfo(&mut info) };
        info.dwPageSize as usize
    };
    if page == 0 || host as usize % page != 0 || guest % page as u64 != 0 || size % page != 0 {
        return Err(Error::fault(format!(
            "{name} mapping is not aligned to {page}-byte pages"
        )));
    }
    Ok(())
}

pub struct Engine {
    uc: Uc,
    ram: Ram,
    timer_hooks: *mut c_void,
    pub dispatch: Dispatch,
    pub stop: Stop,
    pub reg_read: RegRead,
    reg_write: unsafe extern "C" fn(Uc, c_int, *const u32) -> c_int,
    start: unsafe extern "C" fn(Uc, u64, u64, u64, usize) -> c_int,
    close: unsafe extern "C" fn(Uc) -> c_int,
    strerror: unsafe extern "C" fn(c_int) -> *const c_char,
    mmio_map: MmioMap,
    hook_add: HookAdd,
    invalidate: InvalidateCode,
    install_timer: InstallTimer,
    free_timer: unsafe extern "C" fn(*mut c_void),
    // Fields drop in declaration order, after close and free_timer: the
    // libraries, then the memory the hooks wrote.
    #[cfg(unix)]
    _libs: [Library; 4],
    #[cfg(windows)]
    _libs: [Library; 2],
    timer: Raw<TimerState>,
    budget: Raw<ClockBudget>,
    // Anonymous pages for low scratch RAM and SRAM A2 (ARISC message pool).
    // The mapping stays live through uc_close, just like the hook contexts.
    low: Mapping,
}

impl Engine {
    /// Open Unicorn over `ram`, which already holds the kernel image at
    /// `image_offset`. For the vendor kernel the timer shim scans that image
    /// once for the counter and timer instructions it hooks. With `generic`
    /// the coprocessor's timer registers themselves are served, whatever code
    /// accesses them, and nothing is scanned.
    ///
    /// # Safety
    /// `ram.host` must stay valid for `ram.size` bytes until the engine closes.
    pub unsafe fn open(
        unicorn_lib: &Path,
        shim_dir: &Path,
        ram: Ram,
        image_offset: usize,
        image_len: usize,
        generic: bool,
    ) -> Result<Self, Error> {
        if image_offset > ram.size || image_len > ram.size - image_offset {
            return Err(Error::fault(format!(
                "kernel image out of RAM at {image_offset:#x}"
            )));
        }
        let lib = Library::open(unicorn_lib, true)?;
        // SAFETY: the symbol types are those of the pinned Unicorn (version checked first) and our
        // shims; pointers are live.
        unsafe {
            let version: unsafe extern "C" fn(*mut u32, *mut u32) -> u32 =
                lib.symbol("uc_version")?;
            let mut major = 0;
            let mut minor = 0;
            let packed = version(&mut major, &mut minor);
            if major != 2 || minor != 1 || packed >> 8 != 0x020104 {
                return Err(Error::fault(format!(
                    "R16 requires Unicorn 2.1.4, got {packed:#010x}"
                )));
            }
            // The Windows build exports both C shims from the patched DLL
            // itself. The dispatch shim needs private ARM backend symbols.
            #[cfg(windows)]
            let (quantum, dispatch) = (&lib, &lib);
            #[cfg(unix)]
            let quantum = Library::open(&shim_dir.join("quantum.dylib"), false)?;
            #[cfg(unix)]
            let dispatch = Library::open(&shim_dir.join("dispatch.dylib"), false)?;
            let timer = Library::open(
                &shim_dir.join(if cfg!(windows) {
                    "timer.dll"
                } else {
                    "timer.dylib"
                }),
                false,
            )?;
            let open: unsafe extern "C" fn(c_int, c_int, *mut Uc) -> c_int =
                lib.symbol("uc_open")?;
            let ctl: unsafe extern "C" fn(Uc, u32, ...) -> c_int = lib.symbol("uc_ctl")?;
            let map_ptr: unsafe extern "C" fn(Uc, u64, usize, u32, *mut c_void) -> c_int =
                lib.symbol("uc_mem_map_ptr")?;
            let install_budget: unsafe extern "C" fn(Uc, *mut ClockBudget) -> c_int =
                quantum.symbol("install_budget")?;
            let install_timer: InstallTimer = timer.symbol("install_timer")?;
            let install_generic = if generic {
                Some(
                    dispatch
                        .symbol::<InstallGenericTimer>("install_generic_timer")
                        .map_err(|e| {
                            Error::unsupported(format!(
                                "this guest needs the generic timer of the dispatch shim: {e}"
                            ))
                        })?,
                )
            } else {
                None
            };
            let mut engine = Self {
                uc: ptr::null_mut(),
                ram,
                timer_hooks: ptr::null_mut(),
                dispatch: dispatch.symbol("dispatch_current")?,
                stop: lib.symbol("uc_emu_stop")?,
                reg_read: lib.symbol("uc_reg_read")?,
                reg_write: lib.symbol("uc_reg_write")?,
                start: lib.symbol("uc_emu_start")?,
                close: lib.symbol("uc_close")?,
                strerror: lib.symbol("uc_strerror")?,
                mmio_map: lib.symbol("uc_mmio_map")?,
                hook_add: lib.symbol("uc_hook_add")?,
                invalidate: dispatch.symbol("invalidate_code")?,
                install_timer,
                free_timer: timer.symbol("free_timer")?,
                #[cfg(unix)]
                _libs: [timer, dispatch, quantum, lib],
                #[cfg(windows)]
                _libs: [timer, lib],
                timer: Raw::new(TimerState::default()),
                budget: Raw::new(ClockBudget::default()),
                low: Mapping::anonymous(LOW_SIZE).context("allocate low memory")?,
            };
            let mut uc = ptr::null_mut();
            engine.check("uc_open", open(1, 0, &mut uc))?;
            engine.uc = uc;
            // Translation pages as large as the guest's smallest. Unicorn's
            // 1 KiB makes each 4 KiB page a large one: invalidating it
            // empties whole tables, and its last 3 KiB of code can still run.
            engine.check("page size", ctl(uc, PAGE_SIZE, 4096 as c_int))?;
            engine.check("Cortex-A7", ctl(uc, CPU_MODEL, 14 as c_int))?;
            let err = install_budget(uc, engine.budget.ptr());
            engine.check("install_budget", err)?;
            assert_page_aligned("RAM", ram.host, ram.base, ram.size)?;
            assert_page_aligned("low memory", engine.low.as_ptr(), 0, LOW_SIZE)?;
            engine.check(
                "map RAM",
                map_ptr(uc, ram.base, ram.size, 7, ram.host.cast()),
            )?;
            engine.check(
                "map low memory",
                map_ptr(uc, 0, LOW_SIZE, 7, engine.low.as_ptr().cast()),
            )?;
            if let Some(install_generic) = install_generic {
                let missing = install_generic(uc, engine.timer.ptr(), COUNTER_HZ);
                if missing != 0 {
                    return Err(Error::fault(format!(
                        "Unicorn lacks generic timer register {}",
                        missing - 1
                    )));
                }
            } else if image_len != 0 {
                engine.arm_timer(image_offset, image_len)?;
            }
            Ok(engine)
        }
    }

    /// Hook the vendor kernel's timer instructions, found by scanning `len`
    /// bytes of RAM at `offset`, which holds the kernel linked at
    /// 0xc0008000. A compressed kernel is scanned once it has unpacked.
    pub fn arm_timer(&mut self, offset: usize, len: usize) -> Result<(), Error> {
        if offset > self.ram.size || len > self.ram.size - offset {
            return Err(Error::fault(format!(
                "kernel image out of RAM at {offset:#x}"
            )));
        }
        // SAFETY: the range is inside RAM, and the hooks do not exist yet.
        let err = unsafe {
            (self.install_timer)(
                self.uc,
                self.timer.ptr(),
                self.ram.host.add(offset),
                len,
                HOOK_CODE,
                R0,
                PC,
                &mut self.timer_hooks,
            )
        };
        self.check("install_timer", err)
    }

    /// The shim entry that retires translated code after a host write to RAM.
    pub fn invalidator(&self) -> InvalidateCode {
        self.invalidate
    }

    fn check(&self, operation: &str, err: c_int) -> Result<(), Error> {
        if err == 0 {
            return Ok(());
        }
        // SAFETY: `uc_strerror` returns a static NUL-terminated string.
        let message = unsafe { CStr::from_ptr((self.strerror)(err)) }.to_string_lossy();
        Err(Error::fault(format!("{operation}: {message} ({err})")))
    }

    /// # Safety
    /// Context must remain valid at a stable address until the engine closes,
    /// including after partial installation. Callbacks must not unwind.
    pub unsafe fn install_io(
        &mut self,
        mmio: (u64, u64),
        context: *mut c_void,
        read: MmioRead,
        write: MmioWrite,
        intr: Intr,
        unmapped: Unmapped,
        invalid: Invalid,
    ) -> Result<(), Error> {
        // SAFETY: `uc` is open; the caller keeps `context` valid and the callbacks from unwinding.
        unsafe {
            self.check(
                "uc_mmio_map",
                (self.mmio_map)(
                    self.uc,
                    mmio.0,
                    mmio.1 as usize,
                    read,
                    context,
                    write,
                    context,
                ),
            )?;
            // Unicorn keeps every store to an address covered by a memory
            // hook on its slow path. The invalid-access hook therefore
            // covers only what is not RAM; inside RAM it could never fire.
            let all: (u64, u64) = (1, 0);
            let below_ram = (LOW_SIZE as u64, self.ram.base - 1);
            let above_ram = (self.ram.base + self.ram.size as u64, u64::from(u32::MAX));
            for (kind, callback, (begin, end)) in [
                (HOOK_INTR, intr as *mut c_void, all),
                (HOOK_MEM_INVALID, unmapped as *mut c_void, below_ram),
                (HOOK_MEM_INVALID, unmapped as *mut c_void, above_ram),
                (HOOK_INSN_INVALID, invalid as *mut c_void, all),
            ] {
                let mut handle = 0;
                self.check(
                    "uc_hook_add",
                    (self.hook_add)(self.uc, &mut handle, kind, callback, context, begin, end),
                )?;
            }
        }
        Ok(())
    }

    /// Valid until close. Only the synchronous MMIO callback may borrow
    /// this storage while Unicorn has handed control back to us.
    pub fn low_ptr(&self) -> *mut [u8] {
        ptr::slice_from_raw_parts_mut(self.low.as_ptr(), self.low.len())
    }

    pub fn reg(&self, reg: c_int) -> Result<u32, Error> {
        if !matches!(reg, R0..=R12 | SP | CPSR | LR | PC | SPSR) {
            return Err(Error::fault(format!("unsupported ARM register {reg}")));
        }
        let mut value = 0;
        // SAFETY: `uc` is open, and every register admitted above is 32 bits.
        self.check("uc_reg_read", unsafe {
            (self.reg_read)(self.uc, reg, &mut value)
        })?;
        Ok(value)
    }

    /// Observe one guest instruction while the engine owns its RAM.
    ///
    /// # Safety
    /// `context` is what `callback` takes, stays valid until the engine closes, and `callback` does
    /// not unwind.
    pub unsafe fn trace_pc(
        &mut self,
        pc: u64,
        callback: Code,
        context: *mut c_void,
    ) -> Result<(), Error> {
        let mut handle = 0;
        // SAFETY: `uc` is open; the caller vouches for `callback` and `context`.
        self.check("code hook", unsafe {
            (self.hook_add)(
                self.uc,
                &mut handle,
                HOOK_CODE,
                callback as *mut c_void,
                context,
                pc,
                pc,
            )
        })
    }

    pub fn set_reg(&mut self, reg: c_int, value: u32) -> Result<(), Error> {
        if !matches!(reg, R0..=R2 | CPSR | LR | PC | SPSR) {
            return Err(Error::fault(format!("unsupported ARM register {reg}")));
        }
        // SAFETY: `uc` is open, and every register admitted above is 32 bits.
        self.check("uc_reg_write", unsafe {
            (self.reg_write)(self.uc, reg, &value)
        })
    }

    /// The counter and timer registers, as the timer shim left them.
    pub fn timer(&self) -> TimerState {
        // SAFETY: a raw read of memory only this thread touches (the shim
        // writes it only from inside `execute`).
        unsafe { self.timer.ptr().read() }
    }

    /// For the hooks' context: the same raw pointer the shim holds.
    pub fn timer_ptr(&self) -> *const TimerState {
        self.timer.ptr()
    }

    pub fn set_ticks(&mut self, value: u64) {
        // SAFETY: as for `timer`; a raw place write, no reference made.
        unsafe { (*self.timer.ptr()).value = value };
    }

    pub fn execute(&mut self, pc: u32, budget: i64) -> Result<(), Error> {
        // SAFETY: as for `timer`; Unicorn writes the budget only inside
        // uc_emu_start below, through the pointer registered at open.
        unsafe { (*self.budget.ptr()).left = budget };
        // SAFETY: `uc` is open; `open`'s caller keeps RAM valid, and `self` owns what the hooks
        // write.
        self.check("uc_emu_start", unsafe {
            (self.start)(self.uc, u64::from(pc), 0xffff_ffff, 0, 0)
        })
    }

    /// Code budget the last run left unused. Negative when its final block
    /// ran past the end of the budget.
    pub fn budget_left(&self) -> i64 {
        // SAFETY: as for `timer`.
        unsafe { (*self.budget.ptr()).left }
    }

    pub fn ram_at(&self, offset: usize, len: usize) -> &[u8] {
        assert!(offset <= self.ram.size && len <= self.ram.size - offset);
        // SAFETY: inside RAM (asserted); the guest does not run while `&self` is borrowed.
        unsafe { slice::from_raw_parts(self.ram.host.add(offset), len) }
    }
}

/// Unicorn behind the board's CPU boundary. MMIO reaches the board through
/// the callbacks of `install_io`, during `run`.
impl CpuBackend for Engine {
    type Reg = c_int;

    fn reg(&self, reg: c_int) -> Result<u64, Error> {
        Engine::reg(self, reg).map(u64::from)
    }

    fn set_reg(&mut self, reg: c_int, value: u64) -> Result<(), Error> {
        let value = u32::try_from(value)
            .map_err(|_| Error::fault(format!("{value:#x} does not fit an AArch32 register")))?;
        Engine::set_reg(self, reg, value)
    }

    fn ticks(&self) -> u64 {
        self.timer().value
    }

    fn set_ticks(&mut self, ticks: u64) {
        Engine::set_ticks(self, ticks);
    }

    fn run(&mut self, limit: Limit) -> Result<(), Error> {
        let Limit::CodeBytes(budget) = limit else {
            return Err(Error::fault(
                "the emulator runs to a code budget, not to a counter deadline",
            ));
        };
        let pc = Engine::reg(self, PC)?;
        let thumb = (Engine::reg(self, CPSR)? >> 5) & 1;
        self.execute(pc | thumb, budget)
    }

    fn code_left(&self) -> i64 {
        self.budget_left()
    }

    /// IRQ entry through the high vector, unless the guest has IRQs masked.
    fn interrupt(&mut self) -> Result<bool, Error> {
        let cpsr = Engine::reg(self, CPSR)?;
        if cpsr & 0x80 != 0 {
            return Ok(false);
        }
        let pc = Engine::reg(self, PC)?;
        Engine::set_reg(self, CPSR, (cpsr & !0x0700_fc3f) | 0x12 | 0x80)?;
        Engine::set_reg(self, SPSR, cpsr)?;
        Engine::set_reg(self, LR, pc.wrapping_add(4))?;
        Engine::set_reg(self, PC, 0xffff_0018)?;
        Ok(true)
    }
}

impl Drop for Engine {
    fn drop(&mut self) {
        // SAFETY: `uc` is closed first, then the timer contexts its hooks used are freed, each
        // once.
        unsafe {
            if !self.uc.is_null() {
                (self.close)(self.uc);
            }
            (self.free_timer)(self.timer_hooks);
        }
    }
}

#[test]
fn sram_pages_meet_the_mapping_contract() {
    let low = Mapping::anonymous(LOW_SIZE).unwrap();
    assert_page_aligned("low memory", low.as_ptr(), 0, low.len()).unwrap();
    assert!(assert_page_aligned("RAM", low.as_ptr().wrapping_add(1), 0, low.len()).is_err());
    assert!(assert_page_aligned("RAM", low.as_ptr(), 1, low.len()).is_err());
    assert!(assert_page_aligned("RAM", low.as_ptr(), 0, low.len() - 1).is_err());
}
