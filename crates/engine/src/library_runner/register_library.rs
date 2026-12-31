// SPDX-License-Identifier: Apache-2.0
//! Register libraries take the place of one processor's firmware on an
//! emulated board and work on that processor's registers. They never see the
//! world's body state, motor integration, map, or the other CPU's registers.
use crate::library_runner::dynamic_library::Library;
use crate::messages::{Message, Term};
use crate::waits;
use std::sync::Arc;
use std::{
    ffi::c_void,
    panic::{catch_unwind, AssertUnwindSafe},
    path::Path,
};
use sweepersim_error::Error;
use sweepersim_firmware::registers::{RegisterBus, READY};
pub use sweepersim_firmware::registers::{
    PROFILE_S50 as S50, ROLE_AP as AP, ROLE_MCU as MCU, VERSION,
};

/// A profile-specific model owns the registers. No common peripheral map is
/// imposed on an application processor, a motor MCU or an auxiliary chip.
pub trait PeripheralBus {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32>;
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32>;
}

struct Access<'a, B> {
    bus: &'a mut B,
    error: Option<(u32, i32)>,
}
impl<B: PeripheralBus> Access<'_, B> {
    fn transaction(&mut self, addr: u32, f: impl FnOnce(&mut B) -> Result<(), i32>) -> i32 {
        if let Some((_, e)) = self.error {
            return e;
        }
        match catch_unwind(AssertUnwindSafe(|| f(self.bus))).unwrap_or(Err(-2)) {
            Ok(()) => 0,
            Err(e) => {
                self.error = Some((addr, e));
                e
            }
        }
    }
    /// # Safety
    /// `ctx` is the bus's context during its step, `out` null or writable.
    unsafe extern "C" fn read(ctx: *mut c_void, addr: u32, width: u32, out: *mut u32) -> i32 {
        // SAFETY: `ctx` is the `Access` that `step` lends for the running step, and
        // the library calls the bus from one thread at a time.
        let access = unsafe { &mut *ctx.cast::<Self>() };
        access.transaction(addr, |bus| {
            if out.is_null() || !matches!(width, 1 | 2 | 4) {
                return Err(-1);
            }
            // SAFETY: `out` is not null, and by sweepersim_registers.h a place for the
            // value.
            unsafe { out.write(bus.read(addr, width)?) };
            Ok(())
        })
    }
    /// # Safety
    /// `ctx` is the bus's context during its step.
    unsafe extern "C" fn write(ctx: *mut c_void, addr: u32, width: u32, value: u32) -> i32 {
        // SAFETY: as in `read`.
        let access = unsafe { &mut *ctx.cast::<Self>() };
        access.transaction(addr, |bus| {
            if !matches!(width, 1 | 2 | 4) {
                return Err(-1);
            }
            bus.write(addr, width, value)
        })
    }
}

type Supports = unsafe extern "C" fn(u32, u32) -> u32;
type Create = unsafe extern "C" fn(u32, u32) -> *mut c_void;
type Step = unsafe extern "C" fn(*mut c_void, *const RegisterBus) -> i32;
type Destroy = unsafe extern "C" fn(*mut c_void);

/// Why `path`, which lacks the functions, is not a register library.
fn other_kind(library: &Library, path: &Path) -> String {
    let file = &path.display().to_string();
    if library
        .symbol(crate::library_runner::outdated::REGISTERS)
        .is_ok()
    {
        Message::LibraryRegistersOutdated { file }.text()
    } else if library
        .symbol(crate::library_runner::loaded::EXPORT)
        .is_ok()
    {
        Message::LibraryIsFirmware { file }.text()
    } else {
        Message::LibraryNotRegisters { file }.text()
    }
}

/// Each slot owns its library and context. Construct, step and drop on one
/// owner thread, including for two slots using the very same library.
pub struct RegisterLibrary {
    _library: Library,
    /// The library as the run waits for it.
    call: Arc<waits::Call>,
    profile: u32,
    role: u32,
    ctx: *mut c_void,
    create: Create,
    step: Step,
    destroy: Destroy,
}

impl RegisterLibrary {
    /// Load a trusted register library (`sweepersim_registers.h`).
    ///
    /// # Safety
    /// The caller trusts this in-process library to implement the declared
    /// function signatures and respect all pointer lifetimes.
    pub unsafe fn load(path: &Path, profile: u32, role: u32) -> Result<Self, Error> {
        let library = Library::open(path, path, |why| why)?;
        // SAFETY: the caller trusts the library to export these functions with the
        // types of sweepersim_registers.h; `library` outlives every use of them.
        unsafe {
            let Ok(supports) = library.symbol(b"sweepersim_register_library_v1_supports\0") else {
                return Err(Error::fault(other_kind(&library, path)));
            };
            let supports: Supports = std::mem::transmute(supports);
            if supports(profile, role) != 1 {
                let processor = if role == AP {
                    Term::LinuxCpu
                } else {
                    Term::Mcu
                }
                .text();
                let file = &path.display().to_string();
                return Err(Error::fault(
                    Message::LibraryRegistersOther { file, processor }.text(),
                ));
            }
            let create: Create =
                std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_create\0")?);
            let step: Step =
                std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_step\0")?);
            let destroy: Destroy =
                std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_destroy\0")?);
            let shown = path
                .file_name()
                .unwrap_or(path.as_os_str())
                .to_string_lossy();
            let call = waits::call(Message::WaitLibrary { file: &shown }.text());
            let waiting = call.enter();
            let ctx = create(profile, role);
            drop(waiting);
            if ctx.is_null() {
                return Err(Error::fault(format!("processor {role} creation failed")));
            }
            Ok(Self {
                _library: library,
                call,
                profile,
                role,
                ctx,
                create,
                step,
                destroy,
            })
        }
    }

    pub(crate) fn reset(&mut self) -> Result<(), Error> {
        // SAFETY: both functions are the loaded library's, on the thread that owns this
        // value; `ctx` is destroyed once, after its successor exists.
        unsafe {
            let ctx = (self.create)(self.profile, self.role);
            if ctx.is_null() {
                return Err(Error::fault(format!(
                    "processor {} reset failed",
                    self.role
                )));
            }
            (self.destroy)(self.ctx);
            self.ctx = ctx;
        }
        Ok(())
    }

    pub fn step<B: PeripheralBus>(
        &mut self,
        bus: &mut B,
        hz: u32,
        ticks: u64,
        budget: u32,
    ) -> Result<bool, Error> {
        let mut access = Access { bus, error: None };
        let local = RegisterBus {
            version: VERSION,
            size: std::mem::size_of::<RegisterBus>() as u32,
            profile: self.profile,
            role: self.role,
            hz,
            budget,
            ticks,
            context: std::ptr::from_mut(&mut access).cast(),
            read: Access::<B>::read,
            write: Access::<B>::write,
        };
        let waiting = self.call.enter();
        // SAFETY: `ctx` is live and `local`, with the `access` it points to, outlives
        // the call.
        let result = unsafe { (self.step)(self.ctx, &local) };
        drop(waiting);
        if let Some((addr, e)) = access.error {
            return Err(Error::fault(format!(
                "processor {} peripheral {addr:#010x} failed ({e})",
                self.role
            )));
        }
        match result {
            0 => Ok(false),
            READY => Ok(true),
            status => Err(Error::fault(format!(
                "processor {} returned status {status}",
                self.role
            ))),
        }
    }
}
impl Drop for RegisterLibrary {
    fn drop(&mut self) {
        let _waiting = self.call.enter();
        // SAFETY: `ctx` is live and this is its last use; the library is still loaded.
        unsafe { (self.destroy)(self.ctx) }
    }
}
