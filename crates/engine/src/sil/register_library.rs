// SPDX-License-Identifier: Apache-2.0
//! Register libraries take the place of one processor's firmware on an
//! emulated board and work on that processor's registers. They never see the
//! world's body state, motor integration, map, or the other CPU's registers.
use crate::messages::Message;
use crate::sil::native::Library;
pub use sweepersim_firmware::registers::{PROFILE_S50 as S50, ROLE_AP as AP, ROLE_MCU as MCU, VERSION};
use sweepersim_firmware::registers::{RegisterBus, READY};
use std::{
    ffi::c_void,
    panic::{catch_unwind, AssertUnwindSafe},
    path::{Path, PathBuf},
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
    unsafe extern "C" fn read(ctx: *mut c_void, addr: u32, width: u32, out: *mut u32) -> i32 {
        let access = unsafe { &mut *ctx.cast::<Self>() };
        access.transaction(addr, |bus| {
            if out.is_null() || !matches!(width, 1 | 2 | 4) {
                return Err(-1);
            }
            unsafe { out.write(bus.read(addr, width)?) };
            Ok(())
        })
    }
    unsafe extern "C" fn write(ctx: *mut c_void, addr: u32, width: u32, value: u32) -> i32 {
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
    if library.symbol(b"sweepersim_node_v1_supports\0").is_ok() {
        Message::LibraryRegistersOutdated { file }.text()
    } else if library.symbol(crate::sil::firmware::EXPORT).is_ok() {
        Message::LibraryIsFirmware { file }.text()
    } else {
        Message::LibraryNotRegisters { file }.text()
    }
}

/// Each slot owns its library and context. Construct, step and drop on one
/// owner thread, including for two slots using the very same library.
pub struct RegisterLibrary {
    _library: Library,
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
    pub unsafe fn load(path: &Path, profile: u32, role: u32) -> Result<Self, String> {
        let library = Library::open(path)?;
        unsafe {
            let Ok(supports) = library.symbol(b"sweepersim_register_library_v1_supports\0") else {
                return Err(other_kind(&library, path));
            };
            let supports: Supports = std::mem::transmute(supports);
            if supports(profile, role) != 1 {
                return Err(format!(
                    "unsupported processor profile {profile} role {role}"
                ));
            }
            let create: Create = std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_create\0")?);
            let step: Step = std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_step\0")?);
            let destroy: Destroy =
                std::mem::transmute(library.symbol(b"sweepersim_register_library_v1_destroy\0")?);
            let ctx = create(profile, role);
            if ctx.is_null() {
                return Err(format!("processor {role} creation failed"));
            }
            Ok(Self {
                _library: library,
                profile,
                role,
                ctx,
                create,
                step,
                destroy,
            })
        }
    }

    pub(crate) fn reset(&mut self) -> Result<(), String> {
        unsafe {
            let ctx = (self.create)(self.profile, self.role);
            if ctx.is_null() {
                return Err(format!("processor {} reset failed", self.role));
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
    ) -> Result<bool, String> {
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
        let result = unsafe { (self.step)(self.ctx, &local) };
        if let Some((addr, e)) = access.error {
            return Err(format!(
                "processor {} peripheral {addr:#010x} failed ({e})",
                self.role
            ));
        }
        match result {
            0 => Ok(false),
            READY => Ok(true),
            status => Err(format!("processor {} returned status {status}", self.role)),
        }
    }
}
impl Drop for RegisterLibrary {
    fn drop(&mut self) {
        unsafe { (self.destroy)(self.ctx) }
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Selection {
    pub ap: Option<PathBuf>,
    pub mcu: Option<PathBuf>,
    /// A custom MCU image paired with a local AP signals UART readiness electrically.
    pub custom_serial: bool,
}

pub(crate) struct F103<'a>(pub &'a s50_stm32::Mcu);
impl PeripheralBus for F103<'_> {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32> {
        if !matches!(addr, 0x4000_0000..=0x4001_ffff | 0x4002_1000..=0x4002_13ff) {
            return Err(-1);
        }
        Ok(self.0.periph_read(addr, width))
    }
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32> {
        if !matches!(addr, 0x4000_0000..=0x4001_ffff | 0x4002_1000..=0x4002_13ff) {
            return Err(-1);
        }
        self.0.periph_write(addr, width, value);
        Ok(())
    }
}
