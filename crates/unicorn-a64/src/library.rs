// SPDX-License-Identifier: GPL-2.0-only
//! The AArch64 Unicorn and its shim, loaded from their directory at run time:
//! the program builds and starts without them.

use std::ffi::{c_char, c_int, c_void};
use std::path::Path;
use std::sync::Arc;
use sweepersim_error::Error;

pub(crate) type Uc = *mut c_void;
/// `struct a64` of the shim.
pub(crate) type Shim = *mut c_void;
pub(crate) type Read = unsafe extern "C" fn(Uc, u64, u32, *mut c_void) -> u64;
pub(crate) type Write = unsafe extern "C" fn(Uc, u64, u32, u64, *mut c_void);

#[cfg(target_os = "macos")]
const FILES: [&str; 2] = ["libunicorn.2.dylib", "a64.dylib"];
#[cfg(all(unix, not(target_os = "macos")))]
const FILES: [&str; 2] = ["libunicorn.so.2", "a64.so"];
/// On Windows the shim is built into the library.
#[cfg(windows)]
const FILES: [&str; 2] = ["unicorn.dll", "unicorn.dll"];

macro_rules! functions {
    ($unicorn:ident, $shim:ident; $($library:ident: $name:ident: $kind:ty,)*) => {
        /// The functions of the two libraries.
        pub struct Unicorn {
            $(pub(crate) $name: $kind,)*
            /// Held while the pointers above are used.
            _libraries: [libloading::Library; 2],
        }

        impl Unicorn {
            /// Load the libraries in `directory`.
            pub fn open(directory: &Path) -> Result<Arc<Self>, Error> {
                let load = |file: &str| {
                    let path = directory.join(file);
                    // SAFETY: one of our libraries, whose initialisers are trusted.
                    unsafe { libloading::Library::new(&path) }.map_err(|e| missing(directory, e))
                };
                let ($unicorn, $shim) = (load(FILES[0])?, load(FILES[1])?);
                // SAFETY: each symbol is the function its type describes, and the
                // libraries are kept beside the pointers.
                unsafe {
                    $(let $name: $kind = *$library
                        .get(concat!(stringify!($name), "\0").as_bytes())
                        .map_err(|e| missing(directory, e))?;)*
                    Ok(Arc::new(Self { $($name,)* _libraries: [$unicorn, $shim] }))
                }
            }
        }
    };
}

functions! {
    unicorn, shim;
    unicorn: uc_open: unsafe extern "C" fn(c_int, c_int, *mut Uc) -> c_int,
    unicorn: uc_close: unsafe extern "C" fn(Uc) -> c_int,
    unicorn: uc_ctl: unsafe extern "C" fn(Uc, u32, ...) -> c_int,
    unicorn: uc_mem_map_ptr: unsafe extern "C" fn(Uc, u64, usize, u32, *mut c_void) -> c_int,
    unicorn: uc_mmio_map:
        unsafe extern "C" fn(Uc, u64, usize, Read, *mut c_void, Write, *mut c_void) -> c_int,
    unicorn: uc_hook_add: unsafe extern "C" fn(
        Uc, *mut usize, c_int, *const c_void, *mut c_void, u64, u64, ...
    ) -> c_int,
    unicorn: uc_emu_stop: unsafe extern "C" fn(Uc) -> c_int,
    unicorn: uc_strerror: unsafe extern "C" fn(c_int) -> *const c_char,
    shim: a64_budget: unsafe extern "C" fn(Uc, *mut i64) -> c_int,
    shim: a64_open: unsafe extern "C" fn(Uc, *mut c_void) -> Shim,
    shim: a64_close: unsafe extern "C" fn(Shim),
    shim: a64_run: unsafe extern "C" fn(Shim) -> c_int,
    shim: a64_cut: unsafe extern "C" fn(*mut c_void, u64),
    shim: a64_reg: unsafe extern "C" fn(Uc, c_int) -> u64,
    shim: a64_set_reg: unsafe extern "C" fn(Uc, c_int, u64),
    shim: a64_irq: unsafe extern "C" fn(Uc, c_int),
    shim: a64_exception: unsafe extern "C" fn(Uc, c_int),
    shim: a64_halted: unsafe extern "C" fn(Uc) -> c_int,
    shim: a64_written: unsafe extern "C" fn(Uc, u64, u64),
}

fn missing(directory: &Path, why: libloading::Error) -> Error {
    Error::fault(format!(
        "the ARM64 emulator cannot be loaded from {} ({why}): build it with \
         tools/unicorn/build.sh (build.ps1 on Windows) and give --shim-dir, or install \
         SweeperSim again",
        directory.display()
    ))
}
