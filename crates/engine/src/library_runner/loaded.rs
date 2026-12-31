// SPDX-License-Identifier: Apache-2.0
//! Firmware libraries as they are loaded, each processor's from a private copy
//! of its own. A new copy takes long enough to be felt at a start, so copies of
//! the files used last are made ready ahead. Making one ready runs nothing of
//! the library: it is loaded at the start that uses it, on the thread that
//! calls it.

use super::dynamic_library::Library;
use crate::messages::Message;
use std::ffi::c_char;
use std::path::{Path, PathBuf};
use std::{
    collections::BTreeMap,
    fs::File,
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Mutex, MutexGuard, OnceLock,
    },
};
use sweepersim_error::{Context, Error};
use sweepersim_firmware::c;

/// The function a firmware library exports.
pub(crate) const EXPORT: &[u8] = b"sweepersim_firmware\0";

/// The name of every copy and lock file begins with this and the number of the
/// process that made it.
const NAME: &str = "sweepersim-";
const LOCK: &str = ".lock";

/// A copy of a library that no other processor loads, so that its statics are
/// its own and start fresh. Removed with this value.
struct PrivateCopy(PathBuf);

impl PrivateCopy {
    fn of(library: &[u8], shown: &Path) -> Result<Self, Error> {
        let directory = std::env::temp_dir();
        let process = std::process::id();
        // Held while the process lives, which keeps its copies from the others.
        static OWN: OnceLock<Option<File>> = OnceLock::new();
        OWN.get_or_init(|| {
            let own = hold(&directory.join(format!("{NAME}{process}{LOCK}")));
            sweep(&directory, process);
            own
        });
        static NUMBER: AtomicU64 = AtomicU64::new(0);
        let name = format!(
            "{NAME}{process}-{}{}",
            NUMBER.fetch_add(1, Ordering::Relaxed),
            std::env::consts::DLL_SUFFIX
        );
        let copy = Self(directory.join(name));
        std::fs::write(&copy.0, library).context(shown.display())?;
        Ok(copy)
    }
}

impl Drop for PrivateCopy {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// The lock file at `path`, locked. `None` where it cannot be had: a copy is
/// then not protected, which is no reason to refuse a start.
fn hold(path: &Path) -> Option<File> {
    // Another process that sweeps may remove the file before it is locked.
    for _ in 0..8 {
        let file = File::options()
            .create(true)
            .truncate(false)
            .write(true)
            .open(path)
            .ok()?;
        file.lock().ok()?;
        if path.exists() {
            return Some(file);
        }
    }
    None
}

/// The process that made the copy or lock file of this name.
fn owner(name: &str) -> Option<u32> {
    let rest = name.strip_prefix(NAME)?;
    let digits = |n: &str| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit());
    let process = match rest.strip_suffix(LOCK) {
        Some(process) => process,
        None => {
            let (process, copy) = rest
                .strip_suffix(std::env::consts::DLL_SUFFIX)?
                .split_once('-')?;
            digits(copy).then_some(process)?
        }
    };
    digits(process).then(|| process.parse().ok()).flatten()
}

/// Remove what processes that are gone left in `directory`: those whose lock
/// file nobody holds. `own` is the calling process, which has made no copy yet.
fn sweep(directory: &Path, own: u32) {
    // Listed first: a copy seen here had its lock file made before it.
    let mut left: BTreeMap<u32, Vec<PathBuf>> = BTreeMap::new();
    for entry in std::fs::read_dir(directory).into_iter().flatten().flatten() {
        if let Some(process) = entry.file_name().to_str().and_then(owner) {
            let copies = left.entry(process).or_default();
            if !entry.file_name().to_string_lossy().ends_with(LOCK) {
                copies.push(entry.path());
            }
        }
    }
    for (process, copies) in left {
        let lock = directory.join(format!("{NAME}{process}{LOCK}"));
        let held = match File::options().write(true).open(&lock) {
            _ if process == own => None,
            Ok(file) if file.try_lock().is_ok() => Some(file),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
            _ => continue,
        };
        for copy in copies {
            let _ = std::fs::remove_file(copy);
        }
        if held.is_some() {
            let _ = std::fs::remove_file(lock);
        }
    }
}

/// macOS checks the signature of a new file when it is first mapped to be run,
/// which takes tens of milliseconds. Asking for a page of it pays that ahead
/// and runs nothing of the file.
#[cfg(target_os = "macos")]
fn check_ahead(copy: &Path) {
    use std::{ffi::c_void, os::fd::AsRawFd};
    extern "C" {
        fn mmap(
            address: *mut c_void,
            length: usize,
            protection: i32,
            flags: i32,
            file: i32,
            offset: i64,
        ) -> *mut c_void;
        fn munmap(address: *mut c_void, length: usize) -> i32;
    }
    const READ_AND_RUN: i32 = 1 | 4;
    const PRIVATE: i32 = 2;
    const PAGE: usize = 4096;
    let Ok(file) = File::open(copy) else { return };
    // SAFETY: a new mapping of an open file, which nothing reads; the system
    // may refuse it, after the check.
    unsafe {
        let page = mmap(
            std::ptr::null_mut(),
            PAGE,
            READ_AND_RUN,
            PRIVATE,
            file.as_raw_fd(),
            0,
        );
        if page as isize != -1 {
            munmap(page, PAGE);
        }
    }
}

#[cfg(not(target_os = "macos"))]
fn check_ahead(_copy: &Path) {}

/// A library of the firmware interface, loaded from a copy of its own.
pub(crate) struct Loaded {
    pub(crate) table: c::Firmware,
    // Declared in this order: unloaded before its file is removed.
    _library: Library,
    /// Kept only where a loaded file cannot be removed.
    _copy: Option<PrivateCopy>,
}

fn read_file(path: &Path) -> Result<Vec<u8>, Error> {
    std::fs::read(path).context(path.display())
}

#[cfg(test)]
thread_local!(static LOADS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) });

/// The copies that a start had to make itself.
#[cfg(test)]
pub(crate) static COLD: AtomicU64 = AtomicU64::new(0);

impl Loaded {
    /// Load the file at `path` now.
    pub(crate) fn open(path: &Path) -> Result<Self, Error> {
        Self::load(PrivateCopy::of(&read_file(path)?, path)?, path)
    }

    /// Load `copy`, one of the file at `path`.
    fn load(copy: PrivateCopy, path: &Path) -> Result<Self, Error> {
        #[cfg(test)]
        LOADS.with(|n| n.set(n.get() + 1));
        let file = path.display();
        let library = open_library(&copy.0, path)?;
        let export = library.symbol(EXPORT).map_err(|_| {
            let file = &file.to_string();
            let has = |name: &[u8]| library.symbol(name).is_ok();
            if has(b"sweepersim_register_library_v1_supports\0") {
                Error::damaged(Message::LibraryIsRegisters { file }.text())
            } else if crate::library_runner::outdated::FIRMWARE
                .iter()
                .any(|name| has(name))
            {
                Error::newer(Message::LibraryOutdated { file }.text())
            } else {
                Error::damaged(Message::LibraryUnknown { file }.text())
            }
        })?;
        // SAFETY: the symbol has the type the interface gives it; the first two
        // fields of the table are there in every version.
        let table = unsafe {
            let export: unsafe extern "C" fn() -> *const c::Firmware = std::mem::transmute(export);
            let table = export();
            if table.is_null() {
                return Err(Error::fault(format!(
                    "{file}: sweepersim_firmware returned nothing."
                )));
            }
            let size = table.cast::<u32>().read() as usize;
            let version = table.cast::<u32>().add(1).read();
            if version != c::VERSION {
                let message = Message::LibraryVersion {
                    file: &file.to_string(),
                    version: version.into(),
                    own: c::VERSION.into(),
                };
                return Err(Error::fault(message.text()));
            }
            if size < std::mem::size_of::<c::Firmware>() {
                return Err(Error::fault(format!(
                    "{file}: its description of itself is cut short."
                )));
            }
            table.read()
        };
        Ok(Self {
            table,
            _library: library,
            _copy: cfg!(windows).then_some(copy),
        })
    }

    fn made_for(&self) -> MadeFor {
        // SAFETY: the strings of the table live while the library is loaded.
        let (boards, processors) =
            unsafe { (read(self.table.boards), read(self.table.processors)) };
        (boards, processors.unwrap_or_default())
    }
}

/// A string of the library's; `None` for a null pointer.
///
/// # Safety
/// `text` is null or ends in a zero byte.
pub(super) unsafe fn read(text: *const c_char) -> Option<String> {
    (!text.is_null()).then(|| {
        // SAFETY: not null, so NUL-terminated by the caller's promise.
        unsafe { std::ffi::CStr::from_ptr(text) }
            .to_string_lossy()
            .into_owned()
    })
}

fn open_library(path: &Path, shown: &Path) -> Result<Library, Error> {
    Library::open(path, shown, |why| {
        let shown = shown.display().to_string();
        // The loader names the path with its links resolved.
        let loaded = std::fs::canonicalize(path).unwrap_or_else(|_| path.into());
        let why = why
            .replace(&*loaded.to_string_lossy(), &shown)
            .replace(&*path.to_string_lossy(), &shown);
        Message::LibraryLoad {
            file: &shown,
            why: &why,
        }
        .text()
    })
}

/// How many files have copies ready.
const FILES: usize = 4;

/// The boards a library says it is for (none means any) and the processors it
/// can be.
type MadeFor = (Option<String>, String);

/// A file used before and the copies of it that wait for their processors.
struct Held {
    path: PathBuf,
    bytes: Arc<[u8]>,
    copies: Vec<PrivateCopy>,
    /// Copies being made.
    coming: usize,
}

/// The files used before, the latest last.
pub(crate) struct Ahead(Mutex<Vec<Held>>);

/// The one of the process.
pub(crate) static AHEAD: Ahead = Ahead(Mutex::new(Vec::new()));

/// The entry of `path` while its bytes are these, moved to the end; one of
/// other bytes is forgotten.
fn used<'a>(held: &'a mut Vec<Held>, path: &Path, bytes: &[u8]) -> Option<&'a mut Held> {
    let entry = held.remove(held.iter().position(|h| h.path == path)?);
    if *entry.bytes != *bytes {
        return None;
    }
    held.push(entry);
    held.last_mut()
}

impl Ahead {
    fn held(&self) -> MutexGuard<'_, Vec<Held>> {
        self.0
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// The file at `path`, loaded from a copy of its own and never started.
    fn take(&'static self, path: &Path) -> Result<Loaded, Error> {
        let bytes = read_file(path)?;
        let ready = used(&mut self.held(), path, &bytes).and_then(|entry| entry.copies.pop());
        // The system may have cleared its temporary files meanwhile.
        let copy = match ready.filter(|copy| copy.0.exists()) {
            Some(copy) => copy,
            None => {
                #[cfg(test)]
                COLD.fetch_add(1, Ordering::Relaxed);
                PrivateCopy::of(&bytes, path)?
            }
        };
        let loaded = Loaded::load(copy, path)?;
        if crate::warmup::enabled() {
            let processors = loaded.made_for().1;
            let named = processors
                .split_whitespace()
                .filter(|p| *p != crate::description::ALL);
            self.prepare(path, bytes, named.count().clamp(1, 2));
        }
        Ok(loaded)
    }

    /// Hold `path` as the file used last and make on a thread of its own what it
    /// lacks of `count` copies.
    fn prepare(&'static self, path: &Path, bytes: Vec<u8>, count: usize) {
        let mut held = self.held();
        if used(&mut held, path, &bytes).is_none() {
            held.push(Held {
                path: path.into(),
                bytes: bytes.into(),
                copies: Vec::new(),
                coming: 0,
            });
        }
        let oldest = held.len().saturating_sub(FILES);
        let forgotten: Vec<Held> = held.drain(..oldest).collect();
        let entry = held.last_mut().expect("just used");
        let missing = count.saturating_sub(entry.copies.len() + entry.coming);
        entry.coming += missing;
        let (path, bytes) = (entry.path.clone(), entry.bytes.clone());
        drop(held);
        drop(forgotten);
        if missing == 0 {
            return;
        }
        let make = move || {
            for _ in 0..missing {
                let copy = PrivateCopy::of(&bytes, &path).ok();
                if let Some(copy) = &copy {
                    check_ahead(&copy.0);
                }
                let mut held = self.held();
                if let Some(entry) = held.iter_mut().find(|h| Arc::ptr_eq(&h.bytes, &bytes)) {
                    entry.coming -= 1;
                    entry.copies.extend(copy);
                }
            }
        };
        // Without the thread the next start makes its own.
        let _ = std::thread::Builder::new()
            .name("sweepersim-library".into())
            .spawn(make);
    }

    /// How many copies of `path` stand ready.
    #[cfg(test)]
    fn ready(&self, path: &Path) -> usize {
        let held = self.held();
        let entry = held.iter().find(|h| h.path == path);
        entry.map_or(0, |entry| entry.copies.len())
    }
}

/// The file at `path`, loaded from a copy of its own and never started.
pub(crate) fn take(path: &Path) -> Result<Loaded, Error> {
    AHEAD.take(path)
}

/// What the library at `path` says it is for; `None` if it is no firmware
/// library. A file is loaded once to be asked: the apps ask at every start.
pub(crate) fn made_for(path: &Path) -> Option<MadeFor> {
    static ASKED: Mutex<BTreeMap<PathBuf, (Vec<u8>, MadeFor)>> = Mutex::new(BTreeMap::new());
    let asked = || {
        ASKED
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    };
    let bytes = read_file(path).ok()?;
    if let Some((_, said)) = asked().get(path).filter(|(of, _)| *of == bytes) {
        return Some(said.clone());
    }
    let copy = PrivateCopy::of(&bytes, path).ok()?;
    let said = Loaded::load(copy, path).ok()?.made_for();
    asked().insert(path.into(), (bytes, said.clone()));
    Some(said)
}

#[cfg(test)]
mod tests;
