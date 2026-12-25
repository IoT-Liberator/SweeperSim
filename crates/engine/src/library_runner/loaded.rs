// SPDX-License-Identifier: Apache-2.0
//! Firmware libraries as they are loaded, each processor's from a private copy
//! of its own. Loading a new copy takes long enough to be felt at a start, so
//! copies of the files used last are loaded ahead.

use super::engine::Library;
use crate::messages::Message;
use std::ffi::c_char;
use std::path::{Path, PathBuf};
use std::sync::{
    atomic::{AtomicU64, Ordering},
    Arc, Mutex, MutexGuard,
};
use sweepersim_firmware::c;

/// The function a firmware library exports.
pub(crate) const EXPORT: &[u8] = b"sweepersim_firmware\0";

/// A copy of a library that no other processor loads, so that its statics are
/// its own and start fresh. Removed with this value.
struct PrivateCopy(PathBuf);

impl PrivateCopy {
    fn of(library: &[u8], shown: &Path) -> Result<Self, String> {
        if cfg!(windows) {
            clear_left_copies();
        }
        static NUMBER: AtomicU64 = AtomicU64::new(0);
        let name = format!(
            "sweepersim-{}-{}{}",
            std::process::id(),
            NUMBER.fetch_add(1, Ordering::Relaxed),
            std::env::consts::DLL_SUFFIX
        );
        let copy = Self(std::env::temp_dir().join(name));
        std::fs::write(&copy.0, library).map_err(|e| format!("{}: {e}", shown.display()))?;
        Ok(copy)
    }
}

/// Copies held ready when a program ended stay behind where a loaded file
/// cannot be removed. Those of programs still running do not give way.
fn clear_left_copies() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        for entry in std::fs::read_dir(std::env::temp_dir())
            .into_iter()
            .flatten()
            .flatten()
        {
            let numbered = entry.file_name().to_str().is_some_and(is_copy);
            // A young one may be about to be loaded.
            let old = entry
                .metadata()
                .and_then(|m| m.modified())
                .is_ok_and(|t| t.elapsed().is_ok_and(|age| age.as_secs() > 60));
            if numbered && old {
                let _ = std::fs::remove_file(entry.path());
            }
        }
    });
}

/// `name` is one [`PrivateCopy`] gives: `sweepersim-PROCESS-NUMBER`.
fn is_copy(name: &str) -> bool {
    let numbers = name
        .strip_prefix("sweepersim-")
        .and_then(|n| n.strip_suffix(std::env::consts::DLL_SUFFIX));
    let digits = |n: &str| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit());
    numbers
        .and_then(|n| n.split_once('-'))
        .is_some_and(|(process, copy)| digits(process) && digits(copy))
}

impl Drop for PrivateCopy {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// A library of the firmware interface, loaded from a copy of its own.
pub(crate) struct Loaded {
    pub(crate) table: c::Firmware,
    // Declared in this order: unloaded before its file is removed.
    _library: Library,
    /// Kept only where a loaded file cannot be removed.
    _copy: Option<PrivateCopy>,
}

// SAFETY: the table points into the library, which the value keeps loaded;
// nothing of either belongs to the thread that loaded it.
unsafe impl Send for Loaded {}

fn read_file(path: &Path) -> Result<Vec<u8>, String> {
    std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))
}

#[cfg(test)]
thread_local!(static LOADS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) });

impl Loaded {
    /// Load the file at `path` now.
    pub(crate) fn open(path: &Path) -> Result<Self, String> {
        Self::load(&read_file(path)?, path)
    }

    fn load(bytes: &[u8], path: &Path) -> Result<Self, String> {
        #[cfg(test)]
        LOADS.with(|n| n.set(n.get() + 1));
        let file = path.display();
        let copy = PrivateCopy::of(bytes, path)?;
        let library = open_library(&copy.0, path)?;
        let export = library.symbol(EXPORT).map_err(|_| {
            let file = &file.to_string();
            let has = |name: &[u8]| library.symbol(name).is_ok();
            if has(b"sweepersim_register_library_v1_supports\0") {
                Message::LibraryIsRegisters { file }.text()
            } else if crate::library_runner::outdated::FIRMWARE
                .iter()
                .any(|name| has(name))
            {
                Message::LibraryOutdated { file }.text()
            } else {
                Message::LibraryUnknown { file }.text()
            }
        })?;
        // SAFETY: the symbol has the type the interface gives it; the first two
        // fields of the table are there in every version.
        let table = unsafe {
            let export: unsafe extern "C" fn() -> *const c::Firmware = std::mem::transmute(export);
            let table = export();
            if table.is_null() {
                return Err(format!("{file}: sweepersim_firmware returned nothing."));
            }
            let size = table.cast::<u32>().read() as usize;
            let version = table.cast::<u32>().add(1).read();
            if version != c::VERSION {
                let message = Message::LibraryVersion {
                    file: &file.to_string(),
                    version: version.into(),
                    own: c::VERSION.into(),
                };
                return Err(message.text());
            }
            if size < std::mem::size_of::<c::Firmware>() {
                return Err(format!("{file}: its description of itself is cut short."));
            }
            table.read()
        };
        Ok(Self {
            table,
            _library: library,
            _copy: cfg!(windows).then_some(copy),
        })
    }

    /// The boards it says it is for (none means any) and the processors it can
    /// be.
    fn made_for(&self) -> (Option<String>, String) {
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
        unsafe { std::ffi::CStr::from_ptr(text) }
            .to_string_lossy()
            .into_owned()
    })
}

fn open_library(path: &Path, shown: &Path) -> Result<Library, String> {
    Library::open(path).map_err(|why| {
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

/// How many files' copies are held ready.
const FILES: usize = 4;

/// A file used before and copies of it that wait for their processor.
struct Held {
    path: PathBuf,
    bytes: Arc<[u8]>,
    made_for: (Option<String>, String),
    ready: Vec<Loaded>,
    /// Copies being loaded.
    coming: usize,
}

/// The files used before, the latest last.
struct Ahead(Mutex<Vec<Held>>);

/// The one of the process.
static AHEAD: Ahead = Ahead(Mutex::new(Vec::new()));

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

    /// Hold `path` as the file used last.
    fn keep(
        &self,
        path: &Path,
        bytes: Vec<u8>,
        made_for: (Option<String>, String),
        ready: Option<Loaded>,
    ) {
        let mut held = self.held();
        if used(&mut held, path, &bytes).is_none() {
            let entry = Held {
                path: path.into(),
                bytes: bytes.into(),
                made_for,
                ready: Vec::new(),
                coming: 0,
            };
            held.push(entry);
        }
        held.last_mut().expect("just used").ready.extend(ready);
        let oldest = held.len().saturating_sub(FILES);
        let forgotten: Vec<Held> = held.drain(..oldest).collect();
        drop(held);
        drop(forgotten);
    }

    /// Load on a thread of its own what `path` lacks of one copy for each processor
    /// it says it can be.
    fn fill(&'static self, path: &Path) {
        let mut held = self.held();
        let Some(entry) = held.iter_mut().find(|h| h.path == path) else {
            return;
        };
        let processors = entry
            .made_for
            .1
            .split_whitespace()
            .filter(|p| *p != crate::robot::ALL);
        let missing = processors
            .count()
            .clamp(1, 2)
            .saturating_sub(entry.ready.len() + entry.coming);
        if missing == 0 {
            return;
        }
        entry.coming += missing;
        let (path, bytes) = (entry.path.clone(), entry.bytes.clone());
        drop(held);
        let load = move || {
            for _ in 0..missing {
                let loaded = Loaded::load(&bytes, &path).ok();
                let mut held = self.held();
                if let Some(entry) = held.iter_mut().find(|h| Arc::ptr_eq(&h.bytes, &bytes)) {
                    entry.coming -= 1;
                    entry.ready.extend(loaded);
                }
            }
        };
        // Without the thread the next start loads its own.
        let _ = std::thread::Builder::new()
            .name("sweepersim-library".into())
            .spawn(load);
    }

    /// A copy of the file at `path`, loaded and never started.
    fn take(&'static self, path: &Path) -> Result<Loaded, String> {
        let bytes = read_file(path)?;
        let ready = used(&mut self.held(), path, &bytes).and_then(|entry| entry.ready.pop());
        let loaded = match ready {
            Some(loaded) => loaded,
            None => Loaded::load(&bytes, path)?,
        };
        self.keep(path, bytes, loaded.made_for(), None);
        self.fill(path);
        Ok(loaded)
    }

    /// What the library at `path` says it is for: its boards (none means any) and
    /// the processors it can be. `None` if it is no firmware library.
    fn made_for(&'static self, path: &Path) -> Option<(Option<String>, String)> {
        let bytes = read_file(path).ok()?;
        let known = used(&mut self.held(), path, &bytes).map(|entry| entry.made_for.clone());
        let made_for = match known {
            Some(made_for) => made_for,
            None => {
                let loaded = Loaded::load(&bytes, path).ok()?;
                let made_for = loaded.made_for();
                self.keep(path, bytes, made_for.clone(), Some(loaded));
                made_for
            }
        };
        self.fill(path);
        Some(made_for)
    }
}

/// A copy of the file at `path`, loaded and never started.
pub(crate) fn take(path: &Path) -> Result<Loaded, String> {
    AHEAD.take(path)
}

/// What the library at `path` says it is for: its boards (none means any) and
/// the processors it can be. `None` if it is no firmware library.
pub(crate) fn made_for(path: &Path) -> Option<(Option<String>, String)> {
    AHEAD.made_for(path)
}

/// How many copies of `path` stand ready.
#[cfg(test)]
fn ready(ahead: &Ahead, path: &Path) -> usize {
    ahead
        .held()
        .iter()
        .find(|h| h.path == path)
        .map_or(0, |entry| entry.ready.len())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::library_runner::firmware::test_library;

    /// Its own, which the other tests' libraries do not push this one out of.
    static OWN: Ahead = Ahead(Mutex::new(Vec::new()));

    fn awaited(path: &Path, copies: usize) {
        for _ in 0..500 {
            if ready(&OWN, path) >= copies {
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        panic!("{copies} copies of {} never stood ready", path.display());
    }

    fn loads() -> usize {
        LOADS.with(std::cell::Cell::get)
    }

    /// Loading a new copy takes long: what a start needs has been loaded before
    /// it, each copy an image of its own, and a changed file is loaded anew.
    #[test]
    fn a_library_used_before_stands_ready() {
        let file = test_library("counter");
        assert_eq!(OWN.made_for(&file).unwrap().1, "ap mcu");
        awaited(&file, 2);
        let before = loads();
        assert_eq!(OWN.made_for(&file).unwrap().1, "ap mcu");
        let (first, second) = (OWN.take(&file).unwrap(), OWN.take(&file).unwrap());
        assert_eq!(loads(), before, "a start loaded what stood ready");
        let step = |loaded: &Loaded| loaded.table.step.map(|f| f as usize);
        assert_ne!(step(&first), step(&second));
        awaited(&file, 2);

        let other = test_library("other_board");
        std::fs::copy(&other, &file).unwrap();
        let before = loads();
        let changed = OWN.take(&file).unwrap();
        assert_eq!(loads(), before + 1);
        assert_eq!(changed.made_for().0.as_deref(), Some("g1_mainboard"));
        std::fs::remove_file(file).unwrap();
        std::fs::remove_file(other).unwrap();
    }

    #[test]
    fn only_the_engines_copies_are_taken_for_copies() {
        let dll = std::env::consts::DLL_SUFFIX;
        assert!(is_copy(&format!("sweepersim-41-7{dll}")));
        for other in [
            "sweepersim-test-41-7-counter",
            "sweepersim-41",
            "sweepersim-41-7-x",
            "other-41-7",
        ] {
            assert!(!is_copy(&format!("{other}{dll}")), "{other}");
        }
    }

    /// The loader resolves the path it is given, as of `/var` on macOS: the file
    /// is still named as the user gave it.
    #[test]
    fn a_file_that_does_not_load_is_named_as_given() {
        let directory =
            std::env::temp_dir().join(format!("sweepersim-load-{}", std::process::id()));
        std::fs::create_dir_all(directory.join("inner")).unwrap();
        let file = directory.join("inner").join("..").join("text");
        std::fs::write(&file, "not a library").unwrap();
        let said = open_library(&file, Path::new("notes.txt")).err().unwrap();
        assert!(said.starts_with("notes.txt could not be loaded"), "{said}");
        assert!(
            !said.contains(&format!("sweepersim-load-{}", std::process::id())),
            "{said}"
        );
        std::fs::remove_dir_all(directory).unwrap();
    }
}
