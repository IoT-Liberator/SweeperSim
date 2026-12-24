// SPDX-License-Identifier: Apache-2.0
//! The simulator's side of the firmware interface: one library loaded for one
//! processor, its private copy, what it is told of the robot, and its steps.

use super::engine::Library;
use super::names::{self, Sink, Source};
use super::recording::Tape;
use super::link::ns;
use crate::messages::Message;
use crate::robot::{Robot, Role};
use std::ffi::{c_char, c_void, CString};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use sweepersim_firmware::c;
use crate::pins::{Board, IrEdge, Sensors};

/// Size of each processor's flash.
const STORAGE_BYTES: usize = 65536;
/// Bytes a port to a processor or device holds on its way.
pub(crate) const PORT_BYTES: usize = 16 << 10;
/// Bytes the console takes in every step.
const CONSOLE_BYTES: usize = 1 << 20;
/// The function a firmware library exports.
pub(crate) const EXPORT: &[u8] = b"sweepersim_firmware\0";
/// A copy of a library that no other processor loads, so that its statics are
/// its own and start fresh. Removed with this value.
struct PrivateCopy(PathBuf);

impl PrivateCopy {
    fn of(library: &Path) -> Result<Self, String> {
        static NUMBER: AtomicU64 = AtomicU64::new(0);
        let name = format!(
            "sweepersim-{}-{}{}",
            std::process::id(),
            NUMBER.fetch_add(1, Ordering::Relaxed),
            std::env::consts::DLL_SUFFIX
        );
        let copy = Self(std::env::temp_dir().join(name));
        std::fs::copy(library, &copy.0).map_err(|e| format!("{}: {e}", library.display()))?;
        Ok(copy)
    }
}

impl Drop for PrivateCopy {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// What `start` is given, at fixed addresses until `stop` has returned.
struct Told {
    robot: c::Robot,
    _strings: Vec<CString>,
    _figures: Box<[c::Figure]>,
    _signals: Vec<Box<c::Signal>>,
    _inputs: Box<[*const c::Signal]>,
    _outputs: Box<[*const c::Signal]>,
    _ports: Box<[*const c_char]>,
    storage: Box<[u8]>,
}

/// Keeps `text` alive in `strings` and gives its address.
fn keep(strings: &mut Vec<CString>, text: &str) -> *const c_char {
    // A name from a description has no zero byte; one that had would end there.
    strings.push(CString::new(text.split('\0').next().unwrap_or_default()).unwrap_or_default());
    strings.last().expect("just pushed").as_ptr()
}

/// Which processor a library is loaded for, and what surrounds it.
pub(crate) struct Seat<'a> {
    pub robot: &'a Robot,
    /// The slot's name, or [`crate::robot::ALL`].
    pub processor: &'a str,
    pub role: Role,
    pub seed: u64,
    pub step_ns: u64,
    /// The processor's flash at the start.
    pub storage: &'a [u8],
    /// What is at the other end of the wire, if there is one, and its speed.
    pub peer: Option<(&'a str, u32)>,
}

/// What the ports bring to one step and take from it. The console is port 0,
/// the wire, if there is one, port 1.
#[derive(Default)]
struct Ports {
    count: usize,
    console: Box<[u8]>,
    wire: Box<[u8]>,
    /// The console's text that has no line end yet.
    partial: Vec<u8>,
    lines: Vec<Vec<u8>>,
    sent: Vec<u8>,
}

impl Ports {
    fn new(peer: bool) -> Self {
        Self {
            count: 1 + usize::from(peer),
            console: vec![0; CONSOLE_BYTES].into_boxed_slice(),
            wire: vec![0; PORT_BYTES].into_boxed_slice(),
            ..Self::default()
        }
    }

    fn print(&mut self, count: usize) {
        for &byte in &self.console[..count] {
            if byte == b'\n' {
                self.lines.push(std::mem::take(&mut self.partial));
            } else {
                self.partial.push(byte);
            }
        }
        // Text that never ends a line is handed over in pieces.
        if self.partial.len() >= CONSOLE_BYTES {
            self.lines.push(std::mem::take(&mut self.partial));
        }
    }
}

/// What the wire brings a step, and how much more it takes.
#[derive(Clone, Copy, Default)]
pub(crate) struct Wire<'a> {
    pub received: &'a [u8],
    pub room: usize,
}

/// A library of the firmware interface, loaded from a copy of its own.
pub(crate) struct Loaded {
    pub(crate) table: c::Firmware,
    // Declared in this order: unloaded before its file is removed.
    _library: Library,
    /// Kept only where a loaded file cannot be removed.
    _copy: Option<PrivateCopy>,
}

impl Loaded {
    pub(crate) fn open(path: &Path) -> Result<Self, String> {
        let file = path.display();
        let copy = PrivateCopy::of(path)?;
        let library = open_library(&copy.0, path)?;
        let export = library.symbol(EXPORT).map_err(|_| {
            let file = &file.to_string();
            let has = |name: &[u8]| library.symbol(name).is_ok();
            if has(b"sweepersim_register_library_v1_supports\0") {
                Message::LibraryIsRegisters { file }.text()
            } else if crate::library_runner::outdated::FIRMWARE.iter().any(|name| has(name)) {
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
                let message =
                    Message::LibraryVersion { file: &file.to_string(), version: version.into(), own: c::VERSION.into() };
                return Err(message.text());
            }
            if size < std::mem::size_of::<c::Firmware>() {
                return Err(format!("{file}: its description of itself is cut short."));
            }
            table.read()
        };
        Ok(Self { table, _library: library, _copy: cfg!(windows).then_some(copy) })
    }
}

/// One library running as one processor.
pub(crate) struct Firmware {
    processor: String,
    inputs: Vec<names::Input>,
    pub(crate) outputs: Vec<names::Output>,
    state: *mut c_void,
    told: Box<Told>,
    values: Vec<f64>,
    /// The outputs as the firmware left them: they hold until it changes them.
    pub(crate) held: Vec<f64>,
    /// A fault holds the processor: it is not called and drives nothing.
    pub(crate) halted: bool,
    changes: Vec<c::Change>,
    ports: Ports,
    role: Role,
    keep: Option<PathBuf>,
    // Declared last: stop runs before the library goes.
    library: Loaded,
}

// SAFETY: created, stepped and stopped by the one thread that owns the engine at
// a time; the interface promises serial calls, not a fixed thread.
unsafe impl Send for Firmware {}

/// The sentence in an error buffer.
fn sentence(error: &[u8; c::ERROR_BYTES]) -> String {
    let end = error.iter().position(|&b| b == 0).unwrap_or(error.len());
    String::from_utf8_lossy(&error[..end]).into_owned()
}

/// A string of the library's; `None` for a null pointer.
///
/// # Safety
/// `text` is null or ends in a zero byte.
unsafe fn read(text: *const c_char) -> Option<String> {
    (!text.is_null()).then(|| unsafe { std::ffi::CStr::from_ptr(text) }.to_string_lossy().into_owned())
}

fn open_library(path: &Path, shown: &Path) -> Result<Library, String> {
    Library::open(path).map_err(|why| {
        let shown = shown.display().to_string();
        // The loader names the path with its links resolved.
        let loaded = std::fs::canonicalize(path).unwrap_or_else(|_| path.into());
        let why = why.replace(&*loaded.to_string_lossy(), &shown).replace(&*path.to_string_lossy(), &shown);
        Message::LibraryLoad { file: &shown, why: &why }.text()
    })
}

/// What the library at `path` says it is for: its boards (none means any) and
/// the processors it can be. `None` if it is no firmware library.
pub(crate) fn made_for(path: &Path) -> Option<(Option<String>, String)> {
    let loaded = Loaded::open(path).ok()?;
    // SAFETY: the strings of the table live while the library is loaded.
    let (boards, processors) = unsafe { (read(loaded.table.boards), read(loaded.table.processors)) };
    Some((boards, processors.unwrap_or_default()))
}

impl Firmware {
    /// Loads a private copy of `path`, checks that it is for this robot and
    /// processor, and powers it up. `keep` receives the flash at the end.
    pub(crate) fn start(path: &Path, seat: &Seat, keep_in: Option<PathBuf>) -> Result<Self, String> {
        let file = path.display();
        let loaded = Loaded::open(path)?;
        let table = loaded.table;
        // SAFETY: the strings of the table live while the library is loaded.
        let (name, boards, processors) = unsafe { (read(table.name), read(table.boards), read(table.processors)) };
        let name = name.unwrap_or_else(|| file.to_string());
        if let Some(boards) = boards {
            let board = seat.robot.board.as_deref().unwrap_or("");
            if !boards.split_whitespace().any(|b| b == board) {
                let has = if board.is_empty() { "none" } else { board };
                return Err(Message::LibraryBoard { name: &name, boards: &boards, has }.text());
            }
        }
        let processors = processors.unwrap_or_default();
        // With one processor, "all" is that one.
        let alone = crate::robot::lanes(&seat.robot.processors).len() == 1;
        if !processors.split_whitespace().any(|p| p == seat.processor || (alone && p == crate::robot::ALL)) {
            let can = processors.split_whitespace().collect::<Vec<_>>().join(" or ");
            return Err(Message::LibraryProcessor { name: &name, can: &can, processor: seat.processor }.text());
        }
        let (Some(start), Some(_), Some(_)) = (table.start, table.step, table.stop) else {
            return Err(format!("{name} lacks a function: it needs start, step and stop."));
        };
        let inputs = names::inputs(seat.robot, seat.role);
        let outputs = names::outputs(seat.robot, seat.role);
        let told = Box::new(tell(seat, &inputs, &outputs));
        let mut error = [0; c::ERROR_BYTES];
        // SAFETY: what the robot points to stays until the value is dropped.
        let state = unsafe { start(&told.robot, &mut error) };
        let said = sentence(&error);
        let mut firmware = Self {
            processor: seat.processor.into(),
            values: vec![0.0; inputs.len()],
            held: vec![0.0; outputs.len()],
            halted: false,
            changes: Vec::new(),
            ports: Ports::new(seat.peer.is_some()),
            role: seat.role,
            inputs,
            outputs,
            state,
            told,
            keep: None,
            library: loaded,
        };
        if state.is_null() || !said.is_empty() {
            let why = if said.is_empty() { "the firmware did not start" } else { &said };
            return Err(format!("{}: {why}", seat.processor));
        }
        firmware.keep = keep_in;
        Ok(firmware)
    }

    /// The step at `time_ns`, from the inputs at that instant.
    pub(crate) fn step(
        &mut self,
        robot: &Robot,
        time_ns: u64,
        sensors: &Sensors,
        view: &Board,
        rays: &[c::Ray],
        edges: &[IrEdge],
        wire: Wire,
        mut record: Option<(&mut Tape, u8)>,
    ) -> Result<(), String> {
        // The lidar is wired to the navigating processor.
        let rays = if self.role == Role::Motion { &[] } else { rays };
        self.changes.clear();
        for edge in edges {
            let level = |input: &names::Input| input.source == Source::IrLevel(edge.receiver as usize);
            if let Some(input) = self.inputs.iter().position(level) {
                self.changes.push(c::Change {
                    time_ns: ns(edge.tick),
                    input: input as u32,
                    reserved: 0,
                    value: f64::from(edge.level),
                });
            }
        }
        for (value, input) in self.values.iter_mut().zip(&self.inputs) {
            *value = names::value(robot, input.source, sensors, view);
        }
        let received = [
            c::Received { bytes: std::ptr::null(), count: 0, reserved: 0 },
            c::Received { bytes: wire.received.as_ptr(), count: wire.received.len() as u32, reserved: 0 },
        ];
        let mut send = [
            c::Send { bytes: self.ports.console.as_mut_ptr(), capacity: CONSOLE_BYTES as u32, count: 0 },
            c::Send { bytes: self.ports.wire.as_mut_ptr(), capacity: wire.room.min(PORT_BYTES) as u32, count: 0 },
        ];
        let input = c::StepInput {
            size: std::mem::size_of::<c::StepInput>() as u32,
            ray_count: rays.len() as u32,
            change_count: self.changes.len() as u32,
            reserved: 0,
            time_ns,
            values: self.values.as_ptr(),
            rays: rays.as_ptr(),
            changes: self.changes.as_ptr(),
            received: received.as_ptr(),
        };
        let mut output = c::StepOutput {
            size: std::mem::size_of::<c::StepOutput>() as u32,
            reserved: 0,
            values: self.held.as_mut_ptr(),
            send: send.as_mut_ptr(),
        };
        let mut error = [0; c::ERROR_BYTES];
        let step = self.library.table.step.expect("checked at start");
        // SAFETY: the arrays have the lengths the library was told at start,
        // and are those of the step around which the recording is written.
        let code = unsafe {
            if let Some((tape, slot)) = &mut record {
                tape.input(*slot, &input, send.as_ptr())?;
            }
            let code = step(self.state, &input, &mut output, &mut error);
            if let Some((tape, slot)) = &mut record {
                tape.output(*slot, &output, code, &error)?;
            }
            code
        };
        let processor = &self.processor;
        let [console, to_wire] = [0, 1].map(|port| send[port].count);
        // What it printed before an error is part of the story.
        self.ports.sent.clear();
        if console > send[0].capacity || (self.ports.count > 1 && to_wire > send[1].capacity) {
            return Err(format!("{processor}: it sent more than the port takes."));
        }
        self.ports.print(console as usize);
        if self.ports.count > 1 {
            self.ports.sent.extend_from_slice(&self.ports.wire[..to_wire as usize]);
        }
        if code != 0 {
            let said = sentence(&error);
            let why = if said.is_empty() { "the firmware ended the run" } else { &said };
            return Err(format!("{processor}: {why}"));
        }
        for (value, output) in self.held.iter().zip(&self.outputs) {
            let [low, high] = output.range;
            if !(low..=high).contains(value) {
                return Err(format!("{processor}: {} is {value}; it takes {low} to {high}.", output.name));
            }
        }
        Ok(())
    }

    /// What the library's `start` was given.
    pub(crate) fn told(&self) -> &c::Robot {
        &self.told.robot
    }

    /// The processor's flash.
    pub(crate) fn storage(&self) -> &[u8] {
        &self.told.storage
    }

    /// What the last step sent to the wire.
    pub(crate) fn sent(&self) -> &[u8] {
        &self.ports.sent
    }

    /// The console's lines since the last call; at the end of a run also the
    /// text whose line never ended.
    pub(crate) fn take_lines(&mut self, end: bool) -> Vec<Vec<u8>> {
        if end && !self.ports.partial.is_empty() {
            self.ports.lines.push(std::mem::take(&mut self.ports.partial));
        }
        std::mem::take(&mut self.ports.lines)
    }

    pub(crate) fn processor(&self) -> &str {
        &self.processor
    }

    /// The value the processor drives `sink` with, if it has it.
    pub(crate) fn output(&self, sink: Sink) -> Option<f64> {
        let i = self.outputs.iter().position(|o| o.sink == sink)?;
        Some(if self.halted { 0.0 } else { self.held[i] })
    }
}

impl Drop for Firmware {
    fn drop(&mut self) {
        // Stop is owed for every start that returned a state.
        if let (false, Some(stop)) = (self.state.is_null(), self.library.table.stop) {
            // SAFETY: the state is from start, and this is its only stop.
            unsafe { stop(self.state) };
        }
        if let Some(keep) = &self.keep {
            if let Err(error) = std::fs::write(keep, &self.told.storage) {
                eprintln!("sweepersim: cannot keep persistent storage: {error}");
            }
        }
    }
}

fn tell(seat: &Seat, inputs: &[names::Input], outputs: &[names::Output]) -> Told {
    let robot = seat.robot;
    let mut strings = Vec::new();
    let bauds: Vec<_> = seat.peer.into_iter().collect();
    let figures: Box<[c::Figure]> = names::figures(robot, &bauds)
        .into_iter()
        .map(|(name, unit, value)| c::Figure { name: keep(&mut strings, &name), unit: keep(&mut strings, unit), value })
        .collect();
    let mut signals = Vec::new();
    let mut signal = |strings: &mut Vec<CString>, name: &str, unit: &str, range: [f64; 2], scale, pose, timed: bool| {
        signals.push(Box::new(c::Signal {
            size: std::mem::size_of::<c::Signal>() as u32,
            flags: if timed { c::TIMED } else { 0 },
            name: keep(strings, name),
            unit: keep(strings, unit),
            min: range[0],
            max: range[1],
            scale,
            offset: 0.0,
            pose,
        }));
        &**signals.last().expect("just pushed") as *const c::Signal
    };
    let input_list: Box<[_]> = inputs
        .iter()
        .map(|i| {
            let timed = matches!(i.source, Source::IrLevel(_));
            signal(&mut strings, &i.name, i.unit, i.range, i.scale, i.pose, timed)
        })
        .collect();
    let output_list: Box<[_]> = outputs
        .iter()
        .map(|o| signal(&mut strings, &o.name, o.unit, o.range, 1.0, [f64::NAN; 6], false))
        .collect();
    let mut storage = vec![0u8; STORAGE_BYTES].into_boxed_slice();
    let used = seat.storage.len().min(storage.len());
    storage[..used].copy_from_slice(&seat.storage[..used]);
    let port_list: Box<[*const c_char]> =
        std::iter::once("console").chain(seat.peer.map(|peer| peer.0)).map(|port| keep(&mut strings, port)).collect();
    let told = c::Robot {
        size: std::mem::size_of::<c::Robot>() as u32,
        storage_bytes: STORAGE_BYTES as u32,
        name: keep(&mut strings, &robot.name),
        board: keep(&mut strings, robot.board.as_deref().unwrap_or("")),
        processor: keep(&mut strings, seat.processor),
        step_ns: seat.step_ns,
        seed: seat.seed,
        figure_count: figures.len() as u32,
        input_count: input_list.len() as u32,
        output_count: output_list.len() as u32,
        port_count: port_list.len() as u32,
        figures: figures.as_ptr(),
        inputs: input_list.as_ptr(),
        outputs: output_list.as_ptr(),
        ports: port_list.as_ptr(),
        storage: storage.as_mut_ptr(),
    };
    Told {
        robot: told,
        _strings: strings,
        _figures: figures,
        _signals: signals,
        _inputs: input_list,
        _outputs: output_list,
        _ports: port_list,
        storage,
    }
}

/// Builds `tests/firmware/NAME.c` as a library of the calling test's own.
#[cfg(test)]
pub(crate) fn test_library(name: &str) -> PathBuf {
    static NUMBER: AtomicU64 = AtomicU64::new(0);
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let out = std::env::temp_dir().join(format!(
        "sweepersim-test-{}-{}-{name}{}",
        std::process::id(),
        NUMBER.fetch_add(1, Ordering::Relaxed),
        std::env::consts::DLL_SUFFIX
    ));
    let mut compiler = std::process::Command::new(if cfg!(windows) { "clang" } else { "cc" });
    compiler.args(["-shared", "-I"]).arg(root.join("../firmware/include"));
    if cfg!(unix) {
        compiler.arg("-fPIC");
    }
    let source = root.join("tests/firmware").join(format!("{name}.c"));
    assert!(compiler.arg("-o").arg(&out).arg(source).status().unwrap().success());
    out
}

#[cfg(test)]
mod tests;
