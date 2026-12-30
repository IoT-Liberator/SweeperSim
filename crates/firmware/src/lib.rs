// SPDX-License-Identifier: Apache-2.0
//! Firmware for a SweeperSim robot, written in Rust.
//!
//! Firmware is a dynamic library (`crate-type = ["cdylib"]`). The simulator
//! loads it for one processor of the robot, or as the whole robot, and calls it
//! every millisecond of simulated time. Implement [`Firmware`] and export it
//! with [`firmware!`]: names of sensors and motors are looked up once, in
//! [`start`](Firmware::start), and used in every [`step`](Firmware::step).
//! `examples/minimal-universal` is a complete one.
//!
//! Time stands still inside a step, so never wait there: return, and look again
//! in the next step. Threads of your own may run only during a step and must
//! have ended when the firmware is dropped. Statics start fresh at every start
//! and are not shared between processors. The library must be complete in one
//! file: beside it only the system's own libraries are found.
//!
//! C firmware includes `include/sweepersim_firmware.h` instead; [`c`] has its
//! types.

/// Declares `repr(C)` structures and lists their fields in `LAYOUTS`, so that
/// none can be left out of the comparison with the C header.
macro_rules! structs {
    ($($(#[$doc:meta])* $c_name:literal $name:ident {
        $($(#[$field_doc:meta])* $field:ident: $type:ty,)*
    })*) => {
        $(
            $(#[$doc])*
            #[repr(C)]
            #[derive(Clone, Copy, Debug)]
            pub struct $name {
                $($(#[$field_doc])* pub $field: $type,)*
            }
        )*
        #[doc(hidden)]
        pub const LAYOUTS: &[$crate::c::Layout] = &[$($crate::c::Layout {
            c_name: $c_name,
            size: ::core::mem::size_of::<$name>(),
            fields: &[$((
                stringify!($field),
                ::core::mem::offset_of!($name, $field),
                ::core::mem::size_of::<$type>(),
            )),*],
        }),*];
    };
}

pub mod c;
pub mod recording;
pub mod registers;

pub use c::{Change, Ray};

use std::ffi::{c_char, c_void, CStr};
use std::mem::MaybeUninit;
use std::ops::RangeInclusive;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::slice;

/// Firmware of one processor. The value is its memory: made at power-up,
/// dropped when the processor stops. All calls come from one thread.
///
/// A panic ends the run with its message; it does not take the simulator down,
/// unless the library is built with `panic = "abort"`.
pub trait Firmware: Sized {
    /// The processor powers up. An `Err` refuses to start.
    fn start(robot: &Robot) -> Result<Self, Refusal>;
    /// One step of simulated time. An `Err` ends the run.
    fn step(&mut self, step: &mut Step) -> Result<(), Refusal>;
}

/// Why the firmware does not go on: one sentence, shown to the user behind the
/// processor's name. Make one with `"no dock in sight".into()`.
#[derive(Debug)]
pub struct Refusal(String);

impl From<String> for Refusal {
    fn from(sentence: String) -> Self {
        Self(sentence)
    }
}

impl From<&str> for Refusal {
    fn from(sentence: &str) -> Self {
        Self(sentence.into())
    }
}

/// An input of this processor, such as a bumper switch or an encoder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Input(usize);

/// An output of this processor, such as a motor's duty.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Output(usize);

/// A serial port of this processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Port(usize);

/// What this processor of the robot has, given to [`Firmware::start`]. The
/// names, with units and signs, are listed in `docs/firmware-names.md`.
pub struct Robot(c::Robot);

impl Robot {
    /// The robot's name, to show, not to decide by.
    pub fn name(&self) -> &str {
        // SAFETY: the simulator keeps what the robot points to
        // valid and unchanged from start to stop.
        // SAFETY: as in `name`.
        unsafe { text(self.0.name) }
    }

    /// The board's name; empty if the robot's description has none.
    pub fn board(&self) -> &str {
        // SAFETY: as in `name`.
        unsafe { text(self.0.board) }
    }

    /// Which processor this is, or `all`.
    pub fn processor(&self) -> &str {
        // SAFETY: as in `name`.
        unsafe { text(self.0.processor) }
    }

    /// Simulated time from one step to the next.
    pub fn step_ns(&self) -> u64 {
        self.0.step_ns
    }

    /// The session's seed, for firmware that needs chance.
    pub fn seed(&self) -> u64 {
        self.0.seed
    }

    /// The processor's flash: zero in a new session, kept when the robot
    /// restarts. Write it in a step, with [`Step::storage`].
    pub fn storage(&self) -> &[u8] {
        // SAFETY: as in `name`; `storage` has `storage_bytes` bytes.
        unsafe { list(self.0.storage, self.0.storage_bytes) }
    }

    /// A fixed number of the robot, such as `wheel.track`.
    pub fn figure(&self, name: &str) -> Result<f64, Refusal> {
        self.find_figure(name)
            .ok_or_else(|| self.missing("figure", name))
    }

    /// Every figure with its name, for those that the robot's description
    /// names, such as the places of the floor sensors.
    pub fn figures(&self) -> impl Iterator<Item = (&str, f64)> {
        // SAFETY: as in `name`, for the list and its count.
        let figures = unsafe { list(self.0.figures, self.0.figure_count) };
        figures
            .iter()
            // SAFETY: as in `name`.
            .map(|figure| (unsafe { text(figure.name) }, figure.value))
    }

    /// Every input with its name, for those that the robot's description names,
    /// such as the cliff sensors.
    pub fn inputs(&self) -> impl Iterator<Item = (&str, Input)> {
        // SAFETY: as in `name`, for the list and its count.
        let names = unsafe { signal_names(self.0.inputs, self.0.input_count) };
        names.enumerate().map(|(index, name)| (name, Input(index)))
    }

    /// The input of this name; without it the robot does not start.
    pub fn input(&self, name: &str) -> Result<Input, Refusal> {
        self.find_input(name)
            .ok_or_else(|| self.missing("input", name))
    }

    pub fn output(&self, name: &str) -> Result<Output, Refusal> {
        self.find_output(name)
            .ok_or_else(|| self.missing("output", name))
    }

    /// The port to the processor or device of this name; `console` for text.
    pub fn port(&self, name: &str) -> Result<Port, Refusal> {
        self.find_port(name)
            .ok_or_else(|| self.missing("port", name))
    }

    /// Like [`figure`](Self::figure), for one the firmware can do without.
    pub fn find_figure(&self, name: &str) -> Option<f64> {
        // SAFETY: as in `name`, for the list and its count.
        let figures = unsafe { list(self.0.figures, self.0.figure_count) };
        figures
            .iter()
            // SAFETY: as in `name`.
            .find(|figure| unsafe { text(figure.name) } == name)
            .map(|figure| figure.value)
    }

    pub fn find_input(&self, name: &str) -> Option<Input> {
        self.inputs()
            .find(|input| input.0 == name)
            .map(|input| input.1)
    }

    pub fn find_output(&self, name: &str) -> Option<Output> {
        // SAFETY: as in `name`, for the list and its count.
        let mut names = unsafe { signal_names(self.0.outputs, self.0.output_count) };
        names.position(|output| output == name).map(Output)
    }

    pub fn find_port(&self, name: &str) -> Option<Port> {
        // SAFETY: as in `name`, for the list and its count.
        let ports = unsafe { list(self.0.ports, self.0.port_count) };
        ports
            .iter()
            // SAFETY: as in `name`.
            .position(|port| unsafe { text(*port) } == name)
            .map(Port)
    }

    /// Where a sensor sits: x, y, z, roll, pitch, yaw in the body frame, in
    /// metres and radians. It looks along its own +X. `None` if the robot's
    /// description gives no place.
    pub fn pose(&self, input: Input) -> Option<[f64; 6]> {
        let pose = self.input_signal(input).pose;
        (!pose.iter().any(|part| part.is_nan())).then_some(pose)
    }

    /// The values an output takes; one outside them ends the run.
    pub fn limits(&self, output: Output) -> RangeInclusive<f64> {
        // SAFETY: as in `name`; a signal begins with its size, and zero is a value
        // of each of its fields.
        let signal = unsafe { copy_of(list(self.0.outputs, self.0.output_count)[output.0]) };
        signal.min..=signal.max
    }

    fn input_signal(&self, input: Input) -> c::Signal {
        // SAFETY: as in `limits`.
        unsafe { copy_of(list(self.0.inputs, self.0.input_count)[input.0]) }
    }

    fn missing(&self, kind: &str, name: &str) -> Refusal {
        Refusal(format!(
            "processor {} of this robot has no {kind} {name}",
            self.processor()
        ))
    }
}

/// One step, given to [`Firmware::step`].
pub struct Step<'a> {
    robot: &'a Robot,
    input: c::StepInput,
    output: c::StepOutput,
}

impl<'a> Step<'a> {
    /// Simulated time at the start of this step; the first is 0.
    pub fn time_ns(&self) -> u64 {
        self.input.time_ns
    }

    /// What stands at the pin or in the register, such as a converter code.
    pub fn raw(&self, input: Input) -> f64 {
        // SAFETY: during the step the arrays have the lengths
        // that the robot and the input give.
        unsafe { list(self.input.values, self.robot.0.input_count)[input.0] }
    }

    /// The value in the input's unit.
    pub fn read(&self, input: Input) -> f64 {
        let signal = self.robot.input_signal(input);
        self.raw(input) * signal.scale + signal.offset
    }

    /// Whether a switch is 1.
    pub fn is_on(&self, input: Input) -> bool {
        self.raw(input) != 0.0
    }

    /// Sets an output. It acts from this step's time and holds until set again,
    /// like a register. A value outside the output's range ends the run.
    pub fn set(&mut self, output: Output, value: f64) {
        let count = self.robot.0.output_count;
        // SAFETY: as above; the firmware has the step alone, so nothing else uses the
        // outputs.
        unsafe { list_mut(self.output.values, count)[output.0] = value }
    }

    /// The lidar measurements since the last step, in order. Empty on a
    /// processor without the lidar. `include/sweepersim_firmware.h` has the
    /// formula from a ray to the point it hit, at `SweeperSimRay`.
    pub fn rays(&self) -> &'a [Ray] {
        // SAFETY: as in `raw`.
        unsafe { list(self.input.rays, self.input.ray_count) }
    }

    /// The exact times at which a timed input took a new value since the last
    /// step, in order; for pulses shorter than a step. Nothing for an input
    /// that is not timed; `docs/firmware-names.md` says which are.
    pub fn changes(&self, input: Input) -> impl Iterator<Item = &'a Change> {
        // SAFETY: as in `raw`.
        let changes = unsafe { list(self.input.changes, self.input.change_count) };
        changes
            .iter()
            .filter(move |change| change.input as usize == input.0)
    }

    /// The bytes that arrived on a port since the last step. Those not taken
    /// now are lost.
    pub fn received(&self, port: Port) -> &'a [u8] {
        // SAFETY: as in `raw`.
        let received = unsafe { list(self.input.received, self.robot.0.port_count) }[port.0];
        // SAFETY: `bytes` has `count` bytes during the step.
        unsafe { list(received.bytes, received.count) }
    }

    /// How many more bytes a port takes in this step.
    pub fn room(&self, port: Port) -> usize {
        // SAFETY: as in `raw`.
        let send = unsafe { list(self.output.send, self.robot.0.port_count) }[port.0];
        (send.capacity - send.count) as usize
    }

    /// Sends as many of the bytes as the port still takes and returns how many.
    /// What is sent to a port in one step travels as one burst, at the port's
    /// speed.
    pub fn send(&mut self, port: Port, bytes: &[u8]) -> usize {
        let count = bytes.len().min(self.room(port));
        // SAFETY: as in `set`.
        let send = &mut unsafe { list_mut(self.output.send, self.robot.0.port_count) }[port.0];
        // SAFETY: the port's buffer has `capacity` bytes, the firmware's to write
        // during the step.
        let buffer = unsafe { list_mut(send.bytes, send.capacity) };
        buffer[send.count as usize..][..count].copy_from_slice(&bytes[..count]);
        send.count += count as u32;
        count
    }

    /// The processor's flash, see [`Robot::storage`].
    pub fn storage(&mut self) -> &mut [u8] {
        // SAFETY: the flash is writable from start to stop, and `&mut self` keeps
        // any other slice of it through this step away.
        unsafe { list_mut(self.robot.0.storage, self.robot.0.storage_bytes) }
    }
}

/// Exports a [`Firmware`] as this library's firmware. Once in a library.
///
/// ```text
/// firmware!(
///     MyFirmware,
///     name: concat!("my-firmware ", env!("CARGO_PKG_VERSION")),
///     boards: "s50_mainboard",
///     processors: "ap mcu",
/// );
/// ```
///
/// `name` is shown to people. `boards` are the boards it is for, separated by
/// spaces; without it, any robot will do. `processors` are the processors it can
/// be, by the names in the robot's description, or `all` for the whole robot.
/// All three are literals, or macros such as `concat!` that make one.
#[macro_export]
macro_rules! firmware {
    ($firmware:ty, name: $name:expr, $(boards: $boards:expr,)? processors: $processors:expr $(,)?) => {
        #[no_mangle]
        pub extern "C" fn sweepersim_firmware() -> *const $crate::c::Firmware {
            static TABLE: $crate::c::Firmware = {
                const fn text(text: &str) -> &::std::ffi::CStr {
                    match ::std::ffi::CStr::from_bytes_with_nul(text.as_bytes()) {
                        Ok(text) => text,
                        Err(_) => panic!("a zero byte in a firmware's name, boards or processors"),
                    }
                }
                let boards: &[&::std::ffi::CStr] = &[$(text(concat!($boards, "\0")))?];
                $crate::table::<$firmware>(
                    text(concat!($name, "\0")),
                    if boards.is_empty() { None } else { Some(boards[0]) },
                    text(concat!($processors, "\0")),
                )
            };
            &TABLE
        }
    };
}

/// The C table of a firmware, for [`firmware!`].
#[doc(hidden)]
pub const fn table<F: Firmware>(
    name: &'static CStr,
    boards: Option<&'static CStr>,
    processors: &'static CStr,
) -> c::Firmware {
    c::Firmware {
        size: size_of::<c::Firmware>() as u32,
        version: c::VERSION,
        name: name.as_ptr(),
        boards: match boards {
            Some(boards) => boards.as_ptr(),
            None => std::ptr::null(),
        },
        processors: processors.as_ptr(),
        start: Some(start::<F>),
        step: Some(step::<F>),
        stop: Some(stop::<F>),
    }
}

/// What the simulator holds between the calls.
struct State<F> {
    robot: Robot,
    firmware: F,
}

/// # Safety
/// `robot` and `error` are what the interface gives `start`; what the robot
/// points to stays valid until `stop` returns.
unsafe extern "C" fn start<F: Firmware>(
    robot: *const c::Robot,
    error: *mut [u8; c::ERROR_BYTES],
) -> *mut c_void {
    // SAFETY: what the robot points to stays valid until stop.
    let robot = Robot(unsafe { copy_of(robot) });
    let firmware = caught(|| F::start(&robot));
    match firmware {
        Ok(firmware) => Box::into_raw(Box::new(State { robot, firmware })).cast(),
        Err(refusal) => {
            // SAFETY: `error` is the simulator's buffer.
            unsafe { write_sentence(error, &refusal.0) };
            std::ptr::null_mut()
        }
    }
}

/// # Safety
/// `state` is from `start` of the same `F` and not stopped, and the other
/// pointers are what the interface gives `step`; no calls overlap.
unsafe extern "C" fn step<F: Firmware>(
    state: *mut c_void,
    input: *const c::StepInput,
    output: *mut c::StepOutput,
    error: *mut [u8; c::ERROR_BYTES],
) -> i32 {
    // SAFETY: the state is from `start`; the rest is valid during this call and
    // nothing else uses it.
    let state = unsafe { &mut *state.cast::<State<F>>() };
    let mut step = Step {
        robot: &state.robot,
        // SAFETY: `input` begins with its size; zero is a value of every field.
        input: unsafe { copy_of(input) },
        // SAFETY: the same for `output`.
        output: unsafe { copy_of(output) },
    };
    match caught(|| state.firmware.step(&mut step)) {
        Ok(()) => 0,
        Err(refusal) => {
            // SAFETY: `error` is the simulator's buffer.
            unsafe { write_sentence(error, &refusal.0) };
            1
        }
    }
}

/// # Safety
/// `state` is from `start` of the same `F`, and this is its last use.
unsafe extern "C" fn stop<F: Firmware>(state: *mut c_void) {
    // SAFETY: the state is from `start`, and stop is its last use.
    let state = unsafe { Box::from_raw(state.cast::<State<F>>()) };
    // Stop has no way to report; the panic is on standard error already.
    let _ = caught(|| {
        drop(state);
        Ok(())
    });
}

/// Runs firmware code. A panic must not cross into C: it becomes a refusal.
fn caught<T>(code: impl FnOnce() -> Result<T, Refusal>) -> Result<T, Refusal> {
    catch_unwind(AssertUnwindSafe(code)).unwrap_or_else(|panic| {
        let message = panic
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| panic.downcast_ref::<String>().map(String::as_str))
            .unwrap_or("for no stated reason");
        let refusal = Refusal(format!("the firmware panicked: {message}"));
        // Dropping what a panic carries could panic again.
        std::mem::forget(panic);
        Err(refusal)
    })
}

/// # Safety
/// `error` points to the simulator's buffer.
unsafe fn write_sentence(error: *mut [u8; c::ERROR_BYTES], sentence: &str) {
    let mut end = sentence.len().min(c::ERROR_BYTES - 1);
    while !sentence.is_char_boundary(end) {
        end -= 1;
    }
    // SAFETY: `error` is the simulator's buffer, lent for this call.
    let error = unsafe { &mut *error };
    error[..end].copy_from_slice(&sentence.as_bytes()[..end]);
    error[end] = 0;
}

/// A copy of a structure of the simulator's that begins with its size. An older
/// simulator's is shorter than `T`: what it lacks is zero in the copy.
///
/// # Safety
/// `given` has as many bytes as it says, and zero is a value of every field of
/// `T`.
unsafe fn copy_of<T>(given: *const T) -> T {
    // SAFETY: every such structure begins with its size, a `u32`.
    let size = unsafe { given.cast::<u32>().read() } as usize;
    let mut copy = MaybeUninit::<T>::zeroed();
    // SAFETY: `bytes` is within both structures, and by the caller's promise the
    // zeros left over make a `T`.
    unsafe {
        let bytes = size.min(size_of::<T>());
        given
            .cast::<u8>()
            .copy_to_nonoverlapping(copy.as_mut_ptr().cast(), bytes);
        copy.assume_init()
    }
}

/// # Safety
/// The list is the simulator's, of this length, and its names outlive `'a`.
unsafe fn signal_names<'a>(
    signals: *const *const c::Signal,
    count: u32,
) -> impl Iterator<Item = &'a str> {
    // SAFETY: the caller's promise for the list.
    let signals = unsafe { list(signals, count) };
    signals
        .iter()
        // SAFETY: each item is a signal of the simulator's, which begins with its size
        // and whose name outlives 'a.
        .map(|signal| unsafe { text(copy_of(*signal).name) })
}

/// A string of the simulator's; empty for one that is not UTF-8.
///
/// # Safety
/// `text` ends in a zero byte and outlives `'a`.
unsafe fn text<'a>(text: *const c_char) -> &'a str {
    // SAFETY: the caller's promise.
    unsafe { CStr::from_ptr(text) }.to_str().unwrap_or("")
}

/// An array given as pointer and length, which C may leave null when empty.
///
/// # Safety
/// `items` points to `count` items that outlive `'a`.
unsafe fn list<'a, T>(items: *const T, count: u32) -> &'a [T] {
    if count == 0 {
        &[]
    } else {
        // SAFETY: not empty, so `count` items by the caller's promise.
        unsafe { slice::from_raw_parts(items, count as usize) }
    }
}

/// # Safety
/// As [`list`], and nothing else uses the items during `'a`.
unsafe fn list_mut<'a, T>(items: *mut T, count: u32) -> &'a mut [T] {
    if count == 0 {
        &mut []
    } else {
        // SAFETY: not empty, so `count` items used by nothing else, as promised.
        unsafe { slice::from_raw_parts_mut(items, count as usize) }
    }
}
