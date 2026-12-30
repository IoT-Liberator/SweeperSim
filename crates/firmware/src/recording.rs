// SPDX-License-Identifier: Apache-2.0
//! Input recordings (`.rec`): what each firmware library was given and what it
//! answered, step by step. A recording describes itself: it holds the robot's
//! lists as each processor got them, so it replays into any library of this
//! interface version, in the simulator or in a unit test:
//!
//! ```text
//! let recording = Recording::open("run.rec")?;
//! let replay = recording.replay_into::<MyFirmware>("mcu")?;
//! assert_eq!(replay.difference, None);
//! ```
//!
//! The file: `SWEEPREC`, the format version and the length of the text header
//! as 32-bit little-endian integers, the header (`key=value` lines), then
//! records: `1 step` (a new step), `2 processor kind length packed-length
//! packed` (a block), `0 steps truncated` (the end, with the number of `1`
//! records before it). Numbers outside blocks are LEB128. A block is packed as
//! the XOR with the processor's previous block of the same kind, written as
//! runs: how many are zero, how many follow, those bytes.
//!
//! What a block holds, little-endian, with the lengths of the header's lists:
//! - kind 1, the flash at the start: its bytes;
//! - kind 2, what a step was given: `u64` time in ns; an `f64` for each input;
//!   `u32` rays, each `u64` time, `u32` bin, `u32` scanner, `f64` metres,
//!   `f64` angle; `u32` changes, each `u64` time, `u32` input, `f64` value;
//!   for each port `u32` length, the bytes received, `u32` room to send;
//! - kind 3, what it answered: `i32` result; an `f64` for each output; for each
//!   port `u32` length and the bytes sent; `u32` length and the error sentence.

use crate::{c, Firmware};
use std::ffi::{c_char, CStr, CString};
use std::fmt::Write as _;
use std::io::{self, Read, Write};
use std::path::Path;

/// The first eight bytes of a recording.
pub const MAGIC: &[u8; 8] = b"SWEEPREC";
/// The format's version.
pub const VERSION: u32 = 1;

/// Kinds of block: a processor's flash at the start, what a step was given and
/// what it answered.
const STORAGE: u8 = 1;
const INPUT: u8 = 2;
const OUTPUT: u8 = 3;
/// Longest block and header.
const LONGEST: u64 = 4 << 20;
/// A block names its processor in one byte.
const PROCESSORS: usize = 256;

fn bad(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, what)
}

/// The lengths one processor's blocks have, from what `start` was given.
#[derive(Clone, Copy)]
struct Counts {
    inputs: usize,
    outputs: usize,
    ports: usize,
}

/// Writes a recording: the header, then each step's inputs and outputs.
pub struct Writer<W: Write> {
    out: W,
    counts: Vec<Counts>,
    previous: Vec<[Vec<u8>; 3]>,
    block: Vec<u8>,
    step: Option<u64>,
    steps: u64,
    written: u64,
}

impl<W: Write> Writer<W> {
    /// Starts a recording of one processor for each of `robots`, which is what
    /// `start` of that processor is given. `header` says what else identifies
    /// the run.
    ///
    /// # Safety
    /// What each robot points to is valid, as during `start`.
    pub unsafe fn new(
        mut out: W,
        header: &[(&str, String)],
        robots: &[&c::Robot],
    ) -> io::Result<Self> {
        let signal = "name\tunit\tflags\tmin\tmax\tscale\toffset\tx\ty\tz\troll\tpitch\tyaw";
        let mut text = format!(
            "format=crates/firmware/src/recording.rs\n\
             columns.figure=name\tunit\tvalue\n\
             columns.input={signal}\n\
             columns.output={signal}\n"
        );
        for (key, value) in header {
            let _ = writeln!(text, "{key}={}", value.replace(['\n', '\r'], " "));
        }
        let mut counts = Vec::new();
        for (processor, robot) in robots.iter().enumerate() {
            // SAFETY: each robot is what this function's caller promised.
            unsafe { describe(&mut text, processor, robot) };
            counts.push(Counts {
                inputs: robot.input_count as usize,
                outputs: robot.output_count as usize,
                ports: robot.port_count as usize,
            });
        }
        let mut start = MAGIC.to_vec();
        start.extend_from_slice(&VERSION.to_le_bytes());
        start.extend_from_slice(&(text.len() as u32).to_le_bytes());
        start.extend_from_slice(text.as_bytes());
        out.write_all(&start)?;
        Ok(Self {
            out,
            previous: counts.iter().map(|_| Default::default()).collect(),
            counts,
            block: Vec::new(),
            step: None,
            steps: 0,
            written: start.len() as u64,
        })
    }

    /// The bytes written so far.
    pub fn written(&self) -> u64 {
        self.written
    }

    /// A processor's flash as it was at the start, before the first step.
    pub fn storage(&mut self, processor: usize, bytes: &[u8]) -> io::Result<()> {
        self.block.clear();
        self.block.extend_from_slice(bytes);
        self.put(processor, STORAGE)
    }

    /// What a step is about to be given. `send` is the step's array of ports.
    ///
    /// # Safety
    /// The arrays of `input` and `send` have the lengths that the processor's
    /// robot and `input` give.
    pub unsafe fn input(
        &mut self,
        step: u64,
        processor: usize,
        input: &c::StepInput,
        send: *const c::Send,
    ) -> io::Result<()> {
        self.begin(step)?;
        let counts = self.counts[processor];
        let block = &mut self.block;
        block.clear();
        // SAFETY: the arrays have the robot's lengths and `input`'s counts, by the
        // caller's promise, as have the received bytes.
        unsafe {
            block.extend_from_slice(&input.time_ns.to_le_bytes());
            for value in list(input.values, counts.inputs) {
                block.extend_from_slice(&value.to_le_bytes());
            }
            block.extend_from_slice(&input.ray_count.to_le_bytes());
            for ray in list(input.rays, input.ray_count as usize) {
                block.extend_from_slice(&ray.time_ns.to_le_bytes());
                block.extend_from_slice(&ray.bin.to_le_bytes());
                block.extend_from_slice(&ray.scanner.to_le_bytes());
                block.extend_from_slice(&ray.metres.to_le_bytes());
                block.extend_from_slice(&ray.angle.to_le_bytes());
            }
            block.extend_from_slice(&input.change_count.to_le_bytes());
            for change in list(input.changes, input.change_count as usize) {
                block.extend_from_slice(&change.time_ns.to_le_bytes());
                block.extend_from_slice(&change.input.to_le_bytes());
                block.extend_from_slice(&change.value.to_le_bytes());
            }
            for (received, send) in list(input.received, counts.ports)
                .iter()
                .zip(list(send, counts.ports))
            {
                put_bytes(block, list(received.bytes, received.count as usize));
                block.extend_from_slice(&send.capacity.to_le_bytes());
            }
        }
        self.put(processor, INPUT)
    }

    /// What the step answered: `code`, the sentence in `error` and its outputs.
    ///
    /// # Safety
    /// The arrays of `output` have the lengths that the processor's robot
    /// gives, and each port's `count` is within its capacity.
    pub unsafe fn output(
        &mut self,
        processor: usize,
        output: &c::StepOutput,
        code: i32,
        error: &[u8; c::ERROR_BYTES],
    ) -> io::Result<()> {
        let counts = self.counts[processor];
        self.block.clear();
        // SAFETY: what `answer` needs is what this function's caller promised.
        unsafe { answer(&mut self.block, counts, output, code, error) };
        self.put(processor, OUTPUT)
    }

    /// Ends the recording; `truncated` says that a size limit cut it short.
    pub fn finish(&mut self, truncated: bool) -> io::Result<()> {
        let mut end = vec![0];
        put_number(&mut end, self.steps);
        end.push(truncated.into());
        self.out.write_all(&end)?;
        self.out.flush()
    }

    fn begin(&mut self, step: u64) -> io::Result<()> {
        if self.step != Some(step) {
            self.step = Some(step);
            self.steps += 1;
            let mut marker = vec![1];
            put_number(&mut marker, step);
            self.write(&marker)?;
        }
        Ok(())
    }

    fn write(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.written += bytes.len() as u64;
        self.out.write_all(bytes)
    }

    fn put(&mut self, processor: usize, kind: u8) -> io::Result<()> {
        let previous = &mut self.previous[processor][usize::from(kind - 1)];
        previous.resize(self.block.len(), 0);
        for (previous, byte) in previous.iter_mut().zip(&self.block) {
            *previous ^= byte;
        }
        let mut packed = Vec::new();
        let mut at = 0;
        while at < previous.len() {
            let zeros = previous[at..].iter().take_while(|b| **b == 0).count();
            at += zeros;
            // A run of different bytes ends at two equal ones in a row.
            let mut end = at;
            while end < previous.len()
                && !(previous[end] == 0 && previous.get(end + 1).is_none_or(|b| *b == 0))
            {
                end += 1;
            }
            put_number(&mut packed, zeros as u64);
            put_number(&mut packed, (end - at) as u64);
            packed.extend_from_slice(&previous[at..end]);
            at = end;
        }
        previous.copy_from_slice(&self.block);
        let mut head = vec![2, processor as u8, kind];
        put_number(&mut head, self.block.len() as u64);
        put_number(&mut head, packed.len() as u64);
        self.write(&head)?;
        self.write(&packed)
    }
}

/// The bytes of an output block: the same when recording and when replaying.
///
/// # Safety
/// As [`Writer::output`].
unsafe fn answer(
    block: &mut Vec<u8>,
    counts: Counts,
    output: &c::StepOutput,
    code: i32,
    error: &[u8],
) {
    block.extend_from_slice(&code.to_le_bytes());
    // SAFETY: the caller's promise: the robot's lengths, and each port's bytes
    // within its capacity.
    unsafe {
        for value in list(output.values, counts.outputs) {
            block.extend_from_slice(&value.to_le_bytes());
        }
        for send in list(output.send, counts.ports) {
            put_bytes(
                block,
                list(send.bytes, send.count.min(send.capacity) as usize),
            );
        }
    }
    put_bytes(block, error.split(|b| *b == 0).next().unwrap_or_default());
}

/// # Safety
/// `items` points to `count` items, or `count` is 0.
unsafe fn list<'a, T>(items: *const T, count: usize) -> &'a [T] {
    if count == 0 {
        &[]
    } else {
        // SAFETY: not empty, so `count` items by the caller's promise.
        unsafe { std::slice::from_raw_parts(items, count) }
    }
}

fn put_number(out: &mut Vec<u8>, mut value: u64) {
    loop {
        let byte = (value & 0x7f) as u8;
        value >>= 7;
        out.push(byte | if value == 0 { 0 } else { 0x80 });
        if value == 0 {
            return;
        }
    }
}

fn put_bytes(block: &mut Vec<u8>, bytes: &[u8]) {
    block.extend_from_slice(&(bytes.len() as u32).to_le_bytes());
    block.extend_from_slice(bytes);
}

/// The header lines of one processor. Fields are separated by tabs.
///
/// # Safety
/// What the robot points to is valid.
unsafe fn describe(text: &mut String, processor: usize, robot: &c::Robot) {
    let string = |s: *const c_char| {
        // SAFETY: `describe`'s caller promises the robot's strings.
        unsafe { CStr::from_ptr(s) }
            .to_string_lossy()
            .replace(['\t', '\n', '\r'], " ")
    };
    let mut line = |key: &str, value: String| {
        let _ = writeln!(text, "{processor}.{key}={value}");
    };
    line("processor", string(robot.processor));
    line("robot", string(robot.name));
    line("board", string(robot.board));
    line("step_ns", robot.step_ns.to_string());
    line("seed", robot.seed.to_string());
    line("storage_bytes", robot.storage_bytes.to_string());
    // SAFETY: the lists have the robot's counts, and their entries are valid, by
    // the caller's promise.
    unsafe {
        for figure in list(robot.figures, robot.figure_count as usize) {
            line(
                "figure",
                format!(
                    "{}\t{}\t{:?}",
                    string(figure.name),
                    string(figure.unit),
                    figure.value
                ),
            );
        }
        for (key, signals, count) in [
            ("input", robot.inputs, robot.input_count),
            ("output", robot.outputs, robot.output_count),
        ] {
            for &signal in list(signals, count as usize) {
                let s = &*signal;
                let numbers = [s.min, s.max, s.scale, s.offset].into_iter().chain(s.pose);
                let numbers: Vec<String> = numbers.map(|n| format!("{n:?}")).collect();
                line(
                    key,
                    format!(
                        "{}\t{}\t{}\t{}",
                        string(s.name),
                        string(s.unit),
                        s.flags,
                        numbers.join("\t")
                    ),
                );
            }
        }
        for &port in list(robot.ports, robot.port_count as usize) {
            line("port", string(port));
        }
    }
}

/// The robot of one processor, rebuilt from the header.
struct Robot {
    robot: c::Robot,
    counts: Counts,
    processor: String,
    // What `robot` points to.
    _strings: Vec<CString>,
    _figures: Vec<c::Figure>,
    signals: Vec<Box<c::Signal>>,
    _inputs: Vec<*const c::Signal>,
    _outputs: Vec<*const c::Signal>,
    ports: Vec<*const c_char>,
    storage: Box<[u8]>,
}

impl Robot {
    fn read(header: &[(String, String)], processor: usize) -> Option<io::Result<Self>> {
        let prefix = format!("{processor}.");
        let lines = || {
            header
                .iter()
                .filter_map(|(k, v)| Some((k.strip_prefix(&prefix)?, v.as_str())))
        };
        let one = |key: &str| lines().find(|l| l.0 == key).map(|l| l.1);
        let name = one("processor")?;
        Some(Self::build(name, &lines().collect::<Vec<_>>()).ok_or_else(|| bad("a damaged header")))
    }

    fn build(processor: &str, lines: &[(&str, &str)]) -> Option<Self> {
        let mut strings = Vec::new();
        let mut keep = |text: &str| -> Option<*const c_char> {
            strings.push(CString::new(text).ok()?);
            Some(strings.last()?.as_ptr())
        };
        let one = |key: &str| lines.iter().find(|l| l.0 == key).map(|l| l.1);
        let all = |key: &'static str| lines.iter().filter(move |l| l.0 == key).map(|l| l.1);
        let mut figures = Vec::new();
        for line in all("figure") {
            let mut fields = line.split('\t');
            let (name, unit) = (keep(fields.next()?)?, keep(fields.next()?)?);
            figures.push(c::Figure {
                name,
                unit,
                value: fields.next()?.parse().ok()?,
            });
        }
        let mut signals = Vec::new();
        let mut signal = |line: &str, keep: &mut dyn FnMut(&str) -> Option<*const c_char>| {
            let mut fields = line.split('\t');
            let (name, unit) = (keep(fields.next()?)?, keep(fields.next()?)?);
            let flags = fields.next()?.parse().ok()?;
            let n = fields
                .map(|f| f.parse().ok())
                .collect::<Option<Vec<f64>>>()?;
            signals.push(Box::new(c::Signal {
                size: size_of::<c::Signal>() as u32,
                flags,
                name,
                unit,
                min: *n.first()?,
                max: *n.get(1)?,
                scale: *n.get(2)?,
                offset: *n.get(3)?,
                pose: n.get(4..10)?.try_into().ok()?,
            }));
            Some(&**signals.last()? as *const c::Signal)
        };
        let inputs = all("input")
            .map(|l| signal(l, &mut keep))
            .collect::<Option<Vec<_>>>()?;
        let outputs = all("output")
            .map(|l| signal(l, &mut keep))
            .collect::<Option<Vec<_>>>()?;
        let ports = all("port").map(&mut keep).collect::<Option<Vec<_>>>()?;
        let storage_bytes: u32 = one("storage_bytes")?
            .parse()
            .ok()
            .filter(|n| u64::from(*n) <= LONGEST)?;
        let robot = c::Robot {
            size: size_of::<c::Robot>() as u32,
            storage_bytes,
            name: keep(one("robot")?)?,
            board: keep(one("board")?)?,
            processor: keep(processor)?,
            step_ns: one("step_ns")?.parse().ok()?,
            seed: one("seed")?.parse().ok()?,
            figure_count: figures.len() as u32,
            input_count: inputs.len() as u32,
            output_count: outputs.len() as u32,
            port_count: ports.len() as u32,
            figures: figures.as_ptr(),
            inputs: inputs.as_ptr(),
            outputs: outputs.as_ptr(),
            ports: ports.as_ptr(),
            storage: std::ptr::null_mut(),
        };
        Some(Self {
            robot,
            counts: Counts {
                inputs: inputs.len(),
                outputs: outputs.len(),
                ports: ports.len(),
            },
            processor: processor.into(),
            _strings: strings,
            _figures: figures,
            signals,
            _inputs: inputs,
            _outputs: outputs,
            ports,
            storage: Box::default(),
        })
    }

    /// The processor's flash, made when a library is about to get it.
    fn storage(&mut self) -> &mut [u8] {
        if self.storage.len() != self.robot.storage_bytes as usize {
            self.storage = vec![0; self.robot.storage_bytes as usize].into_boxed_slice();
            self.robot.storage = self.storage.as_mut_ptr();
        }
        &mut self.storage
    }

    fn output_name(&self, index: usize) -> String {
        self.text(self.signals[self.counts.inputs + index].name)
    }

    fn port_name(&self, index: usize) -> String {
        format!("port {}", self.text(self.ports[index]))
    }

    /// One of the names of `signals` and `ports`.
    fn text(&self, name: *const c_char) -> String {
        // SAFETY: every name there points into `_strings`, which lives with `self`.
        unsafe { CStr::from_ptr(name) }
            .to_string_lossy()
            .into_owned()
    }
}

/// The first answer that is not what was recorded.
#[derive(Clone, Debug, PartialEq)]
pub struct Difference {
    pub step: u64,
    pub processor: String,
    /// An output's name, `port NAME`, or `result`.
    pub what: String,
    pub recorded: String,
    pub replayed: String,
    /// The step the recording starts at. Above 0 the libraries started fresh in
    /// the middle of the run, so firmware that keeps state differs.
    pub from_step: u64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Replay {
    /// Steps fed to the libraries.
    pub steps: u64,
    /// Answers compared.
    pub compared: u64,
    pub difference: Option<Difference>,
    /// A size limit ended the recording before the run did.
    pub truncated: bool,
}

/// Why a replay could not be done.
#[derive(Debug)]
pub enum ReplayError {
    /// The recording could not be read, or a part of it is not what it should be.
    Read(io::Error),
    /// The recording is cut off or does not add up.
    Damaged(String),
    /// It cannot be played into these libraries: a processor or a function is
    /// missing, or a start was refused.
    Library(String),
}

impl std::fmt::Display for ReplayError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Read(e) => write!(f, "the recording: {e}"),
            Self::Damaged(sentence) | Self::Library(sentence) => f.write_str(sentence),
        }
    }
}

impl std::error::Error for ReplayError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Read(e) => Some(e),
            _ => None,
        }
    }
}

impl From<io::Error> for ReplayError {
    fn from(e: io::Error) -> Self {
        Self::Read(e)
    }
}

/// A recording being read.
pub struct Recording<R: Read> {
    input: R,
    header: Vec<(String, String)>,
    robots: Vec<Robot>,
}

impl Recording<io::BufReader<std::fs::File>> {
    pub fn open(path: impl AsRef<Path>) -> io::Result<Self> {
        Self::read(io::BufReader::new(std::fs::File::open(path)?))
    }
}

/// One library while it is replayed into.
struct Running<'a> {
    table: &'a c::Firmware,
    state: *mut std::ffi::c_void,
    values: Vec<f64>,
}

impl Drop for Running<'_> {
    fn drop(&mut self) {
        if let Some(stop) = self.table.stop {
            // SAFETY: the state is from start, and this is its only stop.
            unsafe { stop(self.state) };
        }
    }
}

impl<R: Read> Recording<R> {
    /// Reads the header.
    pub fn read(mut input: R) -> io::Result<Self> {
        let mut start = [0; 16];
        input.read_exact(&mut start)?;
        if &start[..8] != MAGIC {
            return Err(bad("not an input recording"));
        }
        if start[8..12] != VERSION.to_le_bytes() {
            return Err(bad("a recording of another format version"));
        }
        let length = u32::from_le_bytes([start[12], start[13], start[14], start[15]]);
        if u64::from(length) > LONGEST {
            return Err(bad("header too long"));
        }
        let text = exactly(&mut input, length.into(), "the header is cut off")?;
        let header: Vec<(String, String)> = String::from_utf8(text)
            .map_err(|_| bad("header is not text"))?
            .lines()
            .filter_map(|l| l.split_once('=').map(|(k, v)| (k.into(), v.into())))
            .collect();
        let robots: Vec<Robot> = (0..=PROCESSORS)
            .map_while(|processor| Robot::read(&header, processor))
            .collect::<io::Result<_>>()?;
        if robots.len() > PROCESSORS {
            return Err(bad("a damaged header"));
        }
        Ok(Self {
            input,
            header,
            robots,
        })
    }

    /// Every line of the header.
    pub fn header(&self) -> &[(String, String)] {
        &self.header
    }

    pub fn get(&self, key: &str) -> Option<&str> {
        self.header
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// The recorded processors, in the order [`replay`](Self::replay) takes
    /// their libraries.
    pub fn processors(&self) -> Vec<&str> {
        self.robots.iter().map(|r| r.processor.as_str()).collect()
    }

    /// Replays one processor's steps into a firmware of this program.
    pub fn replay_into<F: Firmware>(self, processor: &str) -> Result<Replay, ReplayError> {
        let table = crate::table::<F>(c"replayed", None, c"");
        let processors = self.processors();
        if !processors.contains(&processor) {
            return Err(ReplayError::Library(format!(
                "the recording has no processor {processor}"
            )));
        }
        let tables: Vec<_> = processors
            .iter()
            .map(|&p| (p == processor).then_some(&table))
            .collect();
        // SAFETY: `table` is this program's own, made from `F`.
        unsafe { self.replay(&tables) }
    }

    /// Gives each library what was recorded for its processor, in the recorded
    /// order, and finds the first answer that differs. The world does not react
    /// to what a changed library drives. `Err`: the replay could not be done,
    /// also because the file is damaged or has no end.
    ///
    /// # Safety
    /// Each table holds the functions of a firmware library of this interface,
    /// as `sweepersim_firmware` gives them, and its library stays loaded for
    /// the whole call.
    pub unsafe fn replay(
        mut self,
        libraries: &[Option<&c::Firmware>],
    ) -> Result<Replay, ReplayError> {
        let mut replay = Replay {
            steps: 0,
            compared: 0,
            difference: None,
            truncated: false,
        };
        let mut steps_seen = 0u64;
        let from_step = self
            .get("from_step")
            .and_then(|s| s.parse().ok())
            .unwrap_or(0);
        let mut running: Vec<Option<Running>> = self.robots.iter().map(|_| None).collect();
        let mut previous: Vec<[Vec<u8>; 3]> =
            self.robots.iter().map(|_| Default::default()).collect();
        let mut answered: Vec<Vec<u8>> = vec![Vec::new(); self.robots.len()];
        let (mut step, mut last) = (0, None);
        loop {
            match self.byte()? {
                None => {
                    return Err(ReplayError::Damaged(format!(
                        "the recording is cut off: it has no end after {steps_seen} steps"
                    )))
                }
                Some(0) => {
                    let steps = self.number()?;
                    let truncated = self.byte()?;
                    if steps != steps_seen
                        || !matches!(truncated, Some(0 | 1))
                        || self.byte()?.is_some()
                    {
                        return Err(ReplayError::Damaged(format!(
                            "the recording is damaged: it ends after {steps} steps and holds {steps_seen}"
                        )));
                    }
                    replay.truncated = truncated == Some(1);
                    return Ok(replay);
                }
                Some(1) => {
                    step = self.number()?;
                    steps_seen += 1;
                }
                Some(2) => {
                    let (index, kind) = self.block(&mut previous)?;
                    let Some(Some(table)) = libraries.get(index) else {
                        continue;
                    };
                    let block = &previous[index][usize::from(kind - 1)];
                    let robot = &mut self.robots[index];
                    match kind {
                        STORAGE => {
                            let storage = robot.storage();
                            let used = block.len().min(storage.len());
                            storage[..used].copy_from_slice(&block[..used]);
                        }
                        INPUT => {
                            if last != Some(step) {
                                last = Some(step);
                                replay.steps += 1;
                            }
                            if running[index].is_none() {
                                robot.storage();
                                running[index] = Some(start(table, robot)?);
                            }
                            let library = running[index]
                                .as_mut()
                                .ok_or_else(|| ReplayError::Library("not started".into()))?;
                            answered[index] =
                                step_with(library, robot, block).ok_or_else(|| {
                                    ReplayError::Damaged(format!(
                                        "the recording: a damaged step {step}"
                                    ))
                                })?;
                        }
                        _ => {
                            replay.compared += 1;
                            if let Some((what, recorded, replayed)) =
                                differ(robot, block, &answered[index])
                            {
                                let processor = robot.processor.clone();
                                replay.difference = Some(Difference {
                                    step,
                                    processor,
                                    what,
                                    recorded,
                                    replayed,
                                    from_step,
                                });
                                return Ok(replay);
                            }
                        }
                    }
                }
                Some(_) => {
                    return Err(ReplayError::Damaged(
                        "the recording: an unknown record".into(),
                    ))
                }
            }
        }
    }

    fn byte(&mut self) -> io::Result<Option<u8>> {
        let mut byte = [0];
        Ok((self.input.read(&mut byte)? == 1).then_some(byte[0]))
    }

    fn number(&mut self) -> io::Result<u64> {
        number(&mut self.input)
    }

    /// Reads one block into its place among `previous`.
    fn block(&mut self, previous: &mut [[Vec<u8>; 3]]) -> io::Result<(usize, u8)> {
        let processor = usize::from(self.byte()?.ok_or_else(|| bad("cut off"))?);
        let kind = self.byte()?.ok_or_else(|| bad("cut off"))?;
        let (length, packed) = (self.number()?, self.number()?);
        if processor >= previous.len()
            || !(STORAGE..=OUTPUT).contains(&kind)
            || length > LONGEST
            || packed > 2 * LONGEST
        {
            return Err(bad("a damaged block"));
        }
        let bytes = exactly(&mut self.input, packed, "a block is cut off")?;
        let mut bytes = bytes.as_slice();
        let block = &mut previous[processor][usize::from(kind - 1)];
        block.resize(length as usize, 0);
        let mut at = 0usize;
        while at < block.len() {
            at = at.saturating_add(number(&mut bytes)? as usize);
            let count = number(&mut bytes)? as usize;
            let end = at.saturating_add(count);
            let changed = block
                .get_mut(at..end)
                .ok_or_else(|| bad("a damaged block"))?;
            for byte in changed {
                let mut next = [0];
                bytes.read_exact(&mut next)?;
                *byte ^= next[0];
            }
            at = end;
        }
        Ok((processor, kind))
    }
}

/// The next `length` bytes. They are taken as they come, so that a length the
/// file does not bear out asks for no more memory than the file holds.
fn exactly(input: &mut impl Read, length: u64, short: &'static str) -> io::Result<Vec<u8>> {
    let mut bytes = Vec::new();
    input.take(length).read_to_end(&mut bytes)?;
    if bytes.len() as u64 != length {
        return Err(bad(short));
    }
    Ok(bytes)
}

fn number(input: &mut impl Read) -> io::Result<u64> {
    let mut value = 0;
    for shift in (0..64).step_by(7) {
        let mut byte = [0];
        input.read_exact(&mut byte)?;
        value |= u64::from(byte[0] & 0x7f) << shift;
        if byte[0] < 0x80 {
            return Ok(value);
        }
    }
    Err(bad("a number too long"))
}

fn start<'a>(table: &'a c::Firmware, robot: &Robot) -> Result<Running<'a>, ReplayError> {
    let begin = table
        .start
        .filter(|_| table.step.is_some() && table.stop.is_some())
        .ok_or_else(|| ReplayError::Library("a library lacks a function".into()))?;
    let mut error = [0; c::ERROR_BYTES];
    // SAFETY: the robot and what it points to outlive the replay.
    let state = unsafe { begin(&robot.robot, &mut error) };
    let said = error.split(|b| *b == 0).next().unwrap_or_default();
    let running = Running {
        table,
        state,
        values: vec![0.0; robot.counts.outputs],
    };
    if state.is_null() || !said.is_empty() {
        if state.is_null() {
            // A failed start has no state, so `stop` must not be called.
            std::mem::forget(running);
        }
        return Err(ReplayError::Library(format!(
            "{}: {}",
            robot.processor,
            String::from_utf8_lossy(said)
        )));
    }
    Ok(running)
}

/// Takes `N` bytes from the front of a block.
fn take<const N: usize>(block: &mut &[u8]) -> Option<[u8; N]> {
    let (head, rest) = block.split_first_chunk::<N>()?;
    *block = rest;
    Some(*head)
}

/// Calls one step with what an input block holds; returns its answer as an
/// output block.
fn step_with(library: &mut Running, robot: &Robot, mut block: &[u8]) -> Option<Vec<u8>> {
    let block = &mut block;
    let time_ns = u64::from_le_bytes(take(block)?);
    let values = (0..robot.counts.inputs)
        .map(|_| take(block).map(f64::from_le_bytes))
        .collect::<Option<Vec<_>>>()?;
    let rays = (0..u32::from_le_bytes(take(block)?))
        .map(|_| {
            Some(c::Ray {
                time_ns: u64::from_le_bytes(take(block)?),
                bin: u32::from_le_bytes(take(block)?),
                scanner: u32::from_le_bytes(take(block)?),
                metres: f64::from_le_bytes(take(block)?),
                angle: f64::from_le_bytes(take(block)?),
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let changes = (0..u32::from_le_bytes(take(block)?))
        .map(|_| {
            Some(c::Change {
                time_ns: u64::from_le_bytes(take(block)?),
                input: u32::from_le_bytes(take(block)?),
                reserved: 0,
                value: f64::from_le_bytes(take(block)?),
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let (mut received, mut buffers) = (Vec::new(), Vec::new());
    // What all ports of one step may send together.
    let mut room = LONGEST;
    for _ in 0..robot.counts.ports {
        let count = u32::from_le_bytes(take(block)?) as usize;
        let (bytes, rest) = block.split_at_checked(count)?;
        *block = rest;
        received.push(c::Received {
            bytes: bytes.as_ptr(),
            count: count as u32,
            reserved: 0,
        });
        let capacity = u32::from_le_bytes(take(block)?);
        room = room.checked_sub(capacity.into())?;
        buffers.push(vec![0u8; capacity as usize]);
    }
    let mut send: Vec<_> = buffers
        .iter_mut()
        .map(|b| c::Send {
            bytes: b.as_mut_ptr(),
            capacity: b.len() as u32,
            count: 0,
        })
        .collect();
    let input = c::StepInput {
        size: size_of::<c::StepInput>() as u32,
        ray_count: rays.len() as u32,
        change_count: changes.len() as u32,
        reserved: 0,
        time_ns,
        values: values.as_ptr(),
        rays: rays.as_ptr(),
        changes: changes.as_ptr(),
        received: received.as_ptr(),
    };
    let mut output = c::StepOutput {
        size: size_of::<c::StepOutput>() as u32,
        reserved: 0,
        values: library.values.as_mut_ptr(),
        send: send.as_mut_ptr(),
    };
    let mut error = [0; c::ERROR_BYTES];
    // SAFETY: the arrays have the lengths the library was told at start.
    let code = unsafe { library.table.step?(library.state, &input, &mut output, &mut error) };
    let mut answered = Vec::new();
    // SAFETY: the same arrays.
    unsafe { answer(&mut answered, robot.counts, &output, code, &error) };
    Some(answered)
}

/// What differs first between two output blocks: its name and both values.
fn differ(robot: &Robot, recorded: &[u8], replayed: &[u8]) -> Option<(String, String, String)> {
    if recorded == replayed {
        return None;
    }
    let parts = |mut block: &[u8]| -> Option<Vec<(String, String)>> {
        let block = &mut block;
        let mut parts = vec![(
            "result".to_string(),
            i32::from_le_bytes(take(block)?).to_string(),
        )];
        for i in 0..robot.counts.outputs {
            parts.push((
                robot.output_name(i),
                format!("{:?}", f64::from_le_bytes(take(block)?)),
            ));
        }
        for i in 0..=robot.counts.ports {
            let count = u32::from_le_bytes(take(block)?) as usize;
            let (bytes, rest) = block.split_at_checked(count)?;
            *block = rest;
            let part = if i < robot.counts.ports {
                (robot.port_name(i), format!("{bytes:02x?}"))
            } else {
                ("result".into(), String::from_utf8_lossy(bytes).into_owned())
            };
            parts.push(part);
        }
        Some(parts)
    };
    let (before, after) = (
        parts(recorded).unwrap_or_default(),
        parts(replayed).unwrap_or_default(),
    );
    let found = before.into_iter().zip(after).find(|(a, b)| a != b);
    Some(found.map_or_else(
        || ("result".into(), "a damaged block".into(), String::new()),
        |((what, recorded), (_, replayed))| (what, recorded, replayed),
    ))
}
