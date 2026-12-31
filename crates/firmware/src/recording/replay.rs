// SPDX-License-Identifier: Apache-2.0
//! Reading a recording and replaying it into libraries.
use super::*;
use crate::Firmware;
use std::ffi::{c_char, CStr, CString};
use std::io::Read;
use std::path::Path;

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
    // A failed start has no state, so there is nothing that `stop` may get;
    // one that says why and has a state is stopped as `running` drops.
    let running = (!state.is_null()).then(|| Running {
        table,
        state,
        values: vec![0.0; robot.counts.outputs],
    });
    let Some(running) = running.filter(|_| said.is_empty()) else {
        return Err(ReplayError::Library(format!(
            "{}: {}",
            robot.processor,
            String::from_utf8_lossy(said)
        )));
    };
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
