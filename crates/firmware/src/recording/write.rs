// SPDX-License-Identifier: Apache-2.0
//! Writing a recording: the header, then each step's inputs and outputs.
use super::*;
use std::ffi::{c_char, CStr};
use std::fmt::Write as _;
use std::io::Write;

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
            "format=crates/firmware/src/recording/mod.rs\n\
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
