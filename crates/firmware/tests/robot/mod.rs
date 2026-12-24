// SPDX-License-Identifier: Apache-2.0
//! A robot of made-up numbers that calls a library the way the simulator does,
//! through the C types alone.
#![allow(dead_code)] // each test uses its own part

use std::ffi::{c_char, c_void, CString};
use sweepersim_firmware::c;
use sweepersim_firmware::recording::Writer;

/// What one processor of the robot has. Every port takes `ROOM` bytes a step.
#[derive(Clone, Copy)]
pub struct Has {
    pub processor: &'static str,
    pub inputs: &'static [&'static str],
    pub outputs: &'static [&'static str],
    pub ports: &'static [&'static str],
}

pub const ROOM: usize = 8;
/// Every input reads value * SCALE + OFFSET in its unit.
pub const SCALE: f64 = 0.5;
pub const OFFSET: f64 = 1.0;

pub struct Running<'a> {
    table: &'a c::Firmware,
    /// What start was given.
    pub robot: &'a c::Robot,
    state: *mut c_void,
    /// What the next step is given.
    pub values: Vec<f64>,
    pub rays: Vec<c::Ray>,
    pub changes: Vec<c::Change>,
    pub received: Vec<Vec<u8>>,
    /// What the firmware set and, in the last step, sent.
    pub outputs: Vec<f64>,
    pub sent: Vec<Vec<u8>>,
    pub storage: &'static mut [u8],
}

fn text(s: &str) -> *const c_char {
    Box::leak(CString::new(s).unwrap().into_boxed_c_str()).as_ptr()
}

fn list<T>(items: impl Iterator<Item = T>) -> &'static mut [T] {
    Vec::leak(items.collect())
}

fn signals(names: &[&str]) -> *const *const c::Signal {
    list(names.iter().enumerate().map(|(index, name)| {
        &*Box::leak(Box::new(c::Signal {
            size: size_of::<c::Signal>() as u32,
            flags: 0,
            name: text(name),
            unit: text("V"),
            min: -1.0,
            max: 1.0,
            scale: SCALE,
            offset: OFFSET,
            // Only the first of a list has a place.
            pose: if index == 0 { [1.0; 6] } else { [f64::NAN; 6] },
        })) as *const c::Signal
    }))
    .as_ptr()
}

fn sentence(error: &[u8]) -> String {
    let end = error
        .iter()
        .position(|byte| *byte == 0)
        .expect("the sentence has its closing zero");
    String::from_utf8(error[..end].to_vec()).expect("the sentence is UTF-8")
}

impl<'a> Running<'a> {
    /// Calls start. `Err` holds the sentence of a refusal.
    pub fn start(table: &'a c::Firmware, has: Has) -> Result<Self, String> {
        // Leaked: a test ends soon, and the robot must outlive the library's state.
        let storage_bytes = 16;
        let storage = list(std::iter::repeat_n(0u8, storage_bytes));
        let figures = list(
            [c::Figure {
                name: text("wheel.track"),
                unit: text("m"),
                value: 0.239,
            }]
            .into_iter(),
        );
        let robot = Box::leak(Box::new(c::Robot {
            size: size_of::<c::Robot>() as u32,
            storage_bytes: storage_bytes as u32,
            name: text("Test robot"),
            board: text("test_board"),
            processor: text(has.processor),
            step_ns: 1_000_000,
            seed: 7,
            figure_count: figures.len() as u32,
            input_count: has.inputs.len() as u32,
            output_count: has.outputs.len() as u32,
            port_count: has.ports.len() as u32,
            figures: figures.as_ptr(),
            inputs: signals(has.inputs),
            outputs: signals(has.outputs),
            ports: list(has.ports.iter().map(|port| text(port))).as_ptr(),
            storage: storage.as_mut_ptr(),
        }));
        let mut error = [0; c::ERROR_BYTES];
        // SAFETY: the robot is complete and stays for the rest of the process.
        let state = unsafe { table.start.unwrap()(robot, &mut error) };
        // No state, or any sentence, refuses; a state is stopped even then.
        let said = sentence(&error);
        if state.is_null() || !said.is_empty() {
            if !state.is_null() {
                // SAFETY: the state is from start, and this is its only use.
                unsafe { table.stop.unwrap()(state) }
            }
            return Err(said);
        }
        Ok(Self {
            robot,
            table,
            state,
            values: vec![0.0; has.inputs.len()],
            rays: Vec::new(),
            changes: Vec::new(),
            received: vec![Vec::new(); has.ports.len()],
            outputs: vec![0.0; has.outputs.len()],
            sent: vec![Vec::new(); has.ports.len()],
            storage,
        })
    }

    pub fn step(&mut self, time_ns: u64) -> Result<(), String> {
        self.call(time_ns, None)
    }

    /// A step that goes into a recording.
    pub fn record(&mut self, writer: &mut Writer<&mut Vec<u8>>, step: u64) {
        self.call(step * 1_000_000, Some((writer, step))).unwrap();
    }

    fn call(
        &mut self,
        time_ns: u64,
        mut record: Option<(&mut Writer<&mut Vec<u8>>, u64)>,
    ) -> Result<(), String> {
        let received: Vec<_> = self
            .received
            .iter()
            .map(|bytes| c::Received {
                bytes: bytes.as_ptr(),
                count: bytes.len() as u32,
                reserved: 0,
            })
            .collect();
        let mut buffers = vec![[0; ROOM]; self.sent.len()];
        let mut send: Vec<_> = buffers
            .iter_mut()
            .map(|buffer| c::Send {
                bytes: buffer.as_mut_ptr(),
                capacity: ROOM as u32,
                count: 0,
            })
            .collect();
        let input = c::StepInput {
            size: size_of::<c::StepInput>() as u32,
            ray_count: self.rays.len() as u32,
            change_count: self.changes.len() as u32,
            reserved: 0,
            time_ns,
            values: self.values.as_ptr(),
            rays: self.rays.as_ptr(),
            changes: self.changes.as_ptr(),
            received: received.as_ptr(),
        };
        let mut output = c::StepOutput {
            size: size_of::<c::StepOutput>() as u32,
            reserved: 0,
            values: self.outputs.as_mut_ptr(),
            send: send.as_mut_ptr(),
        };
        let mut error = [0; c::ERROR_BYTES];
        // SAFETY: the state is from start, and the arrays have the robot's lengths.
        let code = unsafe {
            if let Some((writer, step)) = &mut record {
                writer.input(*step, 0, &input, send.as_ptr()).unwrap();
            }
            let code = self.table.step.unwrap()(self.state, &input, &mut output, &mut error);
            if let Some((writer, _)) = &mut record {
                writer.output(0, &output, code, &error).unwrap();
            }
            code
        };
        for ((sent, buffer), port) in self.sent.iter_mut().zip(&buffers).zip(&send) {
            *sent = buffer[..port.count as usize].to_vec();
        }
        match code {
            0 => Ok(()),
            1 => Err(sentence(&error)),
            other => panic!("step returned {other}"),
        }
    }
}

impl Drop for Running<'_> {
    fn drop(&mut self) {
        // SAFETY: the state is from start and this is the only call of stop.
        unsafe { self.table.stop.unwrap()(self.state) }
    }
}
