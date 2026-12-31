// SPDX-License-Identifier: Apache-2.0
//! The session side of a recording: which steps to keep and the size limit.
use crate::host::RecordInputs;
use std::fs::File;
use sweepersim_error::{Context, Error};
use sweepersim_firmware::{c, recording};

pub(crate) struct Tape {
    writer: recording::Writer<File>,
    from: u64,
    to: u64,
    max_bytes: u64,
    /// Record one slot only.
    slot: Option<u8>,
    /// The step being recorded, none outside the range.
    step: Option<u64>,
    closed: bool,
}

impl Tape {
    /// A recording of firmware: one processor for each of `robots`, which is
    /// what its `start` is given.
    pub fn open(
        spec: &RecordInputs,
        header: &[(String, String)],
        robots: &[&c::Robot],
    ) -> Result<Self, Error> {
        let fail = |e: std::io::Error| {
            let sentence = format!("recording {}: {e}", spec.path.display());
            Error::io(sentence, e)
        };
        let file = File::create(&spec.path).map_err(fail)?;
        let header: Vec<(&str, String)> = header
            .iter()
            .map(|(key, value)| (key.as_str(), value.clone()))
            .collect();
        // SAFETY: the robots are those of loaded libraries.
        let writer = unsafe { recording::Writer::new(file, &header, robots) }.map_err(fail)?;
        Ok(Self {
            writer,
            from: spec.from_ms,
            to: spec.to_ms.unwrap_or(u64::MAX),
            max_bytes: spec.max_bytes,
            slot: spec.slot,
            step: None,
            closed: false,
        })
    }

    /// Call before the libraries of step `step`. The size limit ends the
    /// recording between steps, never inside one.
    pub fn begin(&mut self, step: u64) -> Result<(), Error> {
        self.step = None;
        if self.closed || step < self.from {
            return Ok(());
        }
        let full = self.writer.written() >= self.max_bytes;
        if step >= self.to || full {
            self.closed = true;
            return self
                .writer
                .finish(full && step < self.to)
                .context("recording");
        }
        self.step = Some(step);
        Ok(())
    }

    /// The step to record for this processor, if any.
    fn kept(&self, slot: u8) -> Option<u64> {
        self.step
            .filter(|_| self.slot.is_none_or(|only| only == slot))
    }

    /// A processor's flash at the start, kept whatever the range.
    pub fn storage(&mut self, slot: u8, bytes: &[u8]) -> Result<(), Error> {
        self.writer.storage(slot.into(), bytes).context("recording")
    }

    /// What a step is about to be given.
    ///
    /// # Safety
    /// As [`recording::Writer::input`].
    pub unsafe fn input(
        &mut self,
        slot: u8,
        input: &c::StepInput,
        send: *const c::Send,
    ) -> Result<(), Error> {
        let Some(step) = self.kept(slot) else {
            return Ok(());
        };
        // SAFETY: what the writer needs is what this function's caller promised.
        unsafe { self.writer.input(step, slot.into(), input, send) }.context("recording")
    }

    /// What a step answered.
    ///
    /// # Safety
    /// As [`recording::Writer::output`].
    pub unsafe fn output(
        &mut self,
        slot: u8,
        output: &c::StepOutput,
        code: i32,
        error: &[u8; c::ERROR_BYTES],
    ) -> Result<(), Error> {
        if self.kept(slot).is_none() {
            return Ok(());
        }
        // SAFETY: what the writer needs is what this function's caller promised.
        unsafe { self.writer.output(slot.into(), output, code, error) }.context("recording")
    }
}

impl Drop for Tape {
    fn drop(&mut self) {
        if !self.closed {
            let _ = self.writer.finish(false);
        }
    }
}
