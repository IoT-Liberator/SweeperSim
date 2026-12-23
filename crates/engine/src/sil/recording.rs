// SPDX-License-Identifier: Apache-2.0
//! The session side of a recording: which steps to keep and the size limit.
use crate::host::RecordInputs;
use crate::sil::codec::Fields;
use sweepersim_firmware::{c, recording};
use sweepersim_sil::tape;
use std::fs::File;

/// The two formats: of the software-in-the-loop libraries, and of firmware.
enum Writer {
    Exchanges(tape::Writer<File>),
    Firmware(recording::Writer<File>),
}

impl Writer {
    fn written(&self) -> u64 {
        match self {
            Self::Exchanges(writer) => writer.written,
            Self::Firmware(writer) => writer.written(),
        }
    }

    fn finish(&mut self, truncated: bool) -> std::io::Result<()> {
        match self {
            Self::Exchanges(writer) => writer.finish(truncated),
            Self::Firmware(writer) => writer.finish(truncated),
        }
    }
}

pub(crate) struct Tape {
    writer: Writer,
    from: u64,
    to: u64,
    max_bytes: u64,
    /// Record one slot only.
    slot: Option<u8>,
    /// The step being recorded, none outside the range.
    step: Option<u64>,
    closed: bool,
    fields: Fields,
}

impl Tape {
    pub fn open(spec: &RecordInputs, header: &[(String, String)]) -> Result<Self, String> {
        Self::create(spec, header, |file, header| Ok(Writer::Exchanges(tape::Writer::new(file, header)?)))
    }

    /// A recording of firmware: one processor for each of `robots`, which is
    /// what its `start` is given.
    pub fn firmware(spec: &RecordInputs, header: &[(String, String)], robots: &[&c::Robot]) -> Result<Self, String> {
        Self::create(spec, header, |file, header| {
            // SAFETY: the robots are those of loaded libraries.
            Ok(Writer::Firmware(unsafe { recording::Writer::new(file, header, robots)? }))
        })
    }

    fn create(
        spec: &RecordInputs,
        header: &[(String, String)],
        writer: impl FnOnce(File, &[(&str, String)]) -> std::io::Result<Writer>,
    ) -> Result<Self, String> {
        let fail = |e: std::io::Error| format!("recording {}: {e}", spec.path.display());
        let file = File::create(&spec.path).map_err(fail)?;
        let header: Vec<(&str, String)> = header.iter().map(|(key, value)| (key.as_str(), value.clone())).collect();
        Ok(Self {
            writer: writer(file, &header).map_err(fail)?,
            from: spec.from_ms,
            to: spec.to_ms.unwrap_or(u64::MAX),
            max_bytes: spec.max_bytes,
            slot: spec.slot,
            step: None,
            closed: false,
            fields: Fields::default(),
        })
    }

    /// Call before the libraries of step `step`. The size limit ends the
    /// recording between steps, never inside one.
    pub fn begin(&mut self, step: u64) -> Result<(), String> {
        self.step = None;
        if self.closed || step < self.from {
            return Ok(());
        }
        let full = self.writer.written() >= self.max_bytes;
        if step >= self.to || full {
            self.closed = true;
            return self.writer.finish(full && step < self.to).map_err(|e| format!("recording: {e}"));
        }
        self.step = Some(step);
        Ok(())
    }

    /// A block that precedes the steps, kept whatever the range.
    pub fn preamble(&mut self, slot: u8, kind: u8, encode: impl FnOnce(&mut Fields)) -> Result<(), String> {
        self.step = Some(self.from);
        let result = self.put(slot, kind, encode);
        self.step = None;
        result
    }

    pub fn put(&mut self, slot: u8, kind: u8, encode: impl FnOnce(&mut Fields)) -> Result<(), String> {
        let Some(step) = self.kept(slot) else { return Ok(()) };
        self.fields.bytes.clear();
        encode(&mut self.fields);
        let Writer::Exchanges(writer) = &mut self.writer else { return Ok(()) };
        writer.block(step, slot, kind, &self.fields.bytes).map_err(|e| format!("recording: {e}"))
    }

    /// The step to record for this processor, if any.
    fn kept(&self, slot: u8) -> Option<u64> {
        self.step.filter(|_| self.slot.is_none_or(|only| only == slot))
    }

    fn firmware_writer(&mut self, slot: u8) -> Option<(u64, &mut recording::Writer<File>)> {
        let step = self.kept(slot)?;
        match &mut self.writer {
            Writer::Firmware(writer) => Some((step, writer)),
            Writer::Exchanges(_) => None,
        }
    }

    /// A processor's flash at the start, kept whatever the range.
    pub fn storage(&mut self, slot: u8, bytes: &[u8]) -> Result<(), String> {
        let Writer::Firmware(writer) = &mut self.writer else { return Ok(()) };
        writer.storage(slot.into(), bytes).map_err(|e| format!("recording: {e}"))
    }

    /// What a firmware step is about to be given.
    ///
    /// # Safety
    /// As [`recording::Writer::input`].
    pub unsafe fn input(&mut self, slot: u8, input: &c::StepInput, send: *const c::Send) -> Result<(), String> {
        let Some((step, writer)) = self.firmware_writer(slot) else { return Ok(()) };
        unsafe { writer.input(step, slot.into(), input, send) }.map_err(|e| format!("recording: {e}"))
    }

    /// What a firmware step answered.
    ///
    /// # Safety
    /// As [`recording::Writer::output`].
    pub unsafe fn output(
        &mut self,
        slot: u8,
        output: &c::StepOutput,
        code: i32,
        error: &[u8; c::ERROR_BYTES],
    ) -> Result<(), String> {
        let Some((_, writer)) = self.firmware_writer(slot) else { return Ok(()) };
        unsafe { writer.output(slot.into(), output, code, error) }.map_err(|e| format!("recording: {e}"))
    }
}

impl Drop for Tape {
    fn drop(&mut self) {
        if !self.closed {
            let _ = self.writer.finish(false);
        }
    }
}
