// SPDX-License-Identifier: Apache-2.0
//! The session side of a recording: which steps to keep and the size limit.
use crate::host::RecordInputs;
use crate::sil::codec::Fields;
use sweepersim_sil::tape::Writer;
use std::fs::File;

pub(crate) struct Tape {
    writer: Writer<File>,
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
        let fail = |e: std::io::Error| format!("recording {}: {e}", spec.path.display());
        let file = File::create(&spec.path).map_err(fail)?;
        let header: Vec<(&str, String)> = header.iter().map(|(key, value)| (key.as_str(), value.clone())).collect();
        Ok(Self {
            writer: Writer::new(file, &header).map_err(fail)?,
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
        let full = self.writer.written >= self.max_bytes;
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
        let Some(step) = self.step.filter(|_| self.slot.is_none_or(|only| only == slot)) else { return Ok(()) };
        self.fields.bytes.clear();
        encode(&mut self.fields);
        self.writer.block(step, slot, kind, &self.fields.bytes).map_err(|e| format!("recording: {e}"))
    }
}

impl Drop for Tape {
    fn drop(&mut self) {
        if !self.closed {
            let _ = self.writer.finish(false);
        }
    }
}
