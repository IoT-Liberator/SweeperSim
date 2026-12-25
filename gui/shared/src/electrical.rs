// SPDX-License-Identifier: Apache-2.0
//! The electrical channels of a run, followed in its recording piece by piece.
use crate::{background::Pending, strings as s};
use std::{
    io::{Read, Seek, SeekFrom},
    path::Path,
};
use sweepersim_engine::view::{Electrical, View};

#[derive(Default)]
pub struct Power {
    view: View,
    pub latest: Electrical,
    offset: u64,
    /// The next piece of the recording, being read.
    reading: Option<Pending<std::io::Result<Vec<u8>>>>,
}

impl Power {
    /// Read the whole recording and require every channel.
    pub(crate) fn finish(&mut self, path: &Path) -> std::io::Result<()> {
        while self.latest.available & 8 == 0 {
            let before = self.offset;
            self.add(&recorded(path, self.offset)?)?;
            if self.offset == before {
                return Err(std::io::Error::other(s::fault_incomplete_power_stream()));
            }
        }
        if self.latest.available & 15 != 15 {
            return Err(std::io::Error::other(s::fault_missing_electrical_channels()));
        }
        Ok(())
    }

    /// Follow the recording without waiting for it: take the piece that was
    /// read, else ask for the next one.
    pub(crate) fn follow(&mut self, path: &Path) -> std::io::Result<()> {
        if self.latest.available & 8 != 0 {
            return Ok(());
        }
        match &self.reading {
            Some(reading) => {
                if let Some(chunk) = reading.take() {
                    self.reading = None;
                    self.add(&chunk?)?;
                }
            }
            None => {
                let (path, offset) = (path.to_owned(), self.offset);
                self.reading = Some(Pending::run(move || recorded(&path, offset)));
            }
        }
        Ok(())
    }

    fn add(&mut self, chunk: &[u8]) -> std::io::Result<()> {
        if chunk.is_empty() {
            return Ok(());
        }
        if !self.view.feed_telemetry(chunk) {
            return Err(std::io::Error::other(s::fault_invalid_tlm2_stream()));
        }
        self.offset += chunk.len() as u64;
        self.latest = self.view.electrical();
        Ok(())
    }
}

/// The recording's bytes from `offset` on, up to a piece of 512 KiB.
fn recorded(path: &Path, offset: u64) -> std::io::Result<Vec<u8>> {
    let mut file = std::fs::File::open(path)?;
    file.seek(SeekFrom::Start(offset))?;
    let mut chunk = vec![0; 524288];
    let n = file.read(&mut chunk)?;
    chunk.truncate(n);
    Ok(chunk)
}
