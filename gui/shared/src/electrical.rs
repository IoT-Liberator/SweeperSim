// SPDX-License-Identifier: Apache-2.0
//! The electrical channels of a run, followed in its recording piece by piece.
use crate::{background::Pending, strings as s};
use std::{
    io::{Read, Seek, SeekFrom},
    path::Path,
};
use sweepersim_engine::view::{Electrical, View};

// The bits of `Electrical::available`, as the engine sets them
// (crates/engine/src/abi/view/electrical.rs).
/// A power record has come.
pub(crate) const HAS_POWER: u32 = 1;
/// The first compass has been read; the second is the next bit.
pub(crate) const HAS_COMPASS: u32 = 1 << 1;
/// The recording has ended.
const ENDED: u32 = 1 << 3;
/// The power record and both compasses have come, and the end.
const ALL: u32 = HAS_POWER | HAS_COMPASS | HAS_COMPASS << 1 | ENDED;

#[derive(Default)]
pub struct Power {
    view: View,
    pub latest: Electrical,
    offset: u64,
    /// The next piece of the recording, being read.
    reading: Option<Pending<std::io::Result<Vec<u8>>>>,
    /// Following has failed and was said: the recording is not read again.
    failed: bool,
}

impl Power {
    /// Read the whole recording and require every channel.
    pub(crate) fn finish(&mut self, path: &Path) -> std::io::Result<()> {
        while self.latest.available & ENDED == 0 {
            let before = self.offset;
            self.add(&recorded(path, self.offset)?)?;
            if self.offset == before {
                return Err(std::io::Error::other(s::fault_incomplete_power_stream()));
            }
        }
        if self.latest.available & ALL != ALL {
            return Err(std::io::Error::other(s::fault_missing_electrical_channels()));
        }
        Ok(())
    }

    /// Follow the recording without waiting for it: take the piece that was
    /// read, else ask for the next one. What is wrong with it is returned once.
    pub(crate) fn follow(&mut self, path: &Path) -> std::io::Result<()> {
        if self.failed || self.latest.available & ENDED != 0 {
            return Ok(());
        }
        match &self.reading {
            Some(reading) => {
                if let Some(chunk) = reading.take() {
                    self.reading = None;
                    let added = match chunk {
                        // The run has not made its file yet.
                        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                        chunk => chunk.and_then(|chunk| self.add(&chunk)),
                    };
                    self.failed = added.is_err();
                    return added;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_damaged_recording_is_told_once_and_not_read_again() {
        let file = std::env::temp_dir().join(format!("damaged-{}.tlm", std::process::id()));
        std::fs::write(&file, [0; 64]).unwrap();
        let mut power = Power::default();
        let mut told = 0;
        for _ in 0..200 {
            told += usize::from(power.follow(&file).is_err());
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        std::fs::remove_file(&file).unwrap();
        assert_eq!(told, 1);
        assert!(power.reading.is_none());
    }
}
