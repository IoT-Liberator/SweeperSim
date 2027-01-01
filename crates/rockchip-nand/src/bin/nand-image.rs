// SPDX-License-Identifier: MIT OR Apache-2.0
//! Turn a logical flash image into the raw image of the RK3308's 256 MiB NAND
//! chip, and read it back.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::path::Path;
use std::process::ExitCode;
use sweepersim_rockchip_nand::{read, write, Geometry};

/// Accepts exactly the bytes its source gives.
struct Same<R>(R);

impl<R: Read> Write for Same<R> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let mut expected = vec![0; bytes.len()];
        self.0.read_exact(&mut expected)?;
        if expected != bytes {
            return Err(io::Error::other("the raw image does not read back"));
        }
        Ok(bytes.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn convert(logical: &Path, raw: &Path) -> io::Result<u64> {
    let geometry = Geometry::RK3308_256MIB;
    let source = File::open(logical)?;
    let (length, expected) = (source.metadata()?.len(), geometry.logical_bytes());
    if length != expected {
        let why = format!("the logical image must be {expected} bytes, not {length}");
        return Err(io::Error::new(io::ErrorKind::InvalidData, why));
    }
    let file = File::create_new(raw)?;
    let checked = (|| {
        let mut out = BufWriter::new(file);
        write(geometry, BufReader::new(source), &mut out)?;
        out.into_inner()?.sync_all()?;

        let mut same = Same(BufReader::new(File::open(logical)?));
        let report = read(geometry, BufReader::new(File::open(raw)?), &mut same)?;
        if report.sectors * 512 != expected
            || !report.wrong_counts.is_empty()
            || !report.written_open_superblocks.is_empty()
        {
            return Err(io::Error::other("the raw image does not read back"));
        }
        Ok(report.sectors)
    })();
    if checked.is_err() {
        std::fs::remove_file(raw).ok();
    }
    checked
}

fn main() -> ExitCode {
    let arguments: Vec<_> = std::env::args_os().skip(1).collect();
    let [logical, raw] = &arguments[..] else {
        eprintln!("usage: nand-image LOGICAL-IMAGE NEW-RAW-IMAGE");
        return ExitCode::FAILURE;
    };
    match convert(logical.as_ref(), raw.as_ref()) {
        Ok(sectors) => {
            println!("{sectors} sectors, read back equal");
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("nand-image: {error}");
            ExitCode::FAILURE
        }
    }
}
