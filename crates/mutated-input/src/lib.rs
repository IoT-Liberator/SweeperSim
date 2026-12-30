// SPDX-License-Identifier: Apache-2.0
//! Tests of a reader of a user's file: small good inputs are changed in many
//! ways, from a fixed seed, and the reader has to return, without a panic and
//! below a limit of memory. A test binary that uses this counts what each of
//! its threads allocates.
//!
//! `SWEEPERSIM_FUZZ_SECONDS=N` goes on with each reader for that long.

mod memory;
mod mutate;
mod overlay;

use std::{
    panic::{catch_unwind, AssertUnwindSafe},
    time::{Duration, Instant},
};

pub use memory::peak;
pub use mutate::Rng;
pub use overlay::Overlay;

/// The longest a reader may take over one input.
const SLOW: Duration = Duration::from_secs(20);

/// One reader and what it is held to.
pub struct Fuzz<'a> {
    name: &'a str,
    inputs: u32,
    memory: usize,
    keep_length: bool,
}

impl<'a> Fuzz<'a> {
    /// `name` says which reader failed. It is given 2000 inputs and may hold
    /// 256 MiB at a time.
    pub fn new(name: &'a str) -> Self {
        Self {
            name,
            inputs: 2000,
            memory: 256 << 20,
            keep_length: false,
        }
    }

    /// For a reader that is slow, such as one of files on disk.
    pub fn inputs(mut self, inputs: u32) -> Self {
        self.inputs = inputs;
        self
    }

    pub fn memory(mut self, bytes: usize) -> Self {
        self.memory = bytes;
        self
    }

    /// Every input keeps the length of the good one it comes from, for one
    /// that is laid over a larger file.
    pub fn keep_length(mut self) -> Self {
        self.keep_length = true;
        self
    }

    /// Give `read` each of `good`, and then what is made of them. A failing
    /// input is made as small as it goes and printed.
    pub fn run(self, good: &[&[u8]], read: impl Fn(&[u8])) {
        assert!(!good.is_empty());
        for input in good {
            if let Some(why) = self.fault(input, &read) {
                self.report(input, &why, &read);
            }
        }
        let long = std::env::var("SWEEPERSIM_FUZZ_SECONDS")
            .ok()
            .and_then(|v| v.parse().ok());
        let begun = Instant::now();
        let mut rng = Rng::new(0x5EED);
        for number in 0u64.. {
            let done = match long {
                Some(seconds) => begun.elapsed() >= Duration::from_secs(seconds),
                None => number >= u64::from(self.inputs),
            };
            if done {
                break;
            }
            let input = mutate::changed(&mut rng, good, self.keep_length);
            if let Some(why) = self.fault(&input, &read) {
                self.report(&input, &why, &read);
            }
        }
    }

    /// Why `read` fails on `input`, if it does.
    fn fault(&self, input: &[u8], read: &impl Fn(&[u8])) -> Option<Fault> {
        let begun = Instant::now();
        // For a failure that ends the process: the input it was reading.
        if std::env::var_os("SWEEPERSIM_FUZZ_TRACE").is_some() {
            eprintln!("{}: {}", self.name, shown(input));
        }
        let (read, peak) = memory::peak(|| catch_unwind(AssertUnwindSafe(|| read(input))));
        if read.is_err() {
            Some(Fault::Panic)
        } else if peak > self.memory {
            Some(Fault::Memory(peak))
        } else if begun.elapsed() > SLOW {
            Some(Fault::Slow)
        } else {
            None
        }
    }

    /// Cut pieces out of `input` for as long as it fails in the same way.
    fn report(&self, input: &[u8], why: &Fault, read: &impl Fn(&[u8])) -> ! {
        let mut smallest = input.to_vec();
        let mut piece = smallest.len() / 2;
        let begun = Instant::now();
        while piece > 0 && !matches!(why, Fault::Slow) && begun.elapsed() < Duration::from_secs(60)
        {
            let mut at = 0;
            while at < smallest.len() {
                let mut less = smallest.clone();
                less.drain(at..(at + piece).min(less.len()));
                match self.fault(&less, read) {
                    Some(same) if std::mem::discriminant(&same) == std::mem::discriminant(why) => {
                        smallest = less
                    }
                    _ => at += piece,
                }
            }
            piece /= 2;
        }
        panic!(
            "{}: {why:?} on {} bytes: {}",
            self.name,
            smallest.len(),
            shown(&smallest)
        );
    }
}

#[derive(Debug)]
enum Fault {
    Panic,
    /// The most bytes held at once.
    Memory(#[allow(dead_code)] usize),
    Slow,
}

/// `input` as a byte string literal, its middle left out when it is long.
fn shown(input: &[u8]) -> String {
    let text = |bytes: &[u8]| bytes.escape_ascii().to_string();
    if input.len() <= 2000 {
        format!("b\"{}\"", text(input))
    } else {
        format!(
            "b\"{}\" ... b\"{}\"",
            text(&input[..1000]),
            text(&input[input.len() - 1000..])
        )
    }
}

#[cfg(test)]
mod tests;
