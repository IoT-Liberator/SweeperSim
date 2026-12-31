// SPDX-License-Identifier: Apache-2.0
//! Replay a recorded duty trace through the physics alone, for
//! `crates/compare-runs`: every pose on stdout, exit 1 where one differs from
//! the trace.
//!
//! duty-replay TRACE
use sweepersim_error::{Context, Error};

fn main() -> std::process::ExitCode {
    let replay = || {
        let path = std::env::args()
            .nth(1)
            .ok_or_else(|| Error::refused("duty-replay TRACE"))?;
        let trace = std::fs::read_to_string(&path).context(&path)?;
        sweepersim_engine::replay_duty(&trace)
    };
    match replay() {
        Ok((lines, matched)) => {
            print!("{lines}");
            std::process::ExitCode::from(u8::from(!matched))
        }
        Err(e) => {
            eprintln!("{e}");
            std::process::ExitCode::from(2)
        }
    }
}
