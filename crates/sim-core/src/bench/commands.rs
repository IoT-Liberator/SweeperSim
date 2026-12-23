// SPDX-License-Identifier: Apache-2.0
//! What the `sweepersim-bench` program calls: its bench probe and the other modes it
//! dispatches to.

pub use super::Options;
pub use crate::robot::{resolve_value as select_robot, RULE as ROBOT_RULE};
use crate::{bench::line_protocol, Bench};

fn process_robot() -> std::sync::Arc<crate::robot::Robot> {
    std::sync::Arc::new(crate::robot::selected().robot.clone())
}

/// The bench probe, or with `--live` the line protocol, on the calling thread.
pub fn probe(opts: &Options) -> Result<(), String> {
    if opts.live {
        return line_protocol::serve(opts, process_robot()).map_err(|e| e.to_string());
    }
    let mut bench = Bench::load(opts, process_robot())?;
    if let Err(e) = bench.run(opts) {
        if opts.trace {
            eprintln!("registers={:x?}", bench.mcu.rustcpu_regs());
            for a in [
                0xe000ed08, 0xe000ed20, 0xe000e014, 0x4000440c, 0x40004414, 0x40021000, 0x40021004,
                0x40001000, 0x40001028, 0x4000102c, 0x4002006c, 0x40020070, 0x40020080, 0x40020084,
                0x40010400, 0x40010408, 0x40010414,
            ] {
                eprintln!("{a:08x} {:08x}", bench.mcu.periph_read(a, 4))
            }
        }
        return Err(format!("t={} pc={:#010x}: {e}", bench.ticks, bench.mcu.rustcpu_pc()));
    }
    Ok(())
}

/// `sweepersim-bench --allwinner-r16-native`.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub fn allwinner_r16_native() -> Result<(), String> {
    crate::abi::native::cli()
}

/// `sweepersim-bench --replay-duty`: false when the replay differs from the trace.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub fn duty_replay() -> Result<bool, String> {
    crate::physics::duty_replay::cli()
}

/// `sweepersim-bench --sil`.
pub fn sil() -> Result<(), String> {
    crate::sil::run()
}
