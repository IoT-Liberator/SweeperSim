// SPDX-License-Identifier: Apache-2.0
//! Turn a recorded run into a test:
//!
//! ```sh
//! SWEEP_RECORDING=/path/to/run.rec cargo test --release -p sweep-sil --test replay -- --nocapture
//! ```
#[test]
fn the_recording_replays_bit_for_bit() {
    let Some(path) = std::env::var_os("SWEEP_RECORDING") else {
        return;
    };
    match sweep_sil::replay::replay(path.as_ref()) {
        Ok(n) => println!("{n} outputs identical"),
        Err(difference) => panic!("{difference}"),
    }
}
