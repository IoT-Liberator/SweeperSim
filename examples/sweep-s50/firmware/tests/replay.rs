// SPDX-License-Identifier: Apache-2.0
//! Turn a recorded run into a test:
//!
//! ```sh
//! SWEEP_RECORDING=/path/to/run.rec cargo test --release -p sweep-firmware --test replay -- --nocapture
//! ```
use sweepersim_firmware::recording::Recording;

#[test]
fn the_recording_replays_bit_for_bit() {
    let Some(path) = std::env::var_os("SWEEP_RECORDING") else {
        return;
    };
    let recording = Recording::open(path).unwrap();
    // SAFETY: the table is a static of this program.
    let table = unsafe { &*sweep_firmware::sweepersim_firmware() };
    let libraries = vec![Some(table); recording.processors().len()];
    let replay = recording.replay(&libraries).unwrap();
    println!("{} outputs compared", replay.compared);
    assert_eq!(replay.difference, None);
}
