// SPDX-License-Identifier: Apache-2.0
//! The library runner: firmware libraries as a robot's processors, with no
//! emulated chip, against the shared physics in 1 ms steps.
//! `docs/firmware-interface.md` is the contract of the libraries.
//!
//! The same [`engine::Engine`] backs headless sessions, which step it at any
//! pace and read its typed results, and the text protocol of the apps: the
//! commands `key A|B|C MS`, `button MS`, `lds-bumper MS`, `pause`, `resume`,
//! `step` (one step while paused), `speed FACTOR`, `trace on|off` and `quit`,
//! and as answers only `POSE x=... y=... yaw=... rays=...` (200 ms) and
//! `SCAN_RAYS [...]` (40 ms), which show the truth to the observer.

pub(crate) mod engine;
pub(crate) mod io_board;
pub(crate) mod firmware;
pub(crate) mod link;
mod outdated;
pub mod names;
pub mod register_library;
pub(crate) mod recording;

/// Run on the calling thread. `control` polls for the next command;
/// `None` means no command is ready. Send `quit` to stop a continuous run.
pub(super) fn run_in_process(
    graph: &engine::Graph,
    scene: &str,
    seconds: Option<f64>,
    recorder: Option<crate::observe::telemetry::Recorder>,
    readouts: std::sync::Arc<crate::observe::readouts::Readouts>,
    out: &mut dyn std::io::Write,
    control: &mut dyn FnMut() -> Option<String>,
) -> Result<(), String> {
    engine::worker(graph, scene, seconds, recorder, readouts, out, &mut |paused| {
        let command = control();
        if paused && command.is_none() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        Ok(command)
    })
}
