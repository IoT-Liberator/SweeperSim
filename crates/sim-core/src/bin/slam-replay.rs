// SPDX-License-Identifier: Apache-2.0
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod offline;

#[cfg(any(target_os = "macos", target_os = "linux", windows))]
fn main() -> Result<(), String> {
    offline::run().map_err(|e| e.to_string())
}

#[cfg(not(any(target_os = "macos", target_os = "linux", windows)))]
fn main() -> std::process::ExitCode {
    eprintln!("slam-replay requires the macOS, Linux or Windows sim-core runtime");
    std::process::ExitCode::FAILURE
}
