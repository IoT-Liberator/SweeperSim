// SPDX-License-Identifier: Apache-2.0
mod slam_replay;

fn main() -> Result<(), String> {
    slam_replay::run().map_err(|e| e.to_string())
}
