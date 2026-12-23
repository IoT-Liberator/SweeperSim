// SPDX-License-Identifier: Apache-2.0
mod offline;

fn main() -> Result<(), String> {
    offline::run().map_err(|e| e.to_string())
}
