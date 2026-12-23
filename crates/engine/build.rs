// SPDX-License-Identifier: Apache-2.0
//! Writes the engine's sentences from the string table of the apps.
fn main() {
    println!("cargo:rerun-if-changed=../../gui/strings");
    let table = sweepersim_strings::Table::load("../../gui/strings".as_ref()).unwrap_or_else(|e| panic!("{e}"));
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::write(out.join("messages.rs"), table.engine_rs()).unwrap();
}
