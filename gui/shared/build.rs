// SPDX-License-Identifier: Apache-2.0
//! Writes the apps' accessors from the string table: over gettext for Linux,
//! over built-in tables elsewhere.
fn main() {
    println!("cargo:rerun-if-changed=../strings");
    let table =
        sweepersim_strings::Table::load("../strings".as_ref()).unwrap_or_else(|e| panic!("{e}"));
    let linux = std::env::var("CARGO_CFG_TARGET_OS").is_ok_and(|os| os == "linux");
    let text = if linux {
        table.gtk_rs()
    } else {
        table.windows_rs()
    };
    let out = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::write(out.join("strings.rs"), text).unwrap();
}
