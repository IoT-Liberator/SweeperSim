// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-strings TABLE_DIR OUT_DIR` writes every native form of the table.
//! Rust programs call the library from `build.rs` instead.
use std::path::PathBuf;

fn run() -> Result<(), String> {
    let mut args = std::env::args_os().skip(1).map(PathBuf::from);
    let (Some(source), Some(out), None) = (args.next(), args.next(), args.next()) else {
        return Err("usage: sweepersim-strings TABLE_DIR OUT_DIR".into());
    };
    let table = sweepersim_strings::Table::load(&source)?;
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let mut files = vec![
        ("Localizable.xcstrings".to_string(), table.xcstrings()),
        ("Strings.swift".into(), table.swift()),
        ("gtk.rs".into(), table.gtk_rs()),
        ("windows.rs".into(), table.windows_rs()),
        ("engine.rs".into(), table.engine_rs()),
    ];
    files.extend(
        table
            .translations()
            .map(|l| (format!("{l}.po"), table.po(l))),
    );
    for (name, text) in files {
        std::fs::write(out.join(&name), text).map_err(|e| format!("{name}: {e}"))?;
    }
    Ok(())
}

fn main() {
    if let Err(error) = run() {
        eprintln!("{error}");
        std::process::exit(1);
    }
}
