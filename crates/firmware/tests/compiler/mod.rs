// SPDX-License-Identifier: Apache-2.0
//! The system's C and C++ compilers.
#![allow(dead_code)] // each test uses its own part

use std::path::{Path, PathBuf};
use std::process::Command;

/// A directory of this test's own, under Cargo's target directory.
pub fn scratch(name: &str) -> PathBuf {
    let directory = Path::new(env!("CARGO_TARGET_TMPDIR")).join(name);
    std::fs::create_dir_all(&directory).unwrap();
    directory
}

/// The compiler of a language. `CC` and `CXX` choose another one than the
/// system's; on Windows it is clang.
pub fn program(language: Language) -> String {
    let (variable, usual) = match language {
        Language::C99 | Language::C11 => ("CC", ["cc", "clang"]),
        Language::Cpp17 => ("CXX", ["c++", "clang++"]),
    };
    std::env::var(variable).unwrap_or_else(|_| usual[cfg!(windows) as usize].into())
}

/// Runs the compiler with the headers on its include path.
pub fn compile(language: Language, arguments: &[&str], files: &[&Path]) {
    let standard = match language {
        Language::C99 => "-std=c99",
        Language::C11 => "-std=c11",
        Language::Cpp17 => "-std=c++17",
    };
    let compiler = program(language);
    let output = Command::new(&compiler)
        .args([standard, "-Wall", "-Wextra", "-pedantic", "-Werror", "-I"])
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("include"))
        .args(arguments)
        .args(files)
        .output()
        .unwrap_or_else(|error| panic!("the compiler {compiler} did not start: {error}"));
    assert!(
        output.status.success(),
        "{compiler}:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
}

#[derive(Clone, Copy)]
pub enum Language {
    C99,
    C11,
    Cpp17,
}
