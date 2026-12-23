// SPDX-License-Identifier: Apache-2.0
//! The Linux accessors show a translation from a compiled catalog. No second
//! language ships yet, so the test writes one of its own.
#![cfg(target_os = "linux")]
use std::{ffi::CString, os::unix::ffi::OsStrExt};

extern "C" {
    fn setlocale(
        category: std::ffi::c_int,
        locale: *const std::ffi::c_char,
    ) -> *mut std::ffi::c_char;
}
const LC_ALL: std::ffi::c_int = 6;

#[test]
#[ignore = "needs msgfmt and the en_US.UTF-8 locale"]
fn a_translation_in_the_locale_directory_is_shown() {
    let locales = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("locale");
    let messages = locales.join("ro/LC_MESSAGES");
    std::fs::create_dir_all(&messages).unwrap();
    let source = messages.join("sweepersim.po");
    std::fs::write(
        &source,
        "msgid \"\"\nmsgstr \"Content-Type: text/plain; charset=UTF-8\\n\"\n\n\
         msgctxt \"screen.simulation\"\nmsgid \"Simulation\"\nmsgstr \"Simulare\"\n",
    )
    .unwrap();
    let compiled = std::process::Command::new("msgfmt")
        .arg("-o")
        .arg(messages.join("sweepersim.mo"))
        .arg(&source)
        .status()
        .unwrap();
    assert!(compiled.success());
    std::env::set_var("LANGUAGE", "ro");
    // SAFETY: the only test of this program, before any other thread.
    assert!(!unsafe { setlocale(LC_ALL, c"en_US.UTF-8".as_ptr()) }.is_null());
    let directory = CString::new(locales.as_os_str().as_bytes()).unwrap();
    sweepersim_gui_shared::strings::init(&directory);
    assert_eq!(
        sweepersim_gui_shared::strings::screen_simulation(),
        "Simulare"
    );
}
