// SPDX-License-Identifier: Apache-2.0
//! The C headers against the Rust types.

mod compiler;

use compiler::{compile, scratch, Language};
use std::fmt::Write;
use sweepersim_firmware::{c, registers};

/// Compiles one assertion for every structure, field and constant.
#[test]
fn the_header_matches_the_rust_types() {
    let mut source = String::from(
        "#include <stddef.h>\n#include \"sweepersim_firmware.h\"\n#include \"sweepersim_registers.h\"\n\
         #define SAME(a, b) _Static_assert((a) == (b), #a \" differs from Rust\")\n",
    );
    for layout in c::LAYOUTS.iter().chain(registers::LAYOUTS) {
        let name = layout.c_name;
        writeln!(source, "SAME(sizeof({name}), {});", layout.size).unwrap();
        for (field, offset, size) in layout.fields {
            writeln!(source, "SAME(offsetof({name}, {field}), {offset});").unwrap();
            writeln!(source, "SAME(sizeof((({name} *)0)->{field}), {size});").unwrap();
        }
    }
    let constants: [(&str, u64); 10] = [
        ("SWEEPERSIM_FIRMWARE_VERSION", c::VERSION.into()),
        ("SWEEPERSIM_ERROR_BYTES", c::ERROR_BYTES as u64),
        ("SWEEPERSIM_NOT_FOUND", u32::MAX.into()),
        ("SWEEPERSIM_TIMED", c::TIMED.into()),
        ("SWEEPERSIM_REGISTER_BUS_VERSION", registers::VERSION.into()),
        ("SWEEPERSIM_REGISTER_LIBRARY_READY", registers::READY as u64),
        ("SWEEPERSIM_PROFILE_S50", registers::PROFILE_S50.into()),
        ("SWEEPERSIM_ROLE_MCU", registers::ROLE_MCU.into()),
        ("SWEEPERSIM_ROLE_AP", registers::ROLE_AP.into()),
        (
            "SWEEPERSIM_ROLE_DIRECT_AP",
            registers::ROLE_DIRECT_AP.into(),
        ),
    ];
    for (name, value) in constants {
        writeln!(source, "SAME({name}, {value}u);").unwrap();
    }
    let file = scratch("layout").join("layout.c");
    std::fs::write(&file, source).unwrap();
    compile(Language::C11, &["-fsyntax-only"], &[&file]);
}

/// Sending to a port that was not found must send nothing, not crash.
#[test]
fn the_headers_work_in_c99_and_cpp17() {
    let directory = scratch("languages");
    let program = directory.join(format!("program{}", std::env::consts::EXE_SUFFIX));
    let output = program.to_str().unwrap();
    for (language, name, arguments) in [
        (Language::C99, "program.c", &["-o", output][..]),
        (Language::Cpp17, "program.cpp", &["-fsyntax-only"]),
    ] {
        let file = directory.join(name);
        std::fs::write(
            &file,
            "#include \"sweepersim_firmware.h\"\n#include \"sweepersim_registers.h\"\n\
             int main(void) { static SweeperSimStepOutput out;\n\
             return (int)sweepersim_send(&out, SWEEPERSIM_NOT_FOUND, \"x\", 1); }\n",
        )
        .unwrap();
        compile(language, arguments, &[&file]);
    }
    assert!(std::process::Command::new(program)
        .status()
        .unwrap()
        .success());
}
