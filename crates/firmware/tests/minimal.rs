// SPDX-License-Identifier: Apache-2.0
//! The example `minimal-universal`, in Rust and in C, does the same.

mod compiler;
#[path = "../../../examples/minimal-universal/src/lib.rs"]
mod minimal;
mod robot;

use compiler::{compile, scratch, Language};
use robot::{Has, Running};
use sweepersim_firmware::c;

const HAS: Has = Has {
    processor: "all",
    inputs: &["bumper.left", "bumper.right", "key.start"],
    outputs: &["wheel.left.duty", "wheel.right.duty"],
    ports: &[],
};

fn check(table: &c::Firmware) {
    let mut running = Running::start(table, HAS).unwrap();
    // Nothing moves before Start.
    running.step(0).unwrap();
    assert_eq!(running.outputs, [0.0, 0.0]);
    running.values[2] = 1.0;
    // The left half is pressed at 1 ms only; the wheels back off for a second.
    for (time_ns, pressed, duties) in [
        (0, 0.0, [0.3, 0.3]),
        (1_000_000, 1.0, [-0.3, -0.1]),
        (2_000_000, 0.0, [-0.3, -0.1]),
        (1_000_999_999, 0.0, [-0.3, -0.1]),
        (1_001_000_000, 0.0, [0.3, 0.3]),
    ] {
        running.values[0] = pressed;
        running.step(time_ns).unwrap();
        assert_eq!(running.outputs, duties, "at {time_ns} ns");
    }

    let without = Has {
        inputs: &["bumper.left", "key.start"],
        ..HAS
    };
    assert_eq!(
        Running::start(table, without).err().unwrap(),
        "processor all of this robot has no input bumper.right"
    );
}

#[test]
fn minimal_in_rust() {
    // SAFETY: the table is a static of this program.
    check(unsafe { &*minimal::sweepersim_firmware() });
}

#[test]
fn minimal_in_c() {
    let file = scratch("minimal").join(format!("minimal{}", std::env::consts::DLL_SUFFIX));
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/minimal-universal/minimal.c");
    let mut arguments = vec!["-shared", "-o", file.to_str().unwrap()];
    if cfg!(unix) {
        arguments.push("-fPIC");
    }
    compile(Language::C99, &arguments, &[&source]);
    // SAFETY: the library was just built from a source of this crate, and its
    // table is used only while it is loaded.
    unsafe {
        let library = libloading::Library::new(&file).unwrap();
        let export: libloading::Symbol<extern "C" fn() -> *const c::Firmware> =
            library.get(b"sweepersim_firmware").unwrap();
        check(&*export());
    }
}
