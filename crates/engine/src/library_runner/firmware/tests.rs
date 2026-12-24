// SPDX-License-Identifier: Apache-2.0
//! The runner against small libraries in C.

use super::*;

fn seat<'a>(robot: &'a Robot, processor: &'a str, role: Role) -> Seat<'a> {
    Seat { robot, processor, role, seed: 0, step_ns: 1_000_000, storage: &[], peer: None }
}

/// One file in both slots: each processor has its own statics, fresh at every
/// start.
#[test]
fn two_processors_share_no_static() {
    let robot = crate::robot::s50().clone();
    let file = test_library("counter");
    let starts = |processor, role| {
        let mut firmware = Firmware::start(&file, &seat(&robot, processor, role), None).unwrap();
        let (sensors, view) = (Sensors::default(), Board::default());
        firmware.step(&robot, 0, &sensors, &view, &[], &[], Wire::default(), None).unwrap();
        // The library drives its first output with a tenth of its count.
        (firmware.held[0], firmware)
    };
    let (ap, first) = starts("ap", Role::Navigation);
    let (mcu, second) = starts("mcu", Role::Motion);
    assert_eq!((ap, mcu), (0.1, 0.1));
    drop((first, second));
    assert_eq!(starts("ap", Role::Navigation).0, 0.1);
    std::fs::remove_file(file).unwrap();
}

/// What a library says about itself or does wrong becomes one sentence.
#[test]
fn a_library_that_cannot_run_is_refused_with_a_sentence() {
    let robot = crate::robot::s50().clone();
    let file = test_library("counter");
    let refused = |processor| Firmware::start(&file, &seat(&robot, processor, Role::Motion), None).err().unwrap();
    assert_eq!(refused("all"), "counter can be ap or mcu, not all.");
    let other = test_library("other_board");
    let said = Firmware::start(&other, &seat(&robot, "mcu", Role::Motion), None).err().unwrap();
    assert_eq!(said, "other is for the board g1_mainboard; this robot has s50_mainboard.");
    let mut far = Firmware::start(&file, &seat(&robot, "mcu", Role::Motion), None).unwrap();
    // The eleventh step drives past the output's range.
    let (sensors, view) = (Sensors::default(), Board::default());
    let said = (0..11).find_map(|ms| far.step(&robot, ms * 1_000_000, &sensors, &view, &[], &[], Wire::default(), None).err()).unwrap();
    assert_eq!(said, "mcu: wheel.left.duty is 1.1; it takes -1 to 1.");
    std::fs::remove_file(file).unwrap();
    std::fs::remove_file(other).unwrap();
}

/// The loader resolves the path it is given, as of `/var` on macOS: the file is
/// still named as the user gave it.
#[test]
fn a_file_that_does_not_load_is_named_as_given() {
    let directory = std::env::temp_dir().join(format!("sweepersim-load-{}", std::process::id()));
    std::fs::create_dir_all(directory.join("inner")).unwrap();
    let file = directory.join("inner").join("..").join("text");
    std::fs::write(&file, "not a library").unwrap();
    let said = open_library(&file, Path::new("notes.txt")).err().unwrap();
    assert!(said.starts_with("notes.txt could not be loaded"), "{said}");
    assert!(!said.contains(&format!("sweepersim-load-{}", std::process::id())), "{said}");
    std::fs::remove_dir_all(directory).unwrap();
}
