// SPDX-License-Identifier: Apache-2.0
use super::*;

const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");

#[test]
fn revision_strap_drives_both_levels_and_leaves_an_unwired_profile_alone() {
    let pinout = Pinout::resolve(crate::robot::s50()).unwrap();
    let mut mcu = s50_stm32::Mcu::default();
    mcu.init();
    let tag = "<sim:revision>0</sim:revision>";
    let levels = || u8::from(mcu.gpio_read_input(2, 10)) | (u8::from(mcu.gpio_read_input(2, 11)) << 1);
    for code in [3, 0, 1, 2] {
        let model = S50.replace(tag, &format!("<sim:revision>{code}</sim:revision>"));
        drive_revision(&mcu, &pinout, &Robot::parse(&model).unwrap());
        assert_eq!(levels(), code);
    }
    let legacy = Robot::parse(&S50.replace(tag, "")).unwrap();
    drive_revision(&mcu, &pinout, &legacy);
    assert_eq!(levels(), 2);
}

#[test]
fn contacts_reach_their_inputs() {
    let mut mcu = Mcu::default();
    mcu.init();
    let robot = crate::robot::s50();
    let pinout = Pinout::resolve(robot).unwrap();
    let mut button = Button::default();
    restore(&mcu, &pinout, &button);
    let cap = || mcu.gpio_read_input(3, 0);
    assert!(cap());
    apply(&mcu, &pinout, robot, button.press(0, 100));
    assert!(!cap());
    apply(&mcu, &pinout, robot, button.advance(100 * crate::tick::PER_MS));
    assert!(cap());
    idle_keys(&mcu, &pinout);
    assert_eq!(pressed_keys(&mcu, &pinout), 0);
    apply(&mcu, &pinout, robot, button.press_key(2, 0, 100));
    assert_eq!(pressed_keys(&mcu, &pinout), 4);
    set_bumper(&mcu, &pinout, 1, true);
    assert_eq!(bumpers(&mcu, &pinout), 2);
}

#[test]
fn switch_contacts_drive_the_described_inputs_at_their_active_level() {
    let robot = crate::robot::s50();
    let pinout = Pinout::resolve(robot).unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    for (contact, port, pin, high) in [
        (Contact::WheelDrop(0), 3, 2, true),
        (Contact::WheelDrop(1), 3, 1, true),
        (Contact::Cap, 3, 0, false),
        (Contact::BinOut, 2, 13, true),
    ] {
        for asserted in [false, true, false] {
            apply(&mcu, &pinout, robot, [Change { contact, asserted }]);
            assert_eq!(mcu.gpio_read_input(port, pin), asserted == high);
        }
    }
}
