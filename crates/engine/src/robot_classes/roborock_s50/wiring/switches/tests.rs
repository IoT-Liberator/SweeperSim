// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::processor::stm32f103::F103;

const S50: &str = include_str!("../../../../../../../robots/s50/robot.sdf");

#[test]
fn revision_strap_drives_both_levels_and_leaves_an_unwired_profile_alone() {
    let pinout = Pinout::resolve(crate::description::s50()).unwrap();
    let mut chip = F103::default();
    chip.mcu.init();
    let tag = "<sim:revision>0</sim:revision>";
    let levels = |chip: &F103| {
        u8::from(chip.mcu.gpio_read_input(2, 10)) | (u8::from(chip.mcu.gpio_read_input(2, 11)) << 1)
    };
    for code in [3, 0, 1, 2] {
        let model = S50.replace(tag, &format!("<sim:revision>{code}</sim:revision>"));
        drive_revision(&mut chip, &pinout, &Robot::parse(&model).unwrap());
        assert_eq!(levels(&chip), code);
    }
    let unrevised = Robot::parse(&S50.replace(tag, "")).unwrap();
    drive_revision(&mut chip, &pinout, &unrevised);
    assert_eq!(levels(&chip), 2);
}

#[test]
fn contacts_reach_their_inputs() {
    let mut chip = F103::default();
    chip.mcu.init();
    let robot = crate::description::s50();
    let pinout = Pinout::resolve(robot).unwrap();
    let mut button = SwitchesAndKeys::default();
    restore(&mut chip, &pinout, robot, &button);
    let cap = |chip: &F103| chip.mcu.gpio_read_input(3, 0);
    assert!(cap(&chip));
    apply(&mut chip, &pinout, button.press(0, 100));
    assert!(!cap(&chip));
    apply(
        &mut chip,
        &pinout,
        button.advance(100 * crate::tick::PER_MS),
    );
    assert!(cap(&chip));
    idle_keys(&mut chip, &pinout);
    assert_eq!(pressed_keys(&chip, &pinout), 0);
    apply(&mut chip, &pinout, button.press_key(2, 0, 100));
    assert_eq!(pressed_keys(&chip, &pinout), 4);
    set_bumper(&mut chip, &pinout, 1, true);
    assert_eq!(bumpers(&chip, &pinout), 2);
}

#[test]
fn switch_contacts_drive_the_described_inputs_at_their_active_level() {
    let robot = crate::description::s50();
    let pinout = Pinout::resolve(robot).unwrap();
    let mut chip = F103::default();
    chip.mcu.init();
    for (contact, port, pin, high) in [
        (Contact::WheelDrop(0), 3, 2, true),
        (Contact::WheelDrop(1), 3, 1, true),
        (Contact::Cap, 3, 0, false),
        (Contact::Part(Removable::DustBin), 2, 13, true),
    ] {
        for asserted in [false, true, false] {
            apply(&mut chip, &pinout, [ContactState { contact, asserted }]);
            assert_eq!(chip.mcu.gpio_read_input(port, pin), asserted == high);
        }
    }
}

#[test]
fn bumper_and_key_levels_are_the_wires_own() {
    let shipped = Pinout::resolve(crate::description::s50()).unwrap();
    let unsaid = S50
        .replace("\"bumper_left\" active=\"high\"", "\"bumper_left\"")
        .replace("\"key_start\" active=\"low\"", "\"key_start\"");
    assert_ne!(unsaid, S50);
    let unsaid = Pinout::resolve(&Robot::parse(&unsaid).unwrap()).unwrap();
    assert_eq!(unsaid, shipped);

    let turned = S50
        .replace(
            "\"bumper_left\" active=\"high\"",
            "\"bumper_left\" active=\"low\"",
        )
        .replace(
            "\"key_start\" active=\"low\"",
            "\"key_start\" active=\"high\"",
        );
    let robot = Robot::parse(&turned).unwrap();
    let pinout = Pinout::resolve(&robot).unwrap();
    let mut chip = F103::default();
    chip.mcu.init();
    restore(&mut chip, &pinout, &robot, &SwitchesAndKeys::default());
    idle_keys(&mut chip, &pinout);
    assert_eq!(
        (bumpers(&chip, &pinout), pressed_keys(&chip, &pinout)),
        (0, 0)
    );
    set_bumper(&mut chip, &pinout, 0, true);
    assert_eq!(bumpers(&chip, &pinout), 1);
    assert!(!chip.get(pinout.bumpers[0].point).high());
}

#[test]
fn a_bumper_the_firmware_pulls_up_reads_open_from_power_up() {
    let robot = crate::description::s50();
    let pinout = Pinout::resolve(robot).unwrap();
    let mut chip = F103::default();
    chip.mcu.init();
    // PD8 and PD10 as inputs pulled up.
    chip.mcu.periph_write(0x4001_1404, 4, 0x4444_4848);
    chip.mcu.periph_write(0x4001_1410, 4, (1 << 8) | (1 << 10));
    assert_eq!(bumpers(&chip, &pinout), 3, "nothing drives them yet");
    restore(&mut chip, &pinout, robot, &SwitchesAndKeys::default());
    assert_eq!(bumpers(&chip, &pinout), 0);
}
