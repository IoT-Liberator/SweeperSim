// SPDX-License-Identifier: Apache-2.0
use super::*;

fn sets(robot: &Robot) -> Vec<Vec<(&str, ImageKind)>> {
    choices(robot)
        .into_iter()
        .map(|set| set.into_iter().collect())
        .collect()
}

#[test]
fn a_renamed_copy_has_the_same_sets_and_coupling_takes_the_mixed_ones() {
    use ImageKind::{FirmwareLibrary as L, Image as I, RegisterLibrary as P};
    let pair = |ap, mcu| vec![("ap", ap), ("mcu", mcu)];
    let mut robot = (**crate::description::s50()).clone();
    let whole = vec![(ALL, L)];
    let alone = vec![("mcu", I)];
    let all = [
        pair(I, I),
        pair(I, P),
        pair(P, I),
        pair(P, P),
        pair(L, L),
        whole.clone(),
        alone.clone(),
    ];
    assert_eq!(sets(&robot), all);
    robot.name = "nobody".into();
    assert_eq!(sets(&robot), all);
    for coupling in [Some(true), None] {
        robot.tightly_coupled = coupling;
        assert_eq!(
            sets(&robot),
            [
                pair(I, I),
                pair(P, P),
                pair(L, L),
                whole.clone(),
                alone.clone()
            ]
        );
    }
}

#[test]
fn only_a_wired_board_with_a_known_chip_is_emulated() {
    let s50 = crate::description::s50();
    let filled = |kind| [("ap", kind), ("mcu", kind)].into();
    let code = |robot: &Robot, kind| check(robot, &filled(kind)).err().map(|r| r.code);
    let mut other = (**s50).clone();
    other.processors[1].chip = "AM308S".into();
    assert_eq!(code(&other, ImageKind::Image), Some("chip_not_emulated"));
    assert_eq!(code(&other, ImageKind::RegisterLibrary), None);
    other.board = Some("another".into());
    assert_eq!(
        code(&other, ImageKind::RegisterLibrary),
        Some("board_not_emulated")
    );
    assert_eq!(code(&other, ImageKind::FirmwareLibrary), None);
}

/// As the K10+: one processor that navigates and drives, and a radio.
fn k10() -> Robot {
    let mut robot = (**crate::description::s50()).clone();
    let processor = |name: &str, chip: &str, role| ProcessorSpec {
        name: name.into(),
        chip: chip.into(),
        role,
        linux: false,
    };
    robot.board = None;
    robot.processors = vec![
        processor("linux", "RK3308", Role::Both),
        processor("radio", "RTL8762C", Role::Neither),
    ];
    robot
}

fn said(robot: &Robot, filled: &[(&str, ImageKind)]) -> String {
    check(robot, &filled.iter().copied().collect())
        .unwrap_err()
        .detail
}

#[test]
fn a_radio_is_left_empty_and_says_why() {
    let library = ImageKind::FirmwareLibrary;
    assert_eq!(sets(&k10()), [vec![("linux", library)]]);
    assert_eq!(
        said(&k10(), &[("linux", library), ("radio", library)]),
        "Nothing runs on processor radio yet: leave it empty."
    );
}

#[test]
fn a_refusal_says_what_is_missing_or_unknown() {
    use ImageKind::{FirmwareLibrary as L, Image as I, RegisterLibrary as P};
    let mut robot = (**crate::description::s50()).clone();
    assert_eq!(
        said(&robot, &[("ap", I)]),
        "Nothing is given for the MCU (slot mcu)."
    );
    let code = |filled: &[(&str, ImageKind)]| {
        check(&robot, &filled.iter().copied().collect())
            .unwrap_err()
            .code
    };
    assert_eq!(code(&[("ap", I)]), "processor_missing");
    assert_eq!(
        said(&robot, &[("ap", I), ("mcu", I), ("wifi", I)]),
        "The robot has no processor wifi. Its processors: ap, mcu."
    );
    assert_eq!(
        said(&robot, &[("ap", I), ("mcu", L)]),
        "Firmware libraries cannot be combined with emulated processors or register libraries: use them for every processor or for none."
    );
    robot.tightly_coupled = Some(true);
    assert_eq!(
        said(&robot, &[("ap", P), ("mcu", I)]),
        "The Linux CPU and the MCU of this robot must run the same way, because they are tightly coupled: emulate both or give both a register library."
    );
}

#[test]
fn a_processor_is_not_called_after_its_role() {
    use ImageKind::{Image as I, RegisterLibrary as P};
    let mut robot = (**crate::description::s50()).clone();
    robot.processors[0].chip = "unknown".into();
    assert_eq!(
        said(&robot, &[("mcu", P)]),
        "Nothing is given for processor ap."
    );
    // The description may say that it runs Linux.
    robot.processors[0].linux = true;
    assert_eq!(
        said(&robot, &[("mcu", P)]),
        "Nothing is given for the Linux CPU (slot ap)."
    );
    assert_eq!(
        said(&robot, &[("ap", I), ("mcu", P)]),
        "The Linux CPU cannot be emulated here (chip unknown): give it a register library."
    );
}
