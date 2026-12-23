// SPDX-License-Identifier: Apache-2.0
use super::*;

fn sets(robot: &Robot) -> Vec<Vec<(&str, ImageKind)>> {
    choices(robot).into_iter().map(|set| set.into_iter().collect()).collect()
}

#[test]
fn a_renamed_copy_has_the_same_sets_and_coupling_takes_the_mixed_ones() {
    use ImageKind::{FirmwareLibrary as L, Image as I, ProcessorLibrary as P};
    let pair = |ap, mcu| vec![("ap", ap), ("mcu", mcu)];
    let mut robot = (**crate::robot::s50()).clone();
    let all = [pair(I, I), pair(I, P), pair(P, I), pair(P, P), pair(L, L)];
    assert_eq!(sets(&robot), all);
    robot.name = "nobody".into();
    assert_eq!(sets(&robot), all);
    for coupling in [Some(true), None] {
        robot.tightly_coupled = coupling;
        assert_eq!(sets(&robot), [pair(I, I), pair(P, P), pair(L, L)]);
    }
}

#[test]
fn only_a_wired_board_with_a_known_chip_is_emulated() {
    let s50 = crate::robot::s50();
    let filled = |kind| [("ap", kind), ("mcu", kind)].into();
    let code = |robot: &Robot, kind| check(robot, &filled(kind)).err().map(|r| r.code);
    let mut other = (**s50).clone();
    other.processors[1].chip = "AM308S".into();
    assert_eq!(code(&other, ImageKind::Image), Some("chip_not_emulated"));
    assert_eq!(code(&other, ImageKind::ProcessorLibrary), None);
    other.board = Some("another".into());
    assert_eq!(code(&other, ImageKind::ProcessorLibrary), Some("board_not_emulated"));
    assert_eq!(code(&other, ImageKind::FirmwareLibrary), None);
}

#[test]
fn an_optional_processor_may_be_left_out() {
    let mut robot = (**crate::robot::s50()).clone();
    robot.processors[1].optional = true;
    let alone = [("ap", ImageKind::FirmwareLibrary)].into();
    assert_eq!(check(&robot, &alone), Ok(()));
    robot.processors[1].optional = false;
    assert_eq!(check(&robot, &alone).unwrap_err().code, "processor_slots");
}
