// SPDX-License-Identifier: Apache-2.0
//! Which options of a session what runs takes. One that it would not read is
//! refused, so that no run differs from what its caller thinks was asked for.

use super::{invalid, unsupported, ApSpeed};
use crate::{
    description::{Robot, Topology},
    messages::Message,
    robot_classes::{class_of, library, SessionOption},
    session::*,
};

/// What a session of `config` for `robot` takes: firmware libraries alike on
/// every robot, the robot's own chips as its class says.
fn taken(robot: &Robot, config: &SessionConfig) -> &'static [SessionOption] {
    if config.mode() == Some(RunMode::FirmwareLibraries) {
        library::TAKES
    } else {
        (class_of(robot.board.as_deref()).takes)(robot, &config.slots)
    }
}

/// Refuses an option that is set and that nothing in the session reads.
pub(super) fn check(robot: &Robot, config: &SessionConfig) -> SessionResult<()> {
    use SessionOption::*;
    let BoardOptions {
        ap_speed,
        map_saving,
        magnetic_field_ut,
        board_access,
        start_press_at,
        ref record_slam,
        without_stand_in,
        ref chip_id_file,
        cpu,
    } = config.board;
    let asked = [
        (MagneticField, magnetic_field_ut.is_some()),
        (Speed, ap_speed != ApSpeed::default()),
        (MapSaving, map_saving),
        (SlamRecording, record_slam.is_some()),
        (Seed, config.seed != 0),
        (SampleInterval, config.recording.signal_interval.is_some()),
        (SerialCoupling, config.coupling == Coupling::Serial),
        (BoardAccess, board_access),
        (TimedPress, start_press_at.is_some()),
        (StandIn, without_stand_in),
        (ChipId, chip_id_file.is_some()),
        (Cpu, cpu != Default::default()),
    ];
    let takes = taken(robot, config);
    let Some((unused, _)) = asked
        .into_iter()
        .find(|(option, set)| *set && !takes.contains(option))
    else {
        return Ok(());
    };
    let native = config.mode() == Some(RunMode::FirmwareLibraries);
    // Why an option of the Linux processor has nothing to act on.
    let no_linux = match robot.topology() {
        Topology::Direct => Some(format!(
            "{} takes no option of a board with two processors",
            robot.title()
        )),
        Topology::Distributed if config.slots.len() == 1 => {
            Some("the MCU alone takes no option of the Linux processor".to_string())
        }
        _ => None,
    };
    match unused {
        MagneticField | Speed | MapSaving => match (no_linux.filter(|_| !native), unused) {
            (Some(why), _) => unsupported("create", why),
            (None, MagneticField) => invalid("the magnetic field override requires an emulated AP"),
            (None, Speed) if native => {
                invalid("the AP speed applies to an emulated AP; a native session has none")
            }
            (None, Speed) => unsupported("create", "AP speed budgets apply only to emulation"),
            (None, _) if native => {
                invalid("Map saving applies to an emulated AP; a native session has none")
            }
            (None, _) => unsupported("create", "Map saving applies only to an emulated Linux"),
        },
        Seed => unsupported(
            "create",
            "this session uses no seed: nothing in it draws seeded noise",
        ),
        SampleInterval => unsupported(
            "create",
            "the sample interval of this session is fixed and cannot be chosen",
        ),
        SerialCoupling => unsupported(
            "create",
            "serial coupling takes turns between a board's two chips; this session has no two",
        ),
        SlamRecording => unsupported(
            "create",
            "the SLAM record is of an emulated Linux; this session has none",
        ),
        BoardAccess => unsupported(
            "create",
            "board access belongs to an emulated board; this session has none",
        ),
        ChipId => unsupported("create", "a chip ID file belongs to an emulated Linux"),
        StandIn => unsupported("create", "only the MCU alone has a stand-in on its link"),
        Cpu => unsupported("create", Message::CpuNotChosen.text()),
        TimedPress => unsupported(
            "create",
            "a timed press belongs to an emulated Linux; this session takes presses as they come",
        ),
    }
}

/// Sets what a test bench asks of a board, where what runs takes it: the
/// board's sensor view with any deadline, and the time of the one press that a
/// board running Linux can be given before its start. A session without such
/// a board has both without asking.
pub fn request_board_features(
    config: &mut SessionConfig,
    board_access: bool,
    start_press_at: VirtualTime,
) {
    let source = config.robot.sdf.to_string_lossy();
    // A robot that does not load is reported when the session is created.
    let Ok(choice) = crate::description::resolve_value(&source) else {
        return;
    };
    let takes = taken(&choice.robot, config);
    config.board.board_access = board_access && takes.contains(&SessionOption::BoardAccess);
    config.board.start_press_at = takes
        .contains(&SessionOption::TimedPress)
        .then_some(start_press_at);
}
