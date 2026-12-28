// SPDX-License-Identifier: Apache-2.0
//! What of the window a run has. A view of something that the robot or the
//! chosen forms of its processors do not have is not shown.
use crate::{catalog::Robot, settings::Settings, strings as s};
pub use sweepersim_engine::session::Removable;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Parts {
    /// A processor that only drives, with its console, diagram and clock.
    pub motor_controller: bool,
    /// The logic analyzer, of that processor's pins: on an emulated board and
    /// on the MCU bench.
    pub logic_analyzer: bool,
    /// The run tells the robot's own map and the path it believes.
    pub robot_map: bool,
    /// The Linux console takes what is typed.
    pub console_input: bool,
    /// The panel keys A, B and C: start, dock and spot.
    pub keys: [bool; 3],
    /// The robot's removable parts, in the order of [`Removable::ALL`].
    pub removable: [Option<Slot>; 3],
}

/// What a run has of one removable part.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Slot {
    pub fitted_at_start: bool,
    /// Its processors are told of it.
    pub settable: bool,
}

/// A removable part as a menu shows it.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Item {
    pub part: Removable,
    /// The item is checked.
    pub fitted: bool,
    pub enabled: bool,
}

pub fn label(part: Removable) -> String {
    match part {
        Removable::DustBin => s::removable_bin(),
        Removable::MopCloth => s::removable_cloth(),
        Removable::WaterTank => s::removable_tank(),
    }
}

impl Default for Parts {
    /// Before a run: everything, as no robot has been run.
    fn default() -> Self {
        Self {
            motor_controller: true,
            logic_analyzer: true,
            robot_map: true,
            console_input: true,
            keys: [true; 3],
            removable: [None; 3],
        }
    }
}

impl Parts {
    /// The map mode in effect where `chosen` is the reader's: the plain one in
    /// a run that tells no map.
    pub fn map_mode(&self, chosen: u32) -> u32 {
        if self.robot_map {
            chosen
        } else {
            0
        }
    }

    pub(crate) fn of(robot: &Robot, config: &Settings) -> Self {
        let motor_controller = robot.processors.iter().any(|p| p.role == "motion");
        let board = config.board();
        // The form of the emulated Linux's image that the settings name.
        let file = if config.linux_image.as_os_str().is_empty() {
            "boot_directory"
        } else {
            "flash_image"
        };
        let form = robot
            .processors
            .iter()
            .filter(|p| p.role != "motion")
            .flat_map(|p| &p.images)
            .find(|form| form.files.iter().any(|f| f == file))
            .filter(|_| board && !config.linux_library);
        let emulated = board && !config.linux_library;
        Self {
            removable: Removable::ALL.map(|part| {
                let &(_, fitted_at_start) = robot.removable.iter().find(|(p, _)| *p == part)?;
                Some(Slot {
                    fitted_at_start,
                    settable: emulated || part.read_by_libraries(),
                })
            }),
            motor_controller,
            logic_analyzer: motor_controller && (board || config.bench()),
            // A board's map is told by its image, a run of firmware libraries
            // by those.
            robot_map: if board || config.bench() {
                form.is_some_and(|form| form.robot_map)
            } else {
                robot.library_robot_map
            },
            console_input: board
                && (config.linux_library || form.is_some_and(|form| form.console_input)),
            keys: ["start", "dock", "spot"].map(|key| robot.buttons.iter().any(|b| b == key)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn of(robot: &str, linux_image: &str) -> Parts {
        let config = Settings {
            robot: robot.into(),
            linux_image: linux_image.into(),
            ..Settings::default()
        };
        Parts::of(
            &crate::catalog::robot(config.robot_value()).unwrap(),
            &config,
        )
    }

    #[test]
    fn a_robot_without_a_motor_controller_has_none_of_its_views() {
        let k10 = of("switchbot_k10_plus", "an-image");
        // Its image tells a map where this computer can run it.
        let robot = crate::catalog::robot("switchbot_k10_plus").unwrap();
        let runs = robot.processors.iter().any(|p| !p.images.is_empty());
        assert_eq!(
            (k10.motor_controller, k10.robot_map, k10.console_input),
            (false, runs, false)
        );
        assert_eq!(k10.keys, [true, true, false]);
        // A firmware library tells its map, and adds no motor controller.
        let library = of("switchbot_k10_plus", "");
        assert!(library.robot_map && !library.motor_controller);
        assert!(!k10.logic_analyzer && !library.logic_analyzer);
    }

    #[test]
    fn the_logic_analyzer_needs_an_emulated_board() {
        assert!(of("roborock_s50", "an-image").logic_analyzer);
        // Firmware libraries run without the MCU's pins.
        let library = of("roborock_s50", "");
        assert!(library.motor_controller && !library.logic_analyzer);
    }

    #[test]
    fn a_run_has_the_removable_parts_of_its_robot() {
        let slot = |fitted_at_start, settable| {
            Some(Slot {
                fitted_at_start,
                settable,
            })
        };
        let k10 = of("switchbot_k10_plus", "an-image");
        assert_eq!(
            k10.removable,
            [slot(true, true), slot(false, true), slot(false, true)]
        );
        // A firmware library is told of the bin alone.
        assert_eq!(
            of("switchbot_k10_plus", "").removable,
            [slot(true, true), slot(false, false), slot(false, false)]
        );
        assert_eq!(
            of("roborock_s50", "an-image").removable,
            [slot(true, true), None, None]
        );
    }

    #[test]
    fn a_map_mode_holds_only_where_the_run_tells_a_map() {
        let without = Parts {
            robot_map: false,
            ..Parts::default()
        };
        assert_eq!(without.map_mode(1), 0);
        assert_eq!(of("roborock_s50", "an-image").map_mode(1), 1);
    }

    #[test]
    fn a_board_with_two_processors_has_them_all() {
        let s50 = of("roborock_s50", "an-image");
        let has = Parts::default();
        // Where the image is of the robot's own Linux. Only the bin comes off.
        let removable = s50.removable;
        assert_eq!(s50, Parts { removable, ..has });
        assert!(s50.logic_analyzer);
        assert!(of("roborock_s50", "").robot_map, "libraries tell their map");
    }
}
