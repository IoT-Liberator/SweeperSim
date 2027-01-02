// SPDX-License-Identifier: Apache-2.0
//! Which firmware library of those a caller brings a robot is offered first.
use super::*;

/// A firmware library and what it says it is for.
pub struct ExampleFirmware {
    file: PathBuf,
    boards: Option<String>,
    processors: String,
}

/// Ask each of `libraries` what it is for, which loads it; what is no firmware
/// library is left out.
pub fn read_firmware(libraries: &[PathBuf]) -> Vec<ExampleFirmware> {
    let read = |file: &PathBuf| {
        let (boards, processors) = crate::library_runner::loaded::made_for(file)?;
        Some(ExampleFirmware {
            file: file.clone(),
            boards,
            processors,
        })
    };
    libraries.iter().filter_map(read).collect()
}

impl ExampleFirmware {
    /// Why this library is not `slot` of the robot `value` names. Nothing is
    /// said of a robot that does not load.
    pub fn fits(&self, value: &str, slot: &str) -> Result<(), sweepersim_error::Error> {
        let Ok(choice) = crate::description::resolve_value(value) else {
            return Ok(());
        };
        crate::library_runner::firmware::fits(
            &self.file.display().to_string(),
            self.boards.as_deref(),
            &self.processors,
            &choice.robot,
            slot,
        )
    }

    /// The slots of the robot `value` names that this library fills.
    pub fn slots(&self, value: &str) -> Vec<String> {
        let Ok(choice) = crate::description::resolve_value(value) else {
            return Vec::new();
        };
        let mut slots = crate::description::lanes(&choice.robot.processors);
        if slots.len() > 1 {
            slots.push(crate::description::ALL.to_string());
        }
        slots.retain(|slot| self.fits(value, slot).is_ok());
        slots
    }
}

/// Which of `libraries` a robot is offered first, by slot: one made for its
/// board that is each of its processors, else one for any board that is the
/// whole robot. Nothing is offered for a robot that does not load.
pub fn offered_firmware(value: &str, libraries: &[ExampleFirmware]) -> BTreeMap<String, PathBuf> {
    let Ok(choice) = crate::description::resolve_value(value) else {
        return BTreeMap::new();
    };
    let robot = &choice.robot;
    let lanes = crate::description::lanes(&robot.processors);
    let is = |processors: &str, name: &str| processors.split_whitespace().any(|p| p == name);
    let for_this_board = libraries.iter().find(|library| {
        let board = robot.board.as_deref().unwrap_or_default();
        library.boards.as_deref().is_some_and(|b| is(b, board))
            && lanes.iter().all(|lane| is(&library.processors, lane))
    });
    if let Some(library) = for_this_board {
        return lanes
            .iter()
            .map(|lane| (lane.clone(), library.file.clone()))
            .collect();
    }
    // With one processor, "all" is that one.
    let slot = match &lanes[..] {
        [only] => only.as_str(),
        _ => crate::description::ALL,
    };
    let whole = libraries
        .iter()
        .find(|l| l.boards.is_none() && is(&l.processors, crate::description::ALL));
    whole
        .map(|library| (slot.to_string(), library.file.clone()))
        .into_iter()
        .collect()
}
