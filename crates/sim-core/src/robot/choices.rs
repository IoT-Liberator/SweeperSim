// SPDX-License-Identifier: Apache-2.0
//! Which sets of processors a robot may run with: the only rules. The
//! description says which processors there are and how tightly they are
//! coupled; a refused set gets one sentence and a code that does not change.

use super::{ProcessorSpec, Robot, Role};
use std::collections::BTreeMap;

/// The kind of what fills a processor slot, without its path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageKind {
    /// An image that the emulated chip runs.
    Image,
    /// A library in place of one processor of the emulated board.
    ProcessorLibrary,
    /// Firmware built for this computer, without any emulated chip.
    FirmwareLibrary,
}

/// Why a set of processors is refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Refusal {
    pub code: &'static str,
    pub detail: String,
}

/// The chips this computer can emulate: the one place that says so.
fn can_emulate(chip: &str) -> bool {
    matches!(chip, "STM32F103" | "Allwinner R16")
}

/// Whether the engine has the wiring of this robot's board.
pub(crate) fn board_wired(robot: &Robot) -> bool {
    robot.board.as_deref() == Some("s50_mainboard")
        && [robot.slot(Role::Navigation), robot.slot(Role::Motion)] == [Some("ap"), Some("mcu")]
}

/// The names of the processor slots: the navigating one, then the motion one.
pub(crate) fn lanes(processors: &[ProcessorSpec]) -> Vec<String> {
    slots(processors).into_iter().map(|p| p.name.clone()).collect()
}

/// The processors a session fills, in that order.
fn slots(processors: &[ProcessorSpec]) -> Vec<&ProcessorSpec> {
    let mut slots: Vec<_> = processors.iter().filter(|p| p.role != Role::Neither).collect();
    slots.sort_by_key(|p| !p.navigates());
    slots
}

fn word(processor: &ProcessorSpec) -> &'static str {
    match processor.role {
        Role::Navigation | Role::Both => "Linux CPU",
        Role::Motion => "MCU",
        Role::Neither => "processor",
    }
}

fn refuse(code: &'static str, detail: impl Into<String>) -> Result<(), Refusal> {
    Err(Refusal { code, detail: detail.into() })
}

/// Whether `robot` may run with `filled`, a kind for each filled slot.
pub fn check(robot: &Robot, filled: &BTreeMap<&str, ImageKind>) -> Result<(), Refusal> {
    let slots = slots(&robot.processors);
    let known = filled.keys().all(|name| slots.iter().any(|p| p.name == *name));
    if !known || slots.iter().any(|p| !p.optional && !filled.contains_key(p.name.as_str())) {
        let list: Vec<_> = slots.iter().map(|p| format!("{} ({})", p.name, word(p))).collect();
        return refuse(
            "processor_slots",
            format!("Fill these processors of the robot, and no others: {}.", list.join(", ")),
        );
    }
    let libraries = filled.values().filter(|k| **k == ImageKind::FirmwareLibrary).count();
    if libraries == filled.len() {
        return Ok(());
    }
    if libraries != 0 {
        return refuse(
            "mixed_firmware_library",
            "A firmware library stands in for the whole robot: give one for every processor or for none.",
        );
    }
    if !board_wired(robot) {
        return refuse("board_not_emulated", "This robot's board cannot be emulated: it runs firmware libraries only.");
    }
    for processor in &slots {
        if filled.get(processor.name.as_str()) == Some(&ImageKind::Image) && !can_emulate(&processor.chip) {
            let (word, chip) = (word(processor), &processor.chip);
            return refuse(
                "chip_not_emulated",
                format!("The {word} chip ({chip}) cannot be emulated here: give that processor a library."),
            );
        }
    }
    let mixed = filled.values().any(|k| *k == ImageKind::Image)
        && filled.values().any(|k| *k == ImageKind::ProcessorLibrary);
    match (mixed, robot.tightly_coupled) {
        (true, Some(true)) => refuse(
            "tightly_coupled",
            "The Linux CPU and the MCU of this robot are tightly coupled: emulate both or give both a library.",
        ),
        (true, None) => refuse(
            "tightly_coupled",
            "It is not known how tightly the Linux CPU and the MCU of this robot are coupled: emulate both or give both a library.",
        ),
        _ => Ok(()),
    }
}

/// Every set that [`check`] accepts.
pub fn choices(robot: &Robot) -> Vec<BTreeMap<&str, ImageKind>> {
    use ImageKind::*;
    let mut sets = vec![BTreeMap::new()];
    for processor in slots(&robot.processors) {
        sets = sets
            .into_iter()
            .flat_map(|set: BTreeMap<&str, ImageKind>| {
                let absent = processor.optional.then(|| set.clone());
                [Image, ProcessorLibrary, FirmwareLibrary]
                    .map(|kind| {
                        let mut set = set.clone();
                        set.insert(processor.name.as_str(), kind);
                        set
                    })
                    .into_iter()
                    .chain(absent)
            })
            .collect();
    }
    sets.retain(|set| check(robot, set).is_ok());
    sets
}

#[cfg(test)]
mod tests;
