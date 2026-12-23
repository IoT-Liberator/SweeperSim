// SPDX-License-Identifier: Apache-2.0
//! Which sets of processors a robot may run with: the only rules. The
//! description says which processors there are and how tightly they are
//! coupled; a refused set gets one sentence and a code that does not change.

use super::{ProcessorSpec, Robot, Role};
use crate::session::ImageForm;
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

/// Why a robot whose board has no wiring here takes firmware libraries only.
pub(crate) const BOARD_REFUSAL: &str = "This robot's board cannot be emulated: it runs firmware libraries only.";

/// What is known of a chip: the one table that names chips.
struct Chip {
    core: Option<&'static str>,
    linux: bool,
    /// The forms of its image; none where it cannot be emulated here.
    images: &'static [ImageForm],
}

const MCU_IMAGES: &[ImageForm] = &[ImageForm { files: &["flash"], warning: None, map_saving: false }];
const R16_IMAGES: &[ImageForm] = &[
    ImageForm { files: &["boot_directory", "kernel"], warning: None, map_saving: true },
    ImageForm {
        files: &["flash_image"],
        warning: Some("The robot probably changes this file. Keep a backup of the original image."),
        map_saving: false,
    },
];

fn known(chip: &str) -> Option<Chip> {
    let (core, linux, images): (_, _, &[ImageForm]) = match chip {
        "STM32F103" => (Some("Cortex-M3"), false, MCU_IMAGES),
        "Allwinner R16" => (Some("Cortex-A7"), true, R16_IMAGES),
        "RK3308" => (Some("Cortex-A35"), true, &[]),
        other if other.starts_with("STM32") => (None, false, &[]),
        _ => return None,
    };
    Some(Chip { core, linux, images })
}

pub(crate) fn core(chip: &str) -> Option<&'static str> {
    known(chip).and_then(|c| c.core)
}

/// The forms of the image an emulated chip runs.
pub(crate) fn image_forms(chip: &str) -> &'static [ImageForm] {
    known(chip).map_or(&[], |c| c.images)
}

/// Whether the processor runs Linux, where the description or the chip tells.
pub(crate) fn runs_linux(processor: &ProcessorSpec) -> Option<bool> {
    processor.linux.then_some(true).or_else(|| known(&processor.chip).map(|c| c.linux))
}

/// Whether the motion processor also runs alone on the emulated board.
pub(crate) fn bench(robot: &Robot) -> Result<(), Refusal> {
    let motion = slots(&robot.processors).into_iter().find(|p| p.role == Role::Motion);
    let Some(motion) = motion.filter(|_| board_wired(robot)) else {
        return refuse("board_not_emulated", BOARD_REFUSAL);
    };
    can_emulate(motion)
}

fn can_emulate(processor: &ProcessorSpec) -> Result<(), Refusal> {
    if !image_forms(&processor.chip).is_empty() {
        return Ok(());
    }
    let chip = &processor.chip;
    refuse(
        "chip_not_emulated",
        sentence(format!("{} cannot be emulated here (chip {chip}): give it a processor library.", the(processor))),
    )
}

/// Whether any set of this robot's processors runs on an emulated board.
pub(crate) fn emulated(robot: &Robot) -> bool {
    choices(robot).iter().any(|set| set.values().any(|kind| *kind != ImageKind::FirmwareLibrary))
}

/// Whether the engine has the wiring of this robot's board.
pub(crate) fn board_wired(robot: &Robot) -> bool {
    robot.board.as_deref() == Some("s50_mainboard")
        && robot.slot(Role::Navigation).is_some()
        && robot.slot(Role::Motion).is_some()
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

/// What a processor is called: never after its role.
fn word(processor: &ProcessorSpec) -> Option<&'static str> {
    runs_linux(processor).map(|linux| if linux { "Linux CPU" } else { "MCU" })
}

/// The processor in a sentence.
fn the(processor: &ProcessorSpec) -> String {
    word(processor).map_or_else(|| format!("processor {}", processor.name), |word| format!("the {word}"))
}

/// The processor with its slot.
fn with_slot(processor: &ProcessorSpec) -> String {
    let slot = word(processor).map(|_| format!(" (slot {})", processor.name));
    the(processor) + &slot.unwrap_or_default()
}

fn sentence(mut text: String) -> String {
    text[..1].make_ascii_uppercase();
    text
}

fn refuse(code: &'static str, detail: impl Into<String>) -> Result<(), Refusal> {
    Err(Refusal { code, detail: detail.into() })
}

/// Whether `robot` may run with `filled`, a kind for each filled slot.
pub fn check(robot: &Robot, filled: &BTreeMap<&str, ImageKind>) -> Result<(), Refusal> {
    let slots = slots(&robot.processors);
    if let Some(name) = filled.keys().find(|name| !slots.iter().any(|p| p.name == **name)) {
        let detail = if robot.processors.iter().any(|p| p.name == *name) {
            format!("Nothing runs on processor {name} yet: leave it empty.")
        } else {
            let names: Vec<_> = slots.iter().map(|p| p.name.as_str()).collect();
            format!("The robot has no processor {name}. Its processors: {}.", names.join(", "))
        };
        return refuse("processor_slots", detail);
    }
    if let Some(missing) = slots.iter().find(|p| !filled.contains_key(p.name.as_str())) {
        return refuse("processor_missing", format!("Nothing is given for {}.", with_slot(missing)));
    }
    let libraries = filled.values().filter(|k| **k == ImageKind::FirmwareLibrary).count();
    if libraries == filled.len() {
        return Ok(());
    }
    if libraries != 0 {
        return refuse(
            "mixed_firmware_library",
            "Firmware libraries cannot be combined with emulated processors or processor libraries: use them for every processor or for none.",
        );
    }
    if !board_wired(robot) {
        return refuse("board_not_emulated", BOARD_REFUSAL);
    }
    for processor in &slots {
        if filled.get(processor.name.as_str()) == Some(&ImageKind::Image) {
            can_emulate(processor)?;
        }
    }
    let mixed = filled.values().any(|k| *k == ImageKind::Image)
        && filled.values().any(|k| *k == ImageKind::ProcessorLibrary);
    if !mixed || robot.tightly_coupled == Some(false) {
        return Ok(());
    }
    let pair = slots.iter().map(|p| the(p)).collect::<Vec<_>>().join(" and ");
    let same = "emulate both or give both a processor library.";
    refuse(
        "tightly_coupled",
        match robot.tightly_coupled {
            Some(_) => sentence(format!("{pair} of this robot must run the same way, because they are tightly coupled: {same}")),
            None => format!("It is not known how tightly {pair} of this robot are coupled, so they must run the same way: {same}"),
        },
    )
}

/// Every set that [`check`] accepts.
pub fn choices(robot: &Robot) -> Vec<BTreeMap<&str, ImageKind>> {
    use ImageKind::*;
    let mut sets = vec![BTreeMap::new()];
    for processor in slots(&robot.processors) {
        sets = sets
            .into_iter()
            .flat_map(|set: BTreeMap<&str, ImageKind>| {
                [Image, ProcessorLibrary, FirmwareLibrary].map(|kind| {
                    let mut set = set.clone();
                    set.insert(processor.name.as_str(), kind);
                    set
                })
            })
            .collect();
    }
    sets.retain(|set| check(robot, set).is_ok());
    sets
}

#[cfg(test)]
mod tests;
