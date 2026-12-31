// SPDX-License-Identifier: Apache-2.0
//! Which sets of processors a robot may run with: the only rules. The
//! description says which processors there are and how tightly they are
//! coupled; a refused set gets one sentence and a code that does not change.

use super::{ProcessorSpec, Robot, Role};
use crate::messages::{Message, Term};
use crate::processor::stm32f103;
use crate::session::ImageForm;
use std::collections::BTreeMap;

/// The kind of what fills a processor slot, without its path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageKind {
    /// An image that the emulated chip runs.
    Image,
    /// A library in place of one processor of the emulated board.
    RegisterLibrary,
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
pub(crate) fn board_refusal() -> String {
    Message::ProcessorBoardNotEmulated.text()
}

/// Why `robot`'s sets hold firmware libraries only, where they do: a wired
/// board whose processor this computer cannot virtualise says that, any other
/// that its board is not emulated.
pub(crate) fn libraries_only(robot: &Robot) -> Option<String> {
    let virtualised = |p: &&ProcessorSpec| known(&p.chip).is_some_and(|c| c.virtualised);
    (!emulated(robot)).then(|| {
        let refused = slots(&robot.processors)
            .into_iter()
            .filter(virtualised)
            .find_map(|p| can_emulate(p).err());
        refused
            .filter(|_| board_wired(robot))
            .map_or_else(board_refusal, |refusal| refusal.detail)
    })
}

/// What is known of a chip: the one table that names chips.
struct Chip {
    core: Option<&'static str>,
    linux: bool,
    /// The forms of its image; none where it cannot be emulated here.
    images: &'static [ImageForm],
    /// It runs on the computer's own cores, where they can.
    virtualised: bool,
}

const MCU_IMAGES: &[ImageForm] = &[ImageForm {
    files: &["flash"],
    ..FORM
}];
/// The vendor software of the R16's board tells its map and takes commands.
const R16_IMAGES: &[ImageForm] = &[
    ImageForm {
        files: &["boot_directory", "kernel"],
        map_saving: true,
        robot_map: true,
        console_input: true,
        ..FORM
    },
    ImageForm {
        files: &["flash_image"],
        warning: Some(Message::ImageChanges),
        robot_map: true,
        console_input: true,
        ..FORM
    },
];

/// The mapping program of the RK3308's board has its map read from memory.
const RK3308_IMAGES: &[ImageForm] = &[ImageForm {
    files: &["flash_image"],
    warning: Some(Message::ImageChanges),
    robot_map: true,
    ..FORM
}];

/// A form that adds nothing to its files.
const FORM: ImageForm = ImageForm {
    files: &[],
    warning: None,
    map_saving: false,
    robot_map: false,
    console_input: false,
};

/// Firmware libraries tell their map and path on their console.
pub(crate) const LIBRARIES_TELL_THE_MAP: bool = true;

/// Whether this computer's processor can run an ARM64 guest itself. Its
/// permission to do so is found out when the guest starts.
pub(crate) fn virtualises_arm64() -> bool {
    use sweepersim_cpu::{probe_host, select, Choice, Guest};
    select(Choice::Virtualize, Guest::Aarch64, probe_host(true)).is_ok()
}

fn known(chip: &str) -> Option<Chip> {
    let (core, linux, images, virtualised): (_, _, &[ImageForm], _) = match chip {
        "STM32F103" => (Some(stm32f103::CORE), false, MCU_IMAGES, false),
        "Allwinner R16" => (Some("Cortex-A7"), true, R16_IMAGES, false),
        "RK3308" => (
            Some("Cortex-A35"),
            true,
            if virtualises_arm64() {
                RK3308_IMAGES
            } else {
                &[]
            },
            true,
        ),
        other if other.starts_with("STM32") => (None, false, &[], false),
        _ => return None,
    };
    Some(Chip {
        core,
        linux,
        images,
        virtualised,
    })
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
    processor
        .linux
        .then_some(true)
        .or_else(|| known(&processor.chip).map(|c| c.linux))
}

/// Whether the motion processor also runs alone on the emulated board, the
/// other slot left empty.
pub(crate) fn motion_alone(robot: &Robot) -> Result<(), Refusal> {
    let motion = slots(&robot.processors)
        .into_iter()
        .find(|p| p.role == Role::Motion);
    let Some(motion) = motion.filter(|_| board_wired(robot)) else {
        return refuse("board_not_emulated", board_refusal());
    };
    can_emulate(motion)
}

fn can_emulate(processor: &ProcessorSpec) -> Result<(), Refusal> {
    if !image_forms(&processor.chip).is_empty() {
        return Ok(());
    }
    let processor_name = sentence(the(processor));
    let (processor, chip) = (&processor_name, &processor.chip);
    if known(chip).is_some_and(|c| c.virtualised) {
        return refuse(
            "no_virtualisation",
            Message::ProcessorNotVirtualised { processor, chip }.text(),
        );
    }
    refuse(
        "chip_not_emulated",
        Message::ProcessorChipNotEmulated { processor, chip }.text(),
    )
}

/// Whether any set of this robot's processors runs on an emulated board.
pub(crate) fn emulated(robot: &Robot) -> bool {
    choices(robot)
        .iter()
        .any(|set| set.values().any(|kind| *kind != ImageKind::FirmwareLibrary))
}

/// Whether the engine has the wiring of this robot's board.
pub(crate) fn board_wired(robot: &Robot) -> bool {
    crate::robot_classes::class_of(robot.board.as_deref()).emulated
        && (robot.slot(Role::Both).is_some()
            || robot.slot(Role::Navigation).is_some() && robot.slot(Role::Motion).is_some())
}

/// The names of the processor slots: the navigating one, then the motion one.
pub(crate) fn lanes(processors: &[ProcessorSpec]) -> Vec<String> {
    slots(processors)
        .into_iter()
        .map(|p| p.name.clone())
        .collect()
}

/// The processors a session fills, in that order.
fn slots(processors: &[ProcessorSpec]) -> Vec<&ProcessorSpec> {
    let mut slots: Vec<_> = processors
        .iter()
        .filter(|p| p.role != Role::Neither)
        .collect();
    slots.sort_by_key(|p| !p.navigates());
    slots
}

/// What a processor is called: never after its role.
fn word(processor: &ProcessorSpec) -> Option<&'static str> {
    runs_linux(processor).map(|linux| if linux { Term::LinuxCpu } else { Term::Mcu }.text())
}

/// The processor in a sentence.
fn the(processor: &ProcessorSpec) -> String {
    match word(processor) {
        Some(word) => Message::ProcessorNamed { processor: word }.text(),
        None => Message::ProcessorUnnamed {
            slot: &processor.name,
        }
        .text(),
    }
}

/// The processor with its slot.
fn with_slot(processor: &ProcessorSpec) -> String {
    match word(processor) {
        Some(word) => Message::ProcessorNamedSlot {
            processor: word,
            slot: &processor.name,
        }
        .text(),
        None => the(processor),
    }
}

fn sentence(mut text: String) -> String {
    text[..1].make_ascii_uppercase();
    text
}

fn refuse(code: &'static str, detail: impl Into<String>) -> Result<(), Refusal> {
    Err(Refusal {
        code,
        detail: detail.into(),
    })
}

/// In place of the slots: one firmware library that is the whole robot.
pub const ALL: &str = "all";

/// Whether `robot` may run with `filled`, a kind for each filled slot.
pub fn check(robot: &Robot, filled: &BTreeMap<&str, ImageKind>) -> Result<(), Refusal> {
    let slots = slots(&robot.processors);
    if let [_, motion] = slots[..] {
        let alone =
            filled.len() == 1 && filled.get(motion.name.as_str()) == Some(&ImageKind::Image);
        if alone && motion_alone(robot).is_ok() {
            return Ok(());
        }
    }
    if filled.len() == 1 && filled.get(ALL) == Some(&ImageKind::FirmwareLibrary) {
        return Ok(());
    }
    if filled.len() > 1 && filled.contains_key(ALL) {
        return refuse("processor_slots", Message::ProcessorAllAlone.text());
    }
    if let Some(name) = filled
        .keys()
        .find(|name| !slots.iter().any(|p| p.name == **name))
    {
        let message = if robot.processors.iter().any(|p| p.name == *name) {
            Message::ProcessorSlotIdle { slot: name }.text()
        } else {
            let names: Vec<_> = slots.iter().map(|p| p.name.as_str()).collect();
            Message::ProcessorSlotUnknown {
                slot: name,
                slots: &names.join(", "),
            }
            .text()
        };
        return refuse("processor_slots", message);
    }
    if let Some(missing) = slots.iter().find(|p| !filled.contains_key(p.name.as_str())) {
        return refuse(
            "processor_missing",
            Message::ProcessorMissing {
                processor: &with_slot(missing),
            }
            .text(),
        );
    }
    let libraries = filled
        .values()
        .filter(|k| **k == ImageKind::FirmwareLibrary)
        .count();
    if libraries == filled.len() {
        return Ok(());
    }
    if libraries != 0 {
        return refuse(
            "mixed_firmware_library",
            Message::ProcessorMixedFirmwareLibrary.text(),
        );
    }
    if !board_wired(robot) {
        return refuse("board_not_emulated", board_refusal());
    }
    let registers = filled.values().any(|k| *k == ImageKind::RegisterLibrary);
    if registers && !crate::robot_classes::class_of(robot.board.as_deref()).register_libraries {
        return refuse(
            "no_register_library",
            Message::ProcessorNoRegisterLibrary.text(),
        );
    }
    for processor in &slots {
        if filled.get(processor.name.as_str()) == Some(&ImageKind::Image) {
            can_emulate(processor)?;
        }
    }
    let mixed = filled.values().any(|k| *k == ImageKind::Image)
        && filled.values().any(|k| *k == ImageKind::RegisterLibrary);
    if !mixed || robot.tightly_coupled == Some(false) {
        return Ok(());
    }
    // Mixed kinds need two processors.
    let (first, second) = (the(slots[0]), the(slots[1]));
    let message = match robot.tightly_coupled {
        Some(_) => Message::ProcessorCoupled {
            first: &sentence(first),
            second: &second,
        }
        .text(),
        None => Message::ProcessorCouplingUnknown {
            first: &first,
            second: &second,
        }
        .text(),
    };
    refuse("tightly_coupled", message)
}

/// Every set that [`check`] accepts.
pub fn choices(robot: &Robot) -> Vec<BTreeMap<&str, ImageKind>> {
    use ImageKind::*;
    let mut sets = vec![BTreeMap::new()];
    for processor in slots(&robot.processors) {
        sets = sets
            .into_iter()
            .flat_map(|set: BTreeMap<&str, ImageKind>| {
                [Image, RegisterLibrary, FirmwareLibrary].map(|kind| {
                    let mut set = set.clone();
                    set.insert(processor.name.as_str(), kind);
                    set
                })
            })
            .collect();
    }
    sets.retain(|set| check(robot, set).is_ok());
    // With one processor, "all" is that one.
    if let [_, motion] = slots(&robot.processors)[..] {
        sets.push(BTreeMap::from([(ALL, FirmwareLibrary)]));
        if motion_alone(robot).is_ok() {
            sets.push(BTreeMap::from([(motion.name.as_str(), Image)]));
        }
    }
    sets
}

#[cfg(test)]
mod tests;
