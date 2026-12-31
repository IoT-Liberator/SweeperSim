// SPDX-License-Identifier: Apache-2.0
//! Keys, bumper switches, drop, bin and cap contacts at the S50's inputs.
//! The description's wires say the level of each. The panel keys stay
//! undriven until the firmware is ready.

use crate::{
    description::Robot,
    processor::{Point, Processor, Reading, Value},
    robot_classes::roborock_s50::wiring::pinout::Pinout,
    sensors::switches_and_keys::{Contact, ContactState, SwitchesAndKeys},
    session::Removable,
};

fn set(chip: &mut dyn Processor, at: Point, high: bool) {
    chip.set(at, Value::Level(high));
}

/// Show these contacts at the inputs.
pub(crate) fn apply(
    chip: &mut dyn Processor,
    pinout: &Pinout,
    changes: impl IntoIterator<Item = ContactState>,
) {
    for ContactState { contact, asserted } in changes {
        let (at, active_high) = match contact {
            // The board has no switch for a mop's parts.
            Contact::Part(Removable::MopCloth | Removable::WaterTank) => continue,
            Contact::Key(i) => (pinout.keys[i].point, pinout.keys[i].active_high),
            Contact::Cap => (pinout.cap.point, pinout.cap.active_high),
            Contact::WheelDrop(i) => (pinout.wheel_drop[i].point, pinout.wheel_drop[i].active_high),
            Contact::Part(Removable::DustBin) => (pinout.bin_out.point, pinout.bin_out.active_high),
        };
        set(chip, at, asserted == active_high);
    }
}

/// Explicit levels on every switch input and on the board revision straps,
/// after power-up or a reset.
pub(crate) fn restore(
    chip: &mut dyn Processor,
    pinout: &Pinout,
    robot: &Robot,
    keys: &SwitchesAndKeys,
) {
    // An open switch is a level too: an input that nothing drives reads as the
    // firmware pulls it, which can be the level of a pressed bumper.
    for at in pinout.bumpers {
        set(chip, at.point, !at.active_high);
    }
    let mut all = keys.switches().into_iter();
    apply(chip, pinout, all.next()); // the cap
    drive_revision(chip, pinout, robot);
    apply(chip, pinout, all);
}

/// The optional revision straps, sampled before the board is ready.
pub(crate) fn drive_revision(chip: &mut dyn Processor, pinout: &Pinout, robot: &Robot) {
    if let Some(code) = robot.switches.and_then(|s| s.revision) {
        for (i, at) in pinout.revision.into_iter().enumerate() {
            set(chip, at, code & (1 << i) != 0);
        }
    }
}

/// All three panel key inputs idle.
pub(crate) fn idle_keys(chip: &mut dyn Processor, pinout: &Pinout) {
    for at in pinout.keys {
        set(chip, at.point, !at.active_high);
    }
}

/// The pressed keys as their inputs show them: bit 0 Start.
pub(crate) fn pressed_keys(chip: &dyn Processor, pinout: &Pinout) -> u8 {
    pinout.keys.iter().enumerate().fold(0, |mask, (i, &at)| {
        mask | u8::from(chip.get(at.point).high() == at.active_high) << i
    })
}

pub(crate) fn set_bumper(chip: &mut dyn Processor, pinout: &Pinout, side: usize, closed: bool) {
    let at = pinout.bumpers[side];
    set(chip, at.point, closed == at.active_high);
}

/// The closed bumper switches as their inputs show them: bit 0 left.
pub(crate) fn bumpers(chip: &dyn Processor, pinout: &Pinout) -> u8 {
    pinout.bumpers.iter().enumerate().fold(0, |mask, (i, &at)| {
        mask | u8::from(chip.get(at.point).high() == at.active_high) << i
    })
}

#[cfg(test)]
mod tests;
