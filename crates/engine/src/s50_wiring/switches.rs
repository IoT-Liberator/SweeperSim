// SPDX-License-Identifier: Apache-2.0
//! Keys, bumper switches, drop, bin and cap contacts at the S50's inputs.
//! The panel keys are active low and stay undriven until the firmware is
//! ready; the bumper switches read high when closed.

use crate::{
    robot::{Robot, Switch},
    s50_wiring::pinout::{Pin, Pinout},
    sensors::button::{Button, Change, Contact},
};
use s50_stm32::Mcu;

fn set(mcu: &Mcu, at: Pin, high: bool) {
    mcu.gpio_set_input(at.port, at.pin, high);
}

fn drive(mcu: &Mcu, switch: Switch, asserted: bool) {
    let [port, pin] = switch.pin;
    mcu.gpio_set_input(port, pin, asserted == switch.active_high);
}

/// Show these contacts at the inputs.
pub(crate) fn apply(mcu: &Mcu, pinout: &Pinout, robot: &Robot, changes: impl IntoIterator<Item = Change>) {
    for Change { contact, asserted } in changes {
        match (contact, robot.switches) {
            (Contact::Key(i), _) => set(mcu, pinout.keys[i], !asserted),
            (Contact::Cap, None) => {
                if let Some(at) = pinout.cap_contact {
                    set(mcu, at, !asserted);
                }
            }
            (Contact::Cap, Some(s)) => drive(mcu, s.cap, asserted),
            (Contact::WheelDrop(i), Some(s)) => drive(mcu, s.wheel_drop[i], asserted),
            (Contact::BinOut, Some(s)) => drive(mcu, s.bin_out, asserted),
            (Contact::WheelDrop(_) | Contact::BinOut, None) => {}
        }
    }
}

/// Explicit levels on every switch input and on the board revision straps,
/// after power-up or a reset.
pub(crate) fn restore(mcu: &Mcu, pinout: &Pinout, button: &Button) {
    let mut all = button.switches().into_iter();
    apply(mcu, pinout, &button.robot, all.next()); // the cap
    drive_revision(mcu, pinout, &button.robot);
    apply(mcu, pinout, &button.robot, all);
}

/// The optional revision straps, sampled before the board is ready.
pub(crate) fn drive_revision(mcu: &Mcu, pinout: &Pinout, robot: &Robot) {
    if let Some(code) = robot.switches.and_then(|s| s.revision) {
        for (i, at) in pinout.revision.into_iter().enumerate() {
            set(mcu, at, code & (1 << i) != 0);
        }
    }
}

/// All three panel key inputs idle (high).
pub(crate) fn idle_keys(mcu: &Mcu, pinout: &Pinout) {
    for at in pinout.keys {
        set(mcu, at, true);
    }
}

/// The pressed keys as their inputs show them: bit 0 Start.
pub(crate) fn pressed_keys(mcu: &Mcu, pinout: &Pinout) -> u8 {
    pinout.keys.iter()
        .enumerate()
        .fold(0, |mask, (i, at)| mask | u8::from(!mcu.gpio_read_input(at.port, at.pin)) << i)
}

pub(crate) fn set_bumper(mcu: &Mcu, pinout: &Pinout, side: usize, closed: bool) {
    set(mcu, pinout.bumpers[side], closed);
}

/// The closed bumper switches as their inputs show them: bit 0 left.
pub(crate) fn bumpers(mcu: &Mcu, pinout: &Pinout) -> u8 {
    pinout.bumpers.iter()
        .enumerate()
        .fold(0, |mask, (i, at)| mask | u8::from(mcu.gpio_read_input(at.port, at.pin)) << i)
}

#[cfg(test)]
mod tests;
