// SPDX-License-Identifier: Apache-2.0
//! Keys, bumper switches, drop, bin and cap contacts at the S50's inputs.
//! The panel keys are active low and stay undriven until the firmware is
//! ready; the bumper switches on PD8 (left) and PD10 (right) read high when
//! closed.

use crate::{
    robot::{Robot, Switch},
    sensors::button::{Button, Change, Contact},
};
use s50_stm32::Mcu;

/// KeyA = PD7 (Start/Clean), KeyB = PB4 (Home/Dock), KeyC = PE14 (Spot).
const KEYS: [(u32, u32); 3] = [(3, 7), (1, 4), (4, 14)];
/// The cap contact of a description without switches: PD0, active low.
const CAP: (u32, u32) = (3, 0);
const BUMPERS: [u32; 2] = [8, 10];
const PORT_D: u32 = 3;

fn drive(mcu: &Mcu, switch: Switch, asserted: bool) {
    let [port, pin] = switch.pin;
    mcu.gpio_set_input(port, pin, asserted == switch.active_high);
}

/// Show these contacts at the inputs.
pub(crate) fn apply(mcu: &Mcu, robot: &Robot, changes: impl IntoIterator<Item = Change>) {
    for Change { contact, asserted } in changes {
        match (contact, robot.switches) {
            (Contact::Key(i), _) => mcu.gpio_set_input(KEYS[i].0, KEYS[i].1, !asserted),
            (Contact::Cap, None) => mcu.gpio_set_input(CAP.0, CAP.1, !asserted),
            (Contact::Cap, Some(s)) => drive(mcu, s.cap, asserted),
            (Contact::WheelDrop(i), Some(s)) => drive(mcu, s.wheel_drop[i], asserted),
            (Contact::BinOut, Some(s)) => drive(mcu, s.bin_out, asserted),
            (Contact::WheelDrop(_) | Contact::BinOut, None) => {}
        }
    }
}

/// Explicit levels on every switch input and on the board revision straps,
/// after power-up or a reset.
pub(crate) fn restore(mcu: &Mcu, button: &Button) {
    let mut all = button.switches().into_iter();
    apply(mcu, &button.robot, all.next()); // the cap
    drive_revision(mcu, &button.robot);
    apply(mcu, &button.robot, all);
}

/// The optional PC11:PC10 straps, sampled before the board is ready.
pub(crate) fn drive_revision(mcu: &Mcu, robot: &Robot) {
    if let Some(code) = robot.switches.and_then(|s| s.revision) {
        mcu.gpio_set_input(2, 10, code & 1 != 0);
        mcu.gpio_set_input(2, 11, code & 2 != 0);
    }
}

/// All three panel key inputs idle (high).
pub(crate) fn idle_keys(mcu: &Mcu) {
    for (port, pin) in KEYS {
        mcu.gpio_set_input(port, pin, true);
    }
}

/// The pressed keys as their inputs show them: bit 0 KeyA.
pub(crate) fn pressed_keys(mcu: &Mcu) -> u8 {
    KEYS.iter()
        .enumerate()
        .fold(0, |mask, (i, &(port, pin))| mask | u8::from(!mcu.gpio_read_input(port, pin)) << i)
}

pub(crate) fn set_bumper(mcu: &Mcu, side: usize, closed: bool) {
    mcu.gpio_set_input(PORT_D, BUMPERS[side], closed);
}

/// The closed bumper switches as their inputs show them: bit 0 left.
pub(crate) fn bumpers(mcu: &Mcu) -> u8 {
    BUMPERS
        .iter()
        .enumerate()
        .fold(0, |mask, (i, &pin)| mask | u8::from(mcu.gpio_read_input(PORT_D, pin)) << i)
}

#[cfg(test)]
mod tests;
