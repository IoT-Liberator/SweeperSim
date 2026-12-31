// SPDX-License-Identifier: Apache-2.0
//! The panel keys, the scanner cap's contact, the wheel drop switches and the
//! switches of the removable parts. A timed press and physical compression share the cap's contact:
//! either keeps it closed. Debounce is the guest's.
//!
//! Every method returns the contacts that the board's inputs must now show.

/// One contact of a switch or key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Contact {
    Cap,
    /// Left is 0, right 1.
    WheelDrop(usize),
    Part(Removable),
    /// KeyA, KeyB, KeyC.
    Key(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ContactState {
    pub contact: Contact,
    pub asserted: bool,
}

fn state(contact: Contact, asserted: bool) -> ContactState {
    ContactState { contact, asserted }
}

use crate::{session::Removable, tick::PER_MS};

const KEY_NAMES: [&str; 3] = ["KeyA", "KeyB", "KeyC"];

/// One momentary key press state.
#[derive(Default, Clone)]
struct KeyPress {
    release_at: Option<u64>,
    pressed: bool,
}

/// The switches' and keys' state.
#[derive(Default)]
pub struct SwitchesAndKeys {
    /// Tick at which the cap contact should be released (None = idle).
    pub release_at: Option<u64>,
    /// The physical switches survive a reset of the MCU.
    pub lifted: [bool; 2],
    pub compressed: bool,
    /// The removable parts' signals as they stand, in [`Removable::ALL`]'s
    /// order. At rest the bin is in and the mop's parts are off.
    parts: [bool; Removable::ALL.len()],
    /// True during a commanded press, independently of compression.
    pub pressed: bool,
    /// Panel key states: index 0=KeyA, 1=KeyB, 2=KeyC.
    keys: [KeyPress; 3],
    /// Name of the last key pressed (for snapshot reporting).
    pub last_key: Option<&'static str>,
    /// Total panel key presses across all keys.
    pub key_count: u32,
}

impl SwitchesAndKeys {
    pub(crate) fn cap_state(&self) -> ContactState {
        state(Contact::Cap, self.cap())
    }

    /// Close the cap's contact for `ms` virtual milliseconds. A contact
    /// that is already closed only has its deadline extended.
    pub(crate) fn press(&mut self, now: u64, ms: u64) -> Option<ContactState> {
        let started = !self.pressed;
        if started {
            self.pressed = true;
        }
        let until = now.saturating_add(ms.saturating_mul(PER_MS));
        self.release_at = Some(self.release_at.unwrap_or(now).max(until));
        started.then(|| self.cap_state())
    }

    /// Hold panel key `idx` (0=KeyA, 1=KeyB, 2=KeyC) for `ms` virtual ms.
    pub(crate) fn press_key(&mut self, idx: usize, now: u64, ms: u64) -> Option<ContactState> {
        let k = &mut self.keys[idx];
        let started = !k.pressed;
        if started {
            k.pressed = true;
            self.key_count += 1;
            self.last_key = Some(KEY_NAMES[idx]);
        }
        let until = now.saturating_add(ms.saturating_mul(PER_MS));
        k.release_at = Some(k.release_at.unwrap_or(now).max(until));
        started.then(|| state(Contact::Key(idx), true))
    }

    /// The tick at which a timed press of the cap ends.
    pub(crate) fn next_cap_release(&self) -> Option<u64> {
        self.release_at.filter(|_| self.pressed)
    }

    /// The next tick at which a panel key is let go.
    pub(crate) fn next_key_release(&self) -> Option<u64> {
        self.keys
            .iter()
            .filter(|k| k.pressed)
            .filter_map(|k| k.release_at)
            .min()
    }

    /// Release the cap contact and the panel keys whose time has come.
    pub(crate) fn advance(&mut self, now: u64) -> Vec<ContactState> {
        let mut changes = Vec::new();
        if let Some(rel) = self.release_at {
            if self.pressed && now >= rel {
                self.pressed = false;
                self.release_at = None;
                changes.push(self.cap_state());
            }
        }
        for (idx, k) in self.keys.iter_mut().enumerate() {
            if let Some(rel) = k.release_at {
                if k.pressed && now >= rel {
                    k.pressed = false;
                    k.release_at = None;
                    changes.push(state(Contact::Key(idx), false));
                }
            }
        }
        changes
    }

    pub fn cap(&self) -> bool {
        self.compressed || self.pressed
    }

    /// The bumper over the cap, as the physics finds it.
    pub(crate) fn compression(&mut self, pressed: bool) -> ContactState {
        self.compressed = pressed;
        self.cap_state()
    }

    pub(crate) fn wheel(&mut self, side: usize, lifted: bool) -> ContactState {
        self.lifted[side] = lifted;
        state(Contact::WheelDrop(side), lifted)
    }

    pub(crate) fn fit(&mut self, part: Removable, fitted: bool) -> ContactState {
        self.parts[part as usize] = part.asserted(fitted);
        self.part_state(part)
    }

    pub(crate) fn fitted(&self, part: Removable) -> bool {
        part.asserted(self.parts[part as usize])
    }

    pub(crate) fn part_state(&self, part: Removable) -> ContactState {
        state(Contact::Part(part), self.parts[part as usize])
    }

    /// The cap, the wheel drop and the bin switches as they stand, also those
    /// that have never changed.
    pub(crate) fn switches(&self) -> [ContactState; 4] {
        [
            self.cap_state(),
            state(Contact::WheelDrop(0), self.lifted[0]),
            state(Contact::WheelDrop(1), self.lifted[1]),
            self.part_state(Removable::DustBin),
        ]
    }

    /// True if any panel key is currently pressed.
    pub fn any_key_pressed(&self) -> bool {
        self.keys.iter().any(|k| k.pressed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reported_cap_follows_the_contact() {
        let mut b = SwitchesAndKeys::default();
        assert_eq!(b.compression(true), state(Contact::Cap, true));
        assert!(b.cap());
        b.press(0, 100);
        assert_eq!(b.compression(false), state(Contact::Cap, true));
        assert_eq!(b.advance(100 * PER_MS), [state(Contact::Cap, false)]);
        assert!(!b.cap());
    }

    #[test]
    fn contact_assert_and_release_timing() {
        let mut btn = SwitchesAndKeys::default();
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());

        // Assert the cap contact for 250 ms.
        assert_eq!(btn.press(0, 250), Some(state(Contact::Cap, true)));
        assert!(btn.pressed);
        assert_eq!(btn.release_at, Some(250 * PER_MS));

        assert!(btn.advance(249 * PER_MS).is_empty());
        assert!(btn.pressed);

        assert!(!btn.advance(250 * PER_MS).is_empty());
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());
    }

    #[test]
    fn extension_while_asserted() {
        let mut btn = SwitchesAndKeys::default();
        btn.press(0, 100);
        btn.press(50 * PER_MS, 200);
        assert_eq!(btn.press(60 * PER_MS, 1), None); // A shorter overlapping press must not release the first.
                                                     // New deadline = 50 + 200 ms; not yet released at 249 ms.
        assert!(btn.advance(249 * PER_MS).is_empty());
        assert!(!btn.advance(250 * PER_MS).is_empty());
    }

    #[test]
    fn a_shorter_press_of_a_held_key_does_not_let_it_go() {
        let mut btn = SwitchesAndKeys::default();
        btn.press_key(1, 0, 200);
        assert_eq!(btn.press_key(1, 10 * PER_MS, 1), None);
        assert!(btn.advance(199 * PER_MS).is_empty());
        assert_eq!(btn.advance(200 * PER_MS), [state(Contact::Key(1), false)]);
    }

    #[test]
    fn idle_then_two_contacts() {
        let mut btn = SwitchesAndKeys::default();
        // First contact event
        btn.press(0, 50);
        btn.advance(50 * PER_MS);
        assert!(!btn.pressed);
        // Second contact event
        btn.press(100 * PER_MS, 50);
        btn.advance(150 * PER_MS);
        assert!(!btn.pressed);
    }
}
