// SPDX-License-Identifier: Apache-2.0
//! The panel keys, the scanner cap's contact, the wheel drop switches and the
//! bin switch. A timed press and physical compression share the cap's contact:
//! either keeps it closed. Debounce is the guest's.
//!
//! Every method returns the contacts that the board's inputs must now show.

/// One contact of a switch or key.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Contact {
    Cap,
    /// Left is 0, right 1.
    WheelDrop(usize),
    BinOut,
    /// KeyA, KeyB, KeyC.
    Key(usize),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Change {
    pub contact: Contact,
    pub asserted: bool,
}

fn change(contact: Contact, asserted: bool) -> Change {
    Change { contact, asserted }
}

use crate::tick::PER_MS;

const KEY_NAMES: [&str; 3] = ["KeyA", "KeyB", "KeyC"];

/// One momentary key press state.
#[derive(Default, Clone)]
struct KeyPress {
    release_at: Option<u64>,
    pressed: bool,
    count: u32,
}

/// Pending cap contact and panel key presses.
pub struct Button {
    pub(crate) robot: std::sync::Arc<crate::robot::Robot>,
    /// Tick at which the cap contact should be released (None = idle).
    pub release_at: Option<u64>,
    /// The physical switches survive a reset of the MCU.
    pub lifted: [bool; 2],
    pub compressed: bool,
    pub bin_removed: bool,
    /// True during a commanded press, independently of compression.
    pub pressed: bool,
    /// Total number of cap contact events that have been started.
    pub count: u32,
    /// Panel key states: index 0=KeyA, 1=KeyB, 2=KeyC.
    keys: [KeyPress; 3],
    /// Name of the last key pressed (for snapshot reporting).
    pub last_key: Option<&'static str>,
    /// Total panel key presses across all keys.
    pub key_count: u32,
}

#[cfg(test)]
impl Default for Button {
    fn default() -> Self {
        Self::for_robot(crate::robot::s50().clone())
    }
}

impl Button {
    pub(crate) fn for_robot(robot: std::sync::Arc<crate::robot::Robot>) -> Self {
        Self {
            release_at: Default::default(),
            lifted: Default::default(),
            compressed: Default::default(),
            bin_removed: Default::default(),
            pressed: Default::default(),
            count: Default::default(),
            keys: Default::default(),
            last_key: Default::default(),
            key_count: Default::default(),
            robot,
        }
    }

    fn cap_change(&self) -> Change {
        change(Contact::Cap, self.cap())
    }

    /// Close the cap's contact for `ms` virtual milliseconds. A contact
    /// that is already closed only has its deadline extended.
    pub(crate) fn press(&mut self, now: u64, ms: u64) -> Option<Change> {
        let started = !self.pressed;
        if started {
            self.pressed = true;
            self.count += 1;
        }
        let until = now.saturating_add(ms.saturating_mul(PER_MS));
        self.release_at = Some(self.release_at.unwrap_or(now).max(until));
        started.then(|| self.cap_change())
    }

    /// Hold panel key `idx` (0=KeyA, 1=KeyB, 2=KeyC) for `ms` virtual ms.
    pub(crate) fn press_key(&mut self, idx: usize, now: u64, ms: u64) -> Option<Change> {
        let k = &mut self.keys[idx];
        let started = !k.pressed;
        if started {
            k.pressed = true;
            k.count += 1;
            self.key_count += 1;
            self.last_key = Some(KEY_NAMES[idx]);
        }
        k.release_at = Some(now + ms * PER_MS);
        started.then(|| change(Contact::Key(idx), true))
    }

    /// Release the cap contact and the panel keys whose time has come.
    pub(crate) fn advance(&mut self, now: u64) -> Vec<Change> {
        let mut changes = Vec::new();
        if let Some(rel) = self.release_at {
            if self.pressed && now >= rel {
                self.pressed = false;
                self.release_at = None;
                changes.push(self.cap_change());
            }
        }
        for (idx, k) in self.keys.iter_mut().enumerate() {
            if let Some(rel) = k.release_at {
                if k.pressed && now >= rel {
                    k.pressed = false;
                    k.release_at = None;
                    changes.push(change(Contact::Key(idx), false));
                }
            }
        }
        changes
    }

    pub fn cap(&self) -> bool {
        self.compressed || self.pressed
    }

    /// The bumper over the cap, as the physics finds it.
    pub(crate) fn compression(&mut self, pressed: bool) -> Change {
        self.compressed = pressed && self.robot.switches.is_some();
        self.cap_change()
    }

    pub(crate) fn wheel(&mut self, side: usize, lifted: bool) -> Option<Change> {
        self.robot.switches?;
        self.lifted[side] = lifted;
        Some(change(Contact::WheelDrop(side), lifted))
    }

    pub(crate) fn bin(&mut self, removed: bool) -> Option<Change> {
        self.robot.switches?;
        self.bin_removed = removed;
        Some(change(Contact::BinOut, removed))
    }

    /// Every switch as it stands, also those that have never changed.
    pub(crate) fn switches(&self) -> Vec<Change> {
        let mut all = vec![self.cap_change()];
        if self.robot.switches.is_some() {
            all.extend([
                change(Contact::WheelDrop(0), self.lifted[0]),
                change(Contact::WheelDrop(1), self.lifted[1]),
                change(Contact::BinOut, self.bin_removed),
            ]);
        }
        all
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
        let mut b = Button::default();
        let wired = b.robot.switches.is_some();
        assert_eq!(b.compression(true), change(Contact::Cap, wired));
        assert_eq!(b.cap(), wired);
        b.press(0, 100);
        assert_eq!(b.compression(false), change(Contact::Cap, true));
        assert_eq!(b.advance(100 * PER_MS), [change(Contact::Cap, false)]);
        assert!(!b.cap());
    }

    #[test]
    fn contact_assert_and_release_timing() {
        let mut btn = Button::default();
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());

        // Assert the cap contact for 250 ms.
        assert_eq!(btn.press(0, 250), Some(change(Contact::Cap, true)));
        assert!(btn.pressed);
        assert_eq!(btn.count, 1);
        assert_eq!(btn.release_at, Some(250 * PER_MS));

        assert!(btn.advance(249 * PER_MS).is_empty());
        assert!(btn.pressed);

        assert!(!btn.advance(250 * PER_MS).is_empty());
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());
    }

    #[test]
    fn extension_while_asserted() {
        let mut btn = Button::default();
        btn.press(0, 100);
        assert_eq!(btn.count, 1);
        btn.press(50 * PER_MS, 200);
        assert_eq!(btn.press(60 * PER_MS, 1), None); // A shorter overlapping press must not release the first.
        assert_eq!(btn.count, 1); // count stays 1 (already asserted)
        // New deadline = 50 + 200 ms; not yet released at 249 ms.
        assert!(btn.advance(249 * PER_MS).is_empty());
        assert!(!btn.advance(250 * PER_MS).is_empty());
    }

    #[test]
    fn idle_then_two_contacts() {
        let mut btn = Button::default();
        // First contact event
        btn.press(0, 50);
        assert_eq!(btn.count, 1);
        btn.advance(50 * PER_MS);
        assert!(!btn.pressed);
        // Second contact event
        btn.press(100 * PER_MS, 50);
        assert_eq!(btn.count, 2);
        btn.advance(150 * PER_MS);
        assert!(!btn.pressed);
    }
}
