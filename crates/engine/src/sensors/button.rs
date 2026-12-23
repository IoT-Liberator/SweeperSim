// SPDX-License-Identifier: Apache-2.0
//! LDS bumper contact on PD0 (active-low, idle-high).
//!
//! A timed press and physical compression share one contact. Either
//! keeps it asserted. Debounce belongs to the guest on all four switches.
//!
//! Panel buttons (active-low, STM32F103):
//!   KeyA = PD7  (port 3, pin 7)  — Start/Clean
//!   KeyB = PB4  (port 1, pin 4)  — Home/Dock
//!   KeyC = PE14 (port 4, pin 14) — Spot Clean
//! The bench releases the panel keys when the MCU reports ready.
//! A momentary press drives the pin low for the requested virtual ms, then
//! releases high.  "button 250" presses KeyA; "key A|B|C 250" is explicit.
use s50_stm32::Mcu;

use crate::tick::PER_MS;

/// Port D = 3.  Pin 0.
const LDS_PORT: u32 = 3;
const LDS_PIN: u32 = 0;

/// KeyA = PD7, KeyB = PB4, KeyC = PE14.
pub(crate) const KEY_PINS: [(u32, u32); 3] = [(3, 7), (1, 4), (4, 14)];
const KEY_NAMES: [&str; 3] = ["KeyA", "KeyB", "KeyC"];

/// One momentary key press state.
#[derive(Default, Clone)]
struct KeyPress {
    release_at: Option<u64>,
    pressed: bool,
    count: u32,
}

/// Pending LDS bumper contact and panel key presses.
pub struct Button {
    pub(crate) robot: std::sync::Arc<crate::robot::Robot>,
    /// Tick at which the LDS contact should be released (None = idle).
    pub release_at: Option<u64>,
    /// The physical switches survive a reset of the MCU.
    pub lifted: [bool; 2],
    pub compressed: bool,
    pub bin_removed: bool,
    /// True during a commanded press, independently of compression.
    pub pressed: bool,
    /// Total number of LDS contact events that have been started.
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

    /// Assert the LDS bumper contact for `ms` virtual milliseconds.
    /// If a contact is already active the deadline is extended.
    pub fn press(&mut self, mcu: &Mcu, now: u64, ms: u64) {
        if !self.pressed {
            self.pressed = true;
            self.drive_cap(mcu);
            self.count += 1;
        }
        let until = now.saturating_add(ms.saturating_mul(PER_MS));
        self.release_at = Some(self.release_at.unwrap_or(now).max(until));
    }

    /// Assert panel key `idx` (0=KeyA, 1=KeyB, 2=KeyC) for `ms` virtual ms.
    /// Drives the pin low; releases high after deadline.
    pub fn press_key(&mut self, mcu: &Mcu, idx: usize, now: u64, ms: u64) {
        let (port, pin) = KEY_PINS[idx];
        let k = &mut self.keys[idx];
        if !k.pressed {
            mcu.gpio_set_input(port, pin, false); // assert low
            k.pressed = true;
            k.count += 1;
            self.key_count += 1;
            self.last_key = Some(KEY_NAMES[idx]);
        }
        k.release_at = Some(now + ms * PER_MS);
    }

    /// Call on every bench advance; releases LDS contact and panel keys when virtual time arrives.
    pub fn advance(&mut self, mcu: &Mcu, now: u64) -> bool {
        let mut changed = false;
        // LDS bumper
        if let Some(rel) = self.release_at {
            if self.pressed && now >= rel {
                self.pressed = false;
                self.drive_cap(mcu);
                self.release_at = None;
                changed = true;
            }
        }
        // Panel keys
        for (idx, k) in self.keys.iter_mut().enumerate() {
            if let Some(rel) = k.release_at {
                if k.pressed && now >= rel {
                    let (port, pin) = KEY_PINS[idx];
                    mcu.gpio_set_input(port, pin, true); // release high
                    k.pressed = false;
                    k.release_at = None;
                    changed = true;
                }
            }
        }
        changed
    }

    pub fn cap(&self) -> bool {
        self.compressed || self.pressed
    }

    fn drive_cap(&self, mcu: &Mcu) {
        if let Some(s) = self.robot.switches {
            s.cap.drive(mcu, self.cap());
        } else {
            // Preserve the standalone bench command on legacy models.
            mcu.gpio_set_input(LDS_PORT, LDS_PIN, !self.cap());
        }
    }

    pub fn compression(&mut self, mcu: &Mcu, pressed: bool) {
        self.compressed = pressed && self.robot.switches.is_some();
        self.drive_cap(mcu);
    }

    pub fn wheel(&mut self, mcu: &Mcu, side: usize, lifted: bool) {
        if let Some(s) = self.robot.switches {
            self.lifted[side] = lifted;
            s.wheel_drop[side].drive(mcu, lifted);
        }
    }

    pub fn bin(&mut self, mcu: &Mcu, removed: bool) {
        if let Some(s) = self.robot.switches {
            self.bin_removed = removed;
            s.bin_out.drive(mcu, removed);
        }
    }

    /// Drive explicit levels even for switches that have never changed.
    pub fn restore(&self, mcu: &Mcu) {
        self.drive_cap(mcu);
        if let Some(s) = self.robot.switches {
            s.drive_revision(mcu);
            for (switch, lifted) in s.wheel_drop.into_iter().zip(self.lifted) {
                switch.drive(mcu, lifted);
            }
            s.bin_out.drive(mcu, self.bin_removed);
        }
    }

    /// Set all three panel key pins to idle-high (call after board init and after reset).
    pub fn idle_keys(mcu: &Mcu) {
        for (port, pin) in KEY_PINS {
            mcu.gpio_set_input(port, pin, true);
        }
    }

    /// True if any panel key is currently pressed (pin low).
    pub fn any_key_pressed(&self) -> bool {
        self.keys.iter().any(|k| k.pressed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reported_cap_follows_the_contact() {
        let mut b = crate::Bench::default();
        b.mcu.init();
        b.button.compression(&b.mcu, true);
        let wired = crate::robot::s50().switches.is_some();
        assert_eq!(!b.mcu.gpio_read_input(LDS_PORT, LDS_PIN), wired);
        assert_eq!(b.button.cap(), wired);
        b.button.press(&b.mcu, 0, 100);
        b.button.compression(&b.mcu, false);
        assert!(!b.mcu.gpio_read_input(LDS_PORT, LDS_PIN));
        assert!(b.button.cap());
        b.button.advance(&b.mcu, 100 * PER_MS);
        assert!(b.mcu.gpio_read_input(LDS_PORT, LDS_PIN));
        assert!(!b.button.cap());
    }

    #[test]
    fn contact_assert_and_release_timing() {
        let mut b = crate::Bench::default();
        b.mcu.init();
        let btn = &mut b.button;
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());

        // Assert LDS bumper for 250 ms.
        btn.press(&b.mcu, 0, 250);
        assert!(btn.pressed);
        assert_eq!(btn.count, 1);
        assert_eq!(btn.release_at, Some(250 * PER_MS));

        assert!(!btn.advance(&b.mcu, 249 * PER_MS));
        assert!(btn.pressed);

        assert!(btn.advance(&b.mcu, 250 * PER_MS));
        assert!(!btn.pressed);
        assert!(btn.release_at.is_none());
    }

    #[test]
    fn extension_while_asserted() {
        let mut b = crate::Bench::default();
        b.mcu.init();
        let btn = &mut b.button;
        btn.press(&b.mcu, 0, 100);
        assert_eq!(btn.count, 1);
        btn.press(&b.mcu, 50 * PER_MS, 200);
        btn.press(&b.mcu, 60 * PER_MS, 1); // A shorter overlapping press must not release the first.
        assert_eq!(btn.count, 1); // count stays 1 (already asserted)
        // New deadline = 50*PER_MS + 200*PER_MS = 250*PER_MS; not yet released at 249*PER_MS.
        assert!(!btn.advance(&b.mcu, 249 * PER_MS));
        assert!(btn.advance(&b.mcu, 250 * PER_MS));
    }

    #[test]
    fn idle_then_two_contacts() {
        let mut b = crate::Bench::default();
        b.mcu.init();
        let btn = &mut b.button;
        // First contact event
        btn.press(&b.mcu, 0, 50);
        assert_eq!(btn.count, 1);
        btn.advance(&b.mcu, 50 * PER_MS);
        assert!(!btn.pressed);
        // Second contact event
        btn.press(&b.mcu, 100 * PER_MS, 50);
        assert_eq!(btn.count, 2);
        btn.advance(&b.mcu, 150 * PER_MS);
        assert!(!btn.pressed);
    }
}
