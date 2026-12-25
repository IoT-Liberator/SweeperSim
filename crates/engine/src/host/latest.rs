// SPDX-License-Identifier: Apache-2.0
//! One value as it last stood, with a revision that says whether it changed.

#[derive(Default)]
pub(crate) struct Latest<T> {
    value: T,
    /// 0 until the first change.
    revision: u64,
}

impl<T> Latest<T> {
    /// Change the value in place; `change` says whether it did.
    pub(crate) fn update(&mut self, change: impl FnOnce(&mut T) -> bool) {
        if change(&mut self.value) {
            self.revision += 1;
        }
    }

    /// The revision and the value, if it changed since the revision `after`
    /// (0 at first).
    pub(crate) fn since(&self, after: u64) -> Option<(u64, &T)> {
        (self.revision != after).then_some((self.revision, &self.value))
    }
}

impl<T: PartialEq> Latest<T> {
    pub(crate) fn set(&mut self, value: T) {
        self.update(|held| {
            let changed = *held != value;
            *held = value;
            changed
        });
    }
}
