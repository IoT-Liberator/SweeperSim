// SPDX-License-Identifier: Apache-2.0
//! One value as it last stood, with a revision that says whether it changed.

use super::history::Taken;

#[derive(Default)]
pub(crate) struct Latest<T> {
    value: T,
    /// 0 until the first change.
    revision: u64,
}

impl<T> Latest<T> {
    pub(crate) fn peek(&self) -> &T {
        &self.value
    }

    /// Change the value in place; `change` says whether it did.
    pub(crate) fn update(&mut self, change: impl FnOnce(&mut T) -> bool) {
        if change(&mut self.value) {
            self.revision += 1;
        }
    }

    /// Copy the value's rows into `out`, if it changed since the revision
    /// `after` (0 at first). `next` is the revision now, and the rows are
    /// copied only when it differs from `after`. `None` when `out` is too
    /// short for them.
    pub(crate) fn read<R: Copy>(
        &self,
        after: u64,
        out: &mut [R],
        rows: impl FnOnce(&T) -> &[R],
    ) -> Option<Taken> {
        if self.revision == after {
            return Some(Taken {
                count: 0,
                next: after,
            });
        }
        let rows = rows(&self.value);
        out.get_mut(..rows.len())?.copy_from_slice(rows);
        Some(Taken {
            count: rows.len(),
            next: self.revision,
        })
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
