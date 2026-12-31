// SPDX-License-Identifier: Apache-2.0
//! Rows in order of time, held for readers that each bring a cursor of their
//! own. The writer never waits: the oldest row goes when a reader lags.

use std::collections::VecDeque;

/// What a read of a history gave: how many rows, and the cursor of the next
/// read. `next - after - count` rows were lost before the first of them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Taken {
    pub count: usize,
    pub next: u64,
}

pub(crate) struct History<T> {
    rows: VecDeque<T>,
    /// How many rows came before the oldest held.
    first: u64,
    held: usize,
}

impl<T: Copy> History<T> {
    pub(crate) fn new(held: usize) -> Self {
        Self {
            rows: VecDeque::new(),
            first: 0,
            held,
        }
    }

    pub(crate) fn push(&mut self, row: T) {
        if self.rows.len() == self.held {
            self.rows.pop_front();
            self.first += 1;
        }
        self.rows.push_back(row);
    }

    /// `count` rows will never come: what is held is passed over with them.
    pub(crate) fn lose(&mut self, count: u64) {
        self.first += self.rows.len() as u64 + count;
        self.rows.clear();
    }

    /// The rows from the cursor `after` on, as many as `out` holds. `None` for
    /// a cursor no read has given.
    pub(crate) fn read(&self, after: u64, out: &mut [T]) -> Option<Taken> {
        if after > self.first + self.rows.len() as u64 {
            return None;
        }
        let start = after.max(self.first);
        let mut count = 0;
        for (to, from) in out
            .iter_mut()
            .zip(self.rows.range((start - self.first) as usize..))
        {
            *to = *from;
            count += 1;
        }
        Some(Taken {
            count,
            next: start + count as u64,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reader_that_lags_is_told_how_many_rows_it_lost() {
        let mut history = History::new(3);
        let mut out = [0; 8];
        (1..=5).for_each(|row| history.push(row));
        assert_eq!(history.read(0, &mut out), Some(Taken { count: 3, next: 5 }));
        assert_eq!(out[..3], [3, 4, 5]);
        // A second reader has its own cursor, and a short buffer.
        assert_eq!(
            history.read(3, &mut out[..1]),
            Some(Taken { count: 1, next: 4 })
        );
        assert_eq!(history.read(5, &mut out), Some(Taken { count: 0, next: 5 }));
        assert_eq!(history.read(6, &mut out), None);
        history.lose(10);
        history.push(6);
        assert_eq!(
            history.read(5, &mut out),
            Some(Taken { count: 1, next: 16 })
        );
    }
}
