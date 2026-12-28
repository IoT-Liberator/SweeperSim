// SPDX-License-Identifier: Apache-2.0
//! Items that only grow, in blocks of `N`: a full block is never touched again,
//! so that a renderer adds to its buffers only what they do not have yet.
use std::sync::atomic::{AtomicU64, Ordering};

pub struct Chunks<T, const N: usize> {
    /// Each of `N` items but the last.
    pub parts: Vec<Vec<T>>,
    /// Which list this is, of all there were: a new one after each `clear`.
    pub began: u64,
}

fn begun() -> u64 {
    static BEGUN: AtomicU64 = AtomicU64::new(1);
    BEGUN.fetch_add(1, Ordering::Relaxed)
}

impl<T: Copy, const N: usize> Default for Chunks<T, N> {
    fn default() -> Self {
        Self {
            parts: Vec::new(),
            began: begun(),
        }
    }
}

impl<T: Copy, const N: usize> Chunks<T, N> {
    pub fn len(&self) -> usize {
        self.parts
            .last()
            .map_or(0, |last| (self.parts.len() - 1) * N + last.len())
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    pub fn clear(&mut self) {
        *self = Self::default();
    }

    pub fn extend(&mut self, mut items: &[T]) {
        while !items.is_empty() {
            if self.parts.last().is_none_or(|part| part.len() == N) {
                self.parts.push(Vec::with_capacity(N));
            }
            let last = self.parts.last_mut().expect("just made");
            let (now, rest) = items.split_at(items.len().min(N - last.len()));
            last.extend_from_slice(now);
            items = rest;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn items_fill_the_blocks_and_a_cleared_list_is_another() {
        let mut list = Chunks::<u32, 4>::default();
        list.extend(&[1, 2, 3]);
        list.extend(&[4, 5, 6]);
        assert_eq!(list.parts, [vec![1, 2, 3, 4], vec![5, 6]]);
        assert_eq!(list.len(), 6);
        let began = list.began;
        list.clear();
        assert!(list.is_empty() && list.began != began);
    }
}
