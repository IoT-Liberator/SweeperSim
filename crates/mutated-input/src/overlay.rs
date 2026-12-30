// SPDX-License-Identifier: Apache-2.0
//! The parts of a large image that say how to read the rest: they are what is
//! changed, and are laid back over the image.

/// Spans of an image, as (offset, length).
pub struct Overlay(Vec<(usize, usize)>);

impl Overlay {
    pub fn new(spans: Vec<(usize, usize)>) -> Self {
        Self(spans)
    }

    /// The bytes of the spans of `image`, one after another.
    pub fn taken(&self, image: &[u8]) -> Vec<u8> {
        self.0
            .iter()
            .flat_map(|&(at, length)| &image[at..at + length])
            .copied()
            .collect()
    }

    /// Give `write` each span and its bytes from `input`, as `taken` made it. A
    /// span past the end of a shorter input gets what `image` has there.
    pub fn laid(&self, image: &[u8], input: &[u8], mut write: impl FnMut(usize, &[u8])) {
        let mut rest = input;
        for &(at, length) in &self.0 {
            let (given, left) = rest.split_at(length.min(rest.len()));
            rest = left;
            if given.len() == length {
                write(at, given);
            } else {
                let mut whole = image[at..at + length].to_vec();
                whole[..given.len()].copy_from_slice(given);
                write(at, &whole);
            }
        }
    }
}
