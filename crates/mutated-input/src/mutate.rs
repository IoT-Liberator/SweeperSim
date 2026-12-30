// SPDX-License-Identifier: Apache-2.0
//! The changes made to a good input: cuts, flipped bits, huge numbers in
//! binary and in text, and doubled pieces.

/// The longest input made.
const LONGEST: usize = 1 << 20;

/// Numbers a reader is likely to trip over.
const NUMBERS: [u64; 12] = [
    0,
    1,
    0x7f,
    0xff,
    0xffff,
    0x7fff_ffff,
    0x8000_0000,
    0xffff_ffff,
    1 << 32,
    1 << 62,
    u64::MAX - 1,
    u64::MAX,
];

/// The same in text, and what is no number.
const WORDS: [&str; 16] = [
    "0",
    "-1",
    "4294967295",
    "4294967296",
    "18446744073709551615",
    "9223372036854775807",
    "1e308",
    "-1e308",
    "1e-320",
    "NaN",
    "inf",
    "0.0000001",
    "99999999999999999999999999",
    "[[[[[[[[",
    "{}",
    "\"\"",
];

/// A small generator: the same inputs in every run.
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.max(1))
    }

    pub fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    /// A number below `limit`, 0 for a limit of 0.
    pub fn below(&mut self, limit: usize) -> usize {
        (self.next() % limit.max(1) as u64) as usize
    }
}

/// One of `good` with one to four changes.
pub(crate) fn changed(rng: &mut Rng, good: &[&[u8]], keep_length: bool) -> Vec<u8> {
    let original = good[rng.below(good.len())];
    let mut input = original.to_vec();
    // Mostly one change: several hide behind the first that is refused.
    let changes = [1, 1, 1, 2, 2, 3, 4][rng.below(7)];
    for _ in 0..changes {
        if keep_length {
            change_in_place(rng, &mut input, good);
        } else {
            change(rng, &mut input, good);
            input.truncate(LONGEST);
        }
    }
    input
}

/// A change that moves nothing: bytes or a number written over what is there.
fn change_in_place(rng: &mut Rng, input: &mut [u8], good: &[&[u8]]) {
    if input.is_empty() {
        return;
    }
    let at = rng.below(input.len());
    let other = good[rng.below(good.len())];
    let write = |input: &mut [u8], at: usize, bytes: &[u8]| {
        let length = bytes.len().min(input.len() - at);
        input[at..at + length].copy_from_slice(&bytes[..length]);
    };
    match rng.below(5) {
        0 => {
            let bit = rng.below(8);
            input[at] ^= 1 << bit;
        }
        1 => input[at] = rng.next() as u8,
        2 | 3 => {
            let size = [2, 4, 8][rng.below(3)];
            let value = NUMBERS[rng.below(NUMBERS.len())].to_le_bytes();
            write(input, at / size * size, &value[..size]);
        }
        _ => {
            let from = rng.below(other.len());
            let longest = [4, 64, 512][rng.below(3)];
            let piece = 1 + rng.below(longest);
            write(input, at, &other[from..(from + piece).min(other.len())]);
        }
    }
}

fn change(rng: &mut Rng, input: &mut Vec<u8>, good: &[&[u8]]) {
    let at = rng.below(input.len() + 1);
    let longest = [4, 16, 64, 1024][rng.below(4)];
    let piece = 1 + rng.below(longest);
    let end = (at + piece).min(input.len());
    match rng.below(9) {
        0 => input.truncate(at),
        1 if at < input.len() => {
            let bit = rng.below(8);
            input[at] ^= 1 << bit;
        }
        2 if at < input.len() => input[at] = rng.next() as u8,
        // A binary number of 2, 4 or 8 bytes, either way round.
        3 => {
            let size = [2, 4, 8][rng.below(3)];
            let at = if rng.below(2) == 0 {
                at / size * size
            } else {
                at
            };
            let value = NUMBERS[rng.below(NUMBERS.len())];
            let mut bytes = value.to_le_bytes()[..size].to_vec();
            if rng.below(4) == 0 {
                bytes.reverse();
            }
            let end = (at + size).min(input.len());
            input.splice(at.min(end)..end, bytes);
        }
        // The next number in the text becomes another.
        4 => {
            let digit = |b: &u8| b.is_ascii_digit();
            let found = input[at..]
                .iter()
                .position(digit)
                .map(|i| at + i)
                .or_else(|| input.iter().position(digit));
            if let Some(start) = found {
                let length = input[start..]
                    .iter()
                    .take_while(|b| b.is_ascii_digit() || **b == b'.')
                    .count();
                input.splice(start..start + length, WORDS[rng.below(WORDS.len())].bytes());
            }
        }
        5 => {
            input.drain(at..end);
        }
        // A piece doubled, or repeated many times.
        6 => {
            let copy = input[at..end].to_vec();
            let times = [1, 1, 2, 16, 1000, 100_000][rng.below(6)];
            let copies = copy.repeat(times.min(LONGEST / copy.len().max(1)));
            input.splice(end..end, copies);
        }
        7 => {
            let other = good[rng.below(good.len())];
            let from = rng.below(other.len());
            let taken = &other[from..(from + piece).min(other.len())];
            input.splice(at..at, taken.iter().copied());
        }
        _ => {
            let word = WORDS[rng.below(WORDS.len())];
            input.splice(at..at, word.bytes());
        }
    }
}
