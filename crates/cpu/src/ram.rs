// SPDX-License-Identifier: MIT OR Apache-2.0
//! A guest's memory as the devices that master its bus reach it.

use std::marker::PhantomData;
use std::ops::Range;
use std::sync::{Arc, Mutex};

/// The ranges of guest physical memory that bus masters have written, noted for
/// a CPU that keeps translated code: it takes them and retires what lies in
/// them before its guest goes on. Hardware does that by itself.
#[derive(Clone, Default)]
pub struct Written(Arc<Mutex<Vec<Range<u64>>>>);

impl Written {
    /// Move `ranges` in, as [`GuestRam::noting`] gathered them.
    pub fn add(&self, ranges: &mut Vec<Range<u64>>) {
        if !ranges.is_empty() {
            self.0
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .append(ranges);
        }
    }

    /// The ranges added since the last call.
    pub fn take(&self) -> Vec<Range<u64>> {
        std::mem::take(&mut self.0.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

/// The memory of a guest at guest physical addresses. Bytes are copied in and
/// out and no reference to the memory is ever made: the guest's processors may
/// write it meanwhile, as under a real bus master.
pub struct GuestRam<'a> {
    host: *mut u8,
    len: usize,
    base: u64,
    written: Option<&'a mut Vec<Range<u64>>>,
    memory: PhantomData<&'a mut [u8]>,
}

impl<'a> GuestRam<'a> {
    /// `memory` as the guest's memory at `base`.
    pub fn new(memory: &'a mut [u8], base: u64) -> Self {
        // SAFETY: the slice is valid and borrowed for as long as this value lives.
        unsafe { Self::from_raw(memory.as_mut_ptr(), memory.len(), base) }
    }

    /// The `len` bytes at `host` as the guest's memory at `base`.
    ///
    /// # Safety
    /// `host` is valid for reads and writes of `len` bytes for as long as this
    /// value lives, and no Rust reference to any of them exists meanwhile.
    pub unsafe fn from_raw(host: *mut u8, len: usize, base: u64) -> Self {
        Self {
            host,
            len,
            base,
            written: None,
            memory: PhantomData,
        }
    }

    /// Note in `ranges` what is put into this memory from now on.
    pub fn noting(mut self, ranges: &'a mut Vec<Range<u64>>) -> Self {
        self.written = Some(ranges);
        self
    }

    /// Where `length` bytes at `address` begin, if all of them are in memory.
    fn at(&self, address: u64, length: usize) -> Option<*mut u8> {
        let at = usize::try_from(address.checked_sub(self.base)?).ok()?;
        (at.checked_add(length)? <= self.len).then(|| self.host.wrapping_add(at))
    }

    /// Fill `into` from `address`. `false`, and nothing copied, when not all of
    /// it is in memory.
    pub fn read(&self, address: u64, into: &mut [u8]) -> bool {
        let Some(from) = self.at(address, into.len()) else {
            return false;
        };
        // SAFETY: `at` gave a range inside the memory, which `into` cannot
        // overlap: no reference to the memory exists.
        unsafe { std::ptr::copy_nonoverlapping(from, into.as_mut_ptr(), into.len()) };
        true
    }

    /// Put `from` at `address`. `false`, and nothing written, when not all of it
    /// lies in memory.
    pub fn write(&mut self, address: u64, from: &[u8]) -> bool {
        let Some(to) = self.at(address, from.len()) else {
            return false;
        };
        // SAFETY: as in `read`.
        unsafe { std::ptr::copy_nonoverlapping(from.as_ptr(), to, from.len()) };
        if let Some(ranges) = &mut self.written {
            let end = address + from.len() as u64;
            // A transfer comes in bursts, each where the last one ended.
            match ranges.last_mut() {
                Some(last) if last.end == address => last.end = end,
                _ => ranges.push(address..end),
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bursts_that_follow_one_another_are_noted_as_one_range() {
        let mut memory = [0; 16];
        let mut ranges = Vec::new();
        let mut ram = GuestRam::new(&mut memory, 0x100).noting(&mut ranges);
        for address in [0x100, 0x102, 0x108] {
            assert!(ram.write(address, b"ab"));
        }
        assert!(!ram.write(0x10f, b"ab"));
        assert_eq!(ranges, [0x100..0x104, 0x108..0x10a]);
    }

    #[test]
    fn bytes_move_only_where_all_of_them_are_in_memory() {
        let mut memory = *b"abcdefgh";
        let mut ram = GuestRam::new(&mut memory, 0x100);
        let mut four = [0; 4];
        assert!(ram.read(0x102, &mut four));
        assert_eq!(&four, b"cdef");
        assert!(ram.write(0x106, b"YZ"));
        for (address, length) in [(0xff, 1), (0x108, 1), (0x105, 4), (u64::MAX, 2)] {
            let mut into = vec![b'?'; length];
            assert!(!ram.read(address, &mut into), "{address:#x}");
            assert!(into.iter().all(|&byte| byte == b'?'));
            assert!(!ram.write(address, &into), "{address:#x}");
        }
        assert_eq!(&memory, b"abcdefYZ");
    }
}
