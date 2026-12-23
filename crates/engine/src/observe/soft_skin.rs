// SPDX-License-Identifier: Apache-2.0
//! Latest complete triangle soup per physics source. An entirely optional
//! consumer: no shared cursor, no mutex, no allocation on the writer and
//! no references to simulator-owned memory cross the boundary.
use crate::physics::soft::{Skin, MAX_TRIANGLES};
use std::sync::atomic::{fence, AtomicU32, AtomicU64, Ordering::*};

pub(crate) const STRIDE: usize = 10;
const WORDS: usize = STRIDE * MAX_TRIANGLES;

fn encode(skins: &[Skin], mut put: impl FnMut(usize, f32)) -> usize {
    let mut i = 0;
    for skin in skins {
        for t in skin.triangles() {
            put(i, skin.kind as f32);
            i += 1;
            for p in t {
                for value in p.to_array() {
                    put(i, value as f32);
                    i += 1;
                }
            }
        }
    }
    i / STRIDE
}

pub(crate) fn preview(skins: &[Skin], out: &mut [f32]) -> i32 {
    if skins.iter().map(|s| s.faces.len()).sum::<usize>() > out.len() / STRIDE {
        return -2;
    }
    encode(skins, |i, x| out[i] = x) as i32
}

pub(crate) struct Slot {
    owner: AtomicU32,
    generation: AtomicU64,
    stamp: AtomicU64,
    len: AtomicU32,
    words: [AtomicU32; WORDS],
}

impl Slot {
    pub(crate) const fn new() -> Self {
        Self {
            owner: AtomicU32::new(0),
            generation: AtomicU64::new(0),
            stamp: AtomicU64::new(0),
            len: AtomicU32::new(0),
            words: [const { AtomicU32::new(0) }; WORDS],
        }
    }

    pub(crate) fn begin(&self, run: u32) {
        self.owner.fetch_max(run, AcqRel);
    }

    pub(crate) fn publish(&self, run: u32, epoch: u32, skins: &[Skin]) {
        let g = self.generation.load(Acquire);
        if self.owner.load(Acquire) != run
            || g & 1 != 0
            || self
                .generation
                .compare_exchange(g, g.wrapping_add(1), Acquire, Relaxed)
                .is_err()
        {
            return;
        }
        // Release the slot on unwind too. Zeroing the stamp before touching
        // any words prevents a partial copy masquerading as the old frame.
        // Run zero is reserved, so no reader accepts a zero stamp.
        struct Publication<'a>(&'a AtomicU64, u64);
        impl Drop for Publication<'_> {
            fn drop(&mut self) {
                self.0.store(self.1, Release);
            }
        }
        let _publication = Publication(&self.generation, g.wrapping_add(2));
        fence(Release);
        self.stamp.store(0, Relaxed);
        let len = encode(skins, |i, x| self.words[i].store(x.to_bits(), Relaxed));
        self.len.store(len as u32, Relaxed);
        self.stamp.store(stamp(run, epoch), Relaxed);
    }

    pub(crate) fn read(&self, run: u32, epoch: u32, out: &mut [f32]) -> i32 {
        let g = self.generation.load(Acquire);
        if g & 1 != 0 || self.stamp.load(Relaxed) != stamp(run, epoch) {
            return -1;
        }
        let len = self.len.load(Relaxed) as usize;
        if len > out.len() / STRIDE {
            return -2;
        }
        for (x, w) in out[..len * STRIDE].iter_mut().zip(&self.words) {
            *x = f32::from_bits(w.load(Relaxed));
        }
        fence(Acquire);
        if g != self.generation.load(Relaxed) || self.owner.load(Acquire) != run {
            return -1;
        }
        len as i32
    }
}

fn stamp(run: u32, epoch: u32) -> u64 {
    (u64::from(run) << 32) | u64::from(epoch)
}

static SLOTS: [Slot; 2] = [const { Slot::new() }; 2];

pub(crate) fn slot(bench: bool) -> &'static Slot {
    &SLOTS[usize::from(bench)]
}

pub(crate) fn read(run: u32, epoch: u32, out: &mut [f32]) -> i32 {
    if run == 0 {
        return -1;
    }
    SLOTS
        .iter()
        .find(|s| s.owner.load(Acquire) == run)
        .map_or(-1, |s| s.read(run, epoch, out))
}

#[cfg(test)]
mod tests {
    use super::*;
    use rapier3d_f64::prelude::{Pose, Vector};
    use std::sync::Arc;

    #[test]
    fn failed_publication_invalidates_partial_data_and_allows_the_next_writer() {
        static SLOT: Slot = Slot::new();
        let mut skin = Skin {
            kind: 1,
            pose: Pose::IDENTITY,
            half: Vector::ONE,
            vertices: Arc::new(vec![Vector::ZERO, Vector::Y, Vector::Z]),
            faces: Arc::new(vec![[0, 1, 2]; 2]),
        };
        let mut out = [0.; STRIDE * 2];
        SLOT.owner.store(1, Release);
        SLOT.publish(1, 0, std::slice::from_ref(&skin));
        assert_eq!(SLOT.read(1, 0, &mut out), 2);

        // A bad second triangle panics after the first overwrote live data.
        skin.pose.translation.x = 2.;
        Arc::make_mut(&mut skin.faces)[1][2] = 3;
        assert!(std::panic::catch_unwind(|| SLOT.publish(1, 0, std::slice::from_ref(&skin))).is_err());
        assert_eq!(SLOT.read(1, 0, &mut out), -1);
        Arc::make_mut(&mut skin.faces)[1][2] = 2;
        SLOT.publish(1, 0, &[skin]);
        assert_eq!(SLOT.read(1, 0, &mut out), 2);
        assert_eq!((out[1], out[STRIDE + 1]), (2., 2.));
    }

    #[test]
    fn whole_frames_only_even_under_contention_and_replacement() {
        static SLOT: Slot = Slot::new();
        let mut skin = Skin {
            kind: 1,
            pose: Pose::IDENTITY,
            half: Vector::ONE,
            vertices: Arc::new(vec![Vector::ZERO, Vector::Y, Vector::Z]),
            faces: Arc::new(vec![[0, 1, 2]; 32]),
        };
        let mut out = [0.; STRIDE * 32];
        SLOT.owner.store(1, Release);
        SLOT.publish(1, 0, std::slice::from_ref(&skin));
        assert_eq!(SLOT.read(1, 0, &mut []), -2);
        assert_eq!(SLOT.read(1, 1, &mut out), -1);
        let done = std::sync::atomic::AtomicBool::new(false);
        std::thread::scope(|scope| {
            scope.spawn(|| {
                for n in 1..=5000 {
                    skin.pose.translation.x = n as f64;
                    SLOT.publish(1, 0, std::slice::from_ref(&skin));
                }
                done.store(true, Release);
            });
            let mut last = 0.;
            loop {
                let finished = done.load(Acquire);
                if SLOT.read(1, 0, &mut out) == 32 {
                    let x = out[1];
                    assert!(x >= last);
                    for row in out.chunks_exact(STRIDE) {
                        assert_eq!(row, [1., x, 0., 0., x, 1., 0., x, 0., 1.]);
                    }
                    last = x;
                    if finished {
                        break;
                    }
                }
            }
            assert_eq!(last, 5000.);
        });
        SLOT.owner.store(2, Release);
        SLOT.publish(2, 0, &[]);
        SLOT.publish(1, 0, &[skin]);
        assert_eq!(SLOT.read(1, 0, &mut out), -1);
        assert_eq!(SLOT.read(2, 0, &mut out), 0);
        SLOT.generation.fetch_add(1, Release);
        SLOT.publish(2, 1, &[]);
        assert_eq!(SLOT.read(2, 1, &mut out), -1);
    }
}
