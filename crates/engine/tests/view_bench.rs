// SPDX-License-Identifier: Apache-2.0
//! Exercise the public bench projection from the C side without an emulator.
extern crate sweepersim_engine;
use std::{ffi::c_void, mem, ptr, slice};

type Handle = *mut c_void;
#[repr(C)]
#[derive(Clone, Copy)]
struct Ray {
    tick: u64,
    bin: u32,
    turns: u32,
    points: [f64; 5],
    path: [[f64; 2]; 4],
    z: [f64; 6],
}
fn ray(tick: u64, bin: u32, distance: f64) -> Ray {
    Ray {
        tick,
        bin,
        turns: 0,
        points: [0., 0., 1., 0., distance],
        path: [[0.; 2]; 4],
        z: [0.; 6],
    }
}
#[repr(C)]
#[derive(Default)]
struct Scan {
    abi: u32,
    size: u32,
    count: u32,
    hits: u32,
    last: u32,
    flags: u32,
    min: f64,
    max: f64,
    beams: *const Ray,
}
extern "C" {
    fn sweepersim_native_view_bench_create_v1() -> Handle;
    fn sweepersim_native_view_bench_free_v1(s: Handle);
    fn sweepersim_native_view_bench_scan_v1(
        s: Handle,
        mode: u32,
        x: f64,
        y: f64,
        rays: *const Ray,
        count: u32,
        out: *mut Scan,
    ) -> i32;
    fn sweepersim_native_view_bench_csv_v1(
        s: Handle,
        write: unsafe extern "C" fn(Handle, *const u8, u32),
        ctx: Handle,
    ) -> i32;
}
struct Bench(Handle);
impl Bench {
    fn new() -> Self {
        // SAFETY: create takes nothing.
        Self(unsafe { sweepersim_native_view_bench_create_v1() })
    }
    fn update(&self, mode: u32, x: f64, rays: &[Ray]) -> Scan {
        let mut scan = Scan {
            size: mem::size_of::<Scan>() as u32,
            ..Scan::default()
        };
        assert_eq!(
            // SAFETY: a live handle, `count` rays at `rays`, and a `Scan` with its size set.
            unsafe {
                sweepersim_native_view_bench_scan_v1(
                    self.0,
                    mode,
                    x,
                    0.,
                    rays.as_ptr(),
                    rays.len() as u32,
                    &mut scan,
                )
            },
            0
        );
        assert_eq!(scan.abi, 1);
        scan
    }
    fn csv(&self) -> String {
        /// # Safety
        /// `ctx` is a `Vec<u8>` used by no one else, `p` holds `n` bytes.
        unsafe extern "C" fn collect(ctx: Handle, p: *const u8, n: u32) {
            (*ctx.cast::<Vec<u8>>()).extend_from_slice(slice::from_raw_parts(p, n as usize))
        }
        let mut text = Vec::<u8>::new();
        assert_eq!(
            // SAFETY: a live handle, and `collect` gets the vector it expects.
            unsafe {
                sweepersim_native_view_bench_csv_v1(
                    self.0,
                    collect,
                    ptr::addr_of_mut!(text).cast(),
                )
            },
            0
        );
        String::from_utf8(text).unwrap()
    }
}
impl Drop for Bench {
    fn drop(&mut self) {
        // SAFETY: the handle of create, freed once.
        unsafe { sweepersim_native_view_bench_free_v1(self.0) }
    }
}
#[test]
fn preview_live_reset_and_reposition() {
    let b = Bench::new();
    let preview = b.update(1, 0., &[ray(99, 0, 1.0), ray(99, 399, 0.)]);
    assert_eq!(
        (
            preview.flags,
            preview.hits,
            preview.count,
            preview.min,
            preview.max
        ),
        (7, 1, 2, 1.0, 1.0)
    );
    assert!(b.csv().ends_with("preview,99,399,0.0,0.0,1.0,0.0,0.0,0\n"));
    assert_eq!(b.update(0, 0.001, &[]).flags, 4);
    let first = b.update(0, 0.003, &[ray(100, 0, 0.)]);
    assert_eq!((first.flags, first.hits, first.count), (8, 0, 1));
    let wrap = b.update(
        0,
        0.005,
        &[ray(499, 399, 4.), ray(500, 0, 3.), ray(101, 0, 7.)],
    );
    assert_eq!(
        (wrap.flags, wrap.hits, wrap.last, wrap.min, wrap.max),
        (10, 2, 0, 3., 4.)
    );
    // SAFETY: `beams` is borrowed until the next scan, and none came since.
    assert_eq!(unsafe { (*wrap.beams).tick }, 500);
    let lines = b.csv();
    let mut rows = lines.lines().skip(1);
    assert!(rows.next().unwrap().starts_with("scan,499,399,"));
    assert!(rows.next().unwrap().starts_with("scan,500,0,"));
    let reset = b.update(1, 0.005, &[]);
    assert_eq!((reset.flags, reset.count), (7, 0));
    assert_eq!(b.csv().lines().count(), 1);
}
#[test]
fn rendered_sweep_snapshot_never_mix_or_retain_deleted_bins() {
    let b = Bench::new();
    let first = b.update(2, 0., &[ray(359, 359, 5.), ray(0, 0, 1.)]);
    assert_eq!((first.flags, first.count, first.last), (8, 2, 1));
    let next = b.update(2, 0., &[ray(360, 0, 2.)]);
    assert_eq!((next.flags, next.count, next.last, next.max), (8, 1, 0, 2.));
    let bad = ray(400, 41, f64::NAN);
    let mut out = Scan {
        size: mem::size_of::<Scan>() as u32,
        ..Scan::default()
    };
    // SAFETY: a live handle, one ray and a `Scan` with its size set.
    assert!(unsafe { sweepersim_native_view_bench_scan_v1(b.0, 1, 0., 0., &bad, 1, &mut out) } < 0);
    assert_eq!(b.update(0, 0., &[]).count, 1);
    assert_eq!(b.update(2, 0., &[]).flags, 0);
}

#[test]
fn a_mirrored_ray_keeps_its_path() {
    let b = Bench::new();
    let mut mirrored = ray(1, 3, 2.0);
    (mirrored.turns, mirrored.path[0], mirrored.path[1]) = (1, [2., 1.], [1.5, 2.]);
    mirrored.z = [0.1, 0.0, 0.08, 0.06, 0.0, 0.0];
    let scan = b.update(2, 0., &[mirrored]);
    // SAFETY: `beams` holds the one ray, borrowed until the next scan.
    let kept = unsafe { *scan.beams };
    assert_eq!((kept.turns, kept.path, kept.z), (1, mirrored.path, mirrored.z));
}
