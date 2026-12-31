// SPDX-License-Identifier: Apache-2.0
//! Typed bench projection: no file I/O, host clock or engine commands.
//! Real sweeps, untimed preview and rendering snapshots have distinct lifetimes.
//! See view-bench.h for the shared C binding.
use super::trace::{decimal, WriteChunk};
use std::{ffi::c_void, fmt::Write, mem::size_of, slice};

#[derive(Clone, Copy)]
#[repr(C)]
pub struct Ray {
    tick: u64,
    bin: u32,
    /// Times a pane turned the light, and then its `path` (see `session.h`).
    turns: u32,
    points: [f64; 5],
    path: [[f64; 2]; 4],
    /// Heights of `from`, of `to` and then of each place of `path`.
    z: [f64; 6],
}
impl Ray {
    /// One authoritative sample at each bearing for every presentation.
    fn merge(self, beams: &mut Vec<Ray>) -> bool {
        match beams.binary_search_by_key(&self.bin, |v| v.bin) {
            Ok(i) if beams[i].tick >= self.tick => return false,
            Ok(i) => beams[i] = self,
            Err(i) => beams.insert(i, self),
        }
        true
    }
}
const CLEAR: u32 = 1;
const APPEND: u32 = 2;
const PREVIEW: u32 = 4;
const LAST: u32 = 8;

#[derive(Default)]
pub struct Bench {
    rays: Vec<Ray>,
    preview: bool,
    position: Option<(f64, f64)>,
}
#[repr(C)]
pub struct Scope {
    abi: u32,
    size: u32,
    count: u32,
    hits: u32,
    last: u32,
    flags: u32,
    minimum: f64,
    maximum: f64,
    beams: *const Ray,
}
#[no_mangle]
pub extern "C" fn sweepersim_native_view_bench_create_v1() -> *mut Bench {
    Box::into_raw(Box::new(Bench::default()))
}
/// # Safety
/// `handle` is null or a handle of create that is not used again.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_bench_free_v1(handle: *mut Bench) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

/// # Safety
/// `handle` is null or a live handle used by no other call; `rays` is null or
/// `count` rays that are not the `beams` this handle lent; `out` is null or a
/// writable `Scope` with its size set.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_bench_scan_v1(
    handle: *mut Bench,
    mode: u32,
    x: f64,
    y: f64,
    rays: *const Ray,
    count: u32,
    out: *mut Scope,
) -> i32 {
    let Some(b) = handle.as_mut() else {
        return -1;
    };
    if out.is_null()
        || (*out).size < size_of::<Scope>() as u32
        || mode > 2
        || (mode != 2 && !(x.is_finite() && y.is_finite()))
        || (count != 0 && rays.is_null())
    {
        return -1;
    }
    let input = if count == 0 {
        &[]
    } else {
        slice::from_raw_parts(rays, count as usize)
    };
    if input.iter().any(|r| {
        r.points
            .iter()
            .chain(r.path.as_flattened())
            .chain(&r.z)
            .any(|v| !v.is_finite())
    }) {
        return -1;
    }
    let mut flags = 0;
    if mode == 1 {
        b.rays.clear();
        b.position = None;
        b.preview = true;
        flags |= CLEAR;
    } else if mode == 2 || (b.preview && !input.is_empty()) {
        b.rays.clear();
        b.preview = false;
    }
    for ray in input {
        ray.merge(&mut b.rays);
    }
    if mode != 2
        && !b
            .position
            .is_some_and(|(a, c)| (x - a).hypot(y - c) < 0.005)
    {
        b.position = Some((x, y));
        flags |= APPEND;
    }
    let (mut hits, mut last, mut min, mut max) = (0, 0usize, f64::INFINITY, 0.0f64);
    for (i, r) in b.rays.iter().enumerate() {
        if r.tick > b.rays[last].tick {
            last = i;
        }
        let d = r.points[4];
        if d > 0. {
            hits += 1;
            min = min.min(d);
            max = max.max(d);
        }
    }
    if b.preview {
        flags |= PREVIEW;
    } else if !b.rays.is_empty() {
        flags |= LAST;
    }
    out.write(Scope {
        abi: 1,
        size: size_of::<Scope>() as u32,
        count: b.rays.len() as u32,
        hits,
        last: last as u32,
        flags,
        minimum: if hits == 0 { 0. } else { min },
        maximum: max,
        beams: b.rays.as_ptr(),
    });
    0
}

/// # Safety
/// `handle` is null or a live handle that no other call changes, and `write`
/// takes `ctx`.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_bench_csv_v1(
    handle: *const Bench,
    write: Option<WriteChunk>,
    ctx: *mut c_void,
) -> i32 {
    let (Some(b), Some(write)) = (handle.as_ref(), write) else {
        return -1;
    };
    let rows = b.rays.iter().map(|r| (r.tick, r.bin, r.points));
    let csv = scan_csv(rows, b.preview);
    write(ctx, csv.as_ptr(), csv.len() as u32);
    0
}

/// The CSV of a turn of the scanner, its rows in the order they were taken. A
/// row is a tick, a bearing, and where the light left and ended (x, y) with the
/// range in metres; a range of zero saw nothing.
pub fn scan_csv(rows: impl Iterator<Item = (u64, u32, [f64; 5])>, preview: bool) -> String {
    let mut rows: Vec<_> = rows.collect();
    rows.sort_unstable_by_key(|r| (r.0, r.1));
    let label = if preview { "preview" } else { "scan" };
    let mut csv =
        String::from("source,tick,bin,origin_x_m,origin_y_m,end_x_m,end_y_m,range_m,valid\n");
    for (tick, bin, points) in rows {
        let _ = write!(csv, "{label},{tick},{bin}");
        for v in points {
            csv.push(',');
            decimal(&mut csv, v);
        }
        let _ = writeln!(csv, ",{}", u32::from(points[4] > 0.));
    }
    csv
}
