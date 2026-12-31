// SPDX-License-Identifier: Apache-2.0
//! Static LiDAR reference for the room/map comparison. Never feed these
//! cells back to the simulated scanner. Distances and elevations are metres.
use crate::scene::mesh::MeshScene;
use std::{
    collections::VecDeque,
    ffi::{c_char, CStr},
    path::Path,
};
const STEP: f64 = 0.05;
const BAND: f64 = 0.03;
/// The most cells a slice has: as many as the grid of a scene file can, some
/// 200 m square. More asks for gigabytes.
const MAX_CELLS: u64 = 1 << 24;
type Point = [f64; 3];
type Face = [Point; 3];

#[repr(C)]
pub struct Reference {
    abi: u32,
    size: u32,
    width: u32,
    height: u32,
    cell: f64,
    scanner: f64,
}

fn bounds(p: Face, axis: usize, limit: usize, extra: usize) -> std::ops::Range<usize> {
    let v = p.map(|q| (q[axis] / STEP).floor() as usize);
    let low = (*v.iter().min().unwrap()).saturating_sub(extra);
    let high = (*v.iter().max().unwrap())
        .saturating_add(1 + extra)
        .min(limit);
    low..high
}

// Sutherland-Hodgman in 3D. A triangle intersects the closed cell prism
// exactly when it survives all six half-space clips.
fn clip(src: &[Point], dst: &mut [Point; 12], axis: usize, p: f64, sign: f64) -> usize {
    let mut count = 0;
    for i in 0..src.len() {
        let a = src[i];
        let b = src[(i + 1) % src.len()];
        let u = (a[axis] - p) * sign;
        let v = (b[axis] - p) * sign;
        if u >= 0. {
            dst[count] = a;
            count += 1;
        }
        if (u > 0. && v < 0.) || (u < 0. && v > 0.) {
            let t = u / (u - v);
            dst[count] = std::array::from_fn(|j| a[j] + t * (b[j] - a[j]));
            count += 1;
        }
    }
    count
}
fn intersects(face: &Face, x: usize, y: usize, z: f64) -> bool {
    let (mut a, mut b) = ([[0.; 3]; 12], [[0.; 3]; 12]);
    a[..3].copy_from_slice(face);
    let mut n = 3;
    for (axis, lo, hi) in [
        (2, z - BAND, z + BAND),
        (0, x as f64 * STEP, (x + 1) as f64 * STEP),
        (1, y as f64 * STEP, (y + 1) as f64 * STEP),
    ] {
        n = clip(&a[..n], &mut b, axis, lo, 1.);
        n = clip(&b[..n], &mut a, axis, hi, -1.);
        if n == 0 {
            return false;
        }
    }
    true
}
fn project(mesh: &MeshScene, w: usize, h: usize, scanner: f64) -> Option<Vec<u8>> {
    let mut floor = vec![f64::NEG_INFINITY; w * h];
    let mut cells = vec![0u8; w * h];
    let mut risers = vec![];
    for tri in mesh.floor.as_trimesh()?.triangles() {
        let face = [tri.a, tri.b, tri.c].map(|p| [p.x, p.y, p.z]);
        let [a, b, c] = face;
        let n = (tri.b - tri.a).cross(tri.c - tri.a);
        if n.z.abs() < 0.7 * n.length() {
            risers.push(face)
        }
        if n.z.abs() < 1e-12 {
            continue;
        }
        let columns = bounds(face, 0, w, 1);
        for j in bounds(face, 1, h, 1) {
            let y = (j as f64 + 0.5) * STEP - c[1];
            for i in columns.clone() {
                let x = (i as f64 + 0.5) * STEP - c[0];
                let u = ((b[1] - c[1]) * x + (c[0] - b[0]) * y) / n.z;
                let v = ((c[1] - a[1]) * x + (a[0] - c[0]) * y) / n.z;
                let r = 1. - u - v;
                if u.min(v).min(r) < -1e-9 {
                    continue;
                }
                let k = j * w + i;
                floor[k] = floor[k].max(u * a[2] + v * b[2] + r * c[2]);
                cells[k] = 2;
            }
        }
    }
    // Fill only the elevation. A cell without observed floor stays unknown.
    let mut q = VecDeque::new();
    let mut dist = vec![u32::MAX; w * h];
    for (k, v) in floor.iter().enumerate() {
        if v.is_finite() {
            q.push_back(k);
            dist[k] = 0;
        }
    }
    if q.is_empty() {
        return None;
    }
    while let Some(k) = q.pop_front() {
        let d = dist[k] + 1;
        let mut visit = |i: usize| {
            if dist[i] == u32::MAX {
                dist[i] = d;
                q.push_back(i);
            }
            if dist[i] == d {
                floor[i] = floor[i].max(floor[k]);
            }
        };
        if k >= w {
            visit(k - w)
        }
        if k + w < w * h {
            visit(k + w)
        }
        if k % w > 0 {
            visit(k - 1)
        }
        if k % w + 1 < w {
            visit(k + 1)
        }
    }
    let mut add = |face: Face| {
        let min = face.iter().map(|p| p[2]).fold(f64::INFINITY, f64::min);
        let max = face.iter().map(|p| p[2]).fold(f64::NEG_INFINITY, f64::max);
        let columns = bounds(face, 0, w, 0);
        for j in bounds(face, 1, h, 0) {
            for i in columns.clone() {
                let k = j * w + i;
                let z = floor[k] + scanner;
                if cells[k] != 1 && min <= z + BAND && max >= z - BAND && intersects(&face, i, j, z)
                {
                    cells[k] = 1;
                }
            }
        }
    };
    for face in risers {
        add(face)
    }
    for shape in [&mesh.walls, &mesh.trim].into_iter().flatten() {
        for t in shape.as_trimesh()?.triangles() {
            add([t.a, t.b, t.c].map(|p| [p.x, p.y, p.z]));
        }
    }
    Some(cells)
}

/// The cells a map of `grid` (width x height, `cell` m each) is sliced into, or
/// none for a size too large or empty.
fn dimensions(width: u32, height: u32, cell: f64) -> Option<(u32, u32)> {
    let dimension = |n: u32| (n as f64 * (cell / STEP)).next_down().ceil() as u32;
    let (w, h) = (dimension(width), dimension(height));
    let n = w as u64 * h as u64;
    (n != 0 && n <= MAX_CELLS).then_some((w, h))
}

/// The static LiDAR reference of the mesh in `file` at the scanner's height
/// `scanner`: its width, height and cell side, and one byte a cell (0 unknown,
/// 1 wall, 2 floor). `grid` is the scene's, `width` x `height` cells of `cell`.
pub fn reference_slice(
    file: &Path,
    width: u32,
    height: u32,
    cell: f64,
    grid: &str,
    scanner: f64,
) -> Option<(u32, u32, f64, Vec<u8>)> {
    if !scanner.is_finite()
        || !cell.is_finite()
        || cell <= 0.
        || grid.len() as u64 != width as u64 * height as u64
    {
        return None;
    }
    let (w, h) = dimensions(width, height, cell)?;
    let mesh = MeshScene::load(file, width as usize, height as usize, cell, grid).ok()?;
    Some((w, h, STEP, project(&mesh, w as usize, h as usize, scanner)?))
}

/// # Safety
/// Caller provides NUL-terminated UTF-8 strings and disjoint, aligned outputs.
/// A null cell buffer and zero capacity query dimensions without file I/O.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_scan_v1(
    path: *const c_char,
    width: u32,
    height: u32,
    cell: f64,
    grid: *const c_char,
    scanner: f64,
    info: *mut Reference,
    out: *mut u8,
    cap: u32,
) -> i32 {
    std::panic::catch_unwind(|| {
        if info.is_null()
            // SAFETY: `info` is not null, and the caller set its size.
            || unsafe { (*info).size } != size_of::<Reference>() as u32
            || !scanner.is_finite()
            || !cell.is_finite()
            || cell <= 0.
        {
            return -1;
        }
        let Some((w, h)) = dimensions(width, height, cell) else {
            return -1;
        };
        let n = w as u64 * h as u64;
        let spec = Reference {
            abi: 1,
            size: size_of::<Reference>() as u32,
            width: w,
            height: h,
            cell: STEP,
            scanner,
        };
        if out.is_null() && cap == 0 {
            // SAFETY: `info` is not null and writable for one `Reference`.
            unsafe { info.write(spec) }
            return n as i32;
        }
        if path.is_null() || grid.is_null() || out.is_null() || (cap as u64) < n {
            return -1;
        }
        // SAFETY: not null, and NUL-terminated by the caller's promise.
        let Ok(path) = unsafe { CStr::from_ptr(path) }.to_str() else {
            return -1;
        };
        // SAFETY: not null, and NUL-terminated by the caller's promise.
        let Ok(grid) = unsafe { CStr::from_ptr(grid) }.to_str() else {
            return -1;
        };
        let Some((.., cells)) =
            reference_slice(Path::new(path), width, height, cell, grid, scanner)
        else {
            return -1;
        };
        // SAFETY: `cells` is one byte for each of the `n` cells of `dimensions`, `out`
        // holds `cap >= n` and is another buffer; `info` was checked above.
        unsafe {
            std::ptr::copy_nonoverlapping(cells.as_ptr(), out, cells.len());
            info.write(spec)
        }
        n as i32
    })
    .unwrap_or(-2)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reference_of_more_cells_than_a_scene_can_hold_is_refused() {
        // 4096 x 4096 map cells of the slice's own size are the most.
        assert_eq!(dimensions(4096, 4096, STEP), Some((4096, 4096)));
        for (width, height, cell) in [
            (4097, 4096, STEP),
            (80, 60, 1e3),
            (1, 1, 1e300),
            (u32::MAX, u32::MAX, 0.05),
        ] {
            assert_eq!(
                dimensions(width, height, cell),
                None,
                "{width} {height} {cell}"
            );
        }
        let mut info = Reference {
            abi: 0,
            size: size_of::<Reference>() as u32,
            width: 0,
            height: 0,
            cell: 0.,
            scanner: 0.,
        };
        // SAFETY: a size query takes no strings and no cell buffer.
        let asked = unsafe {
            sweepersim_native_view_scan_v1(
                std::ptr::null(),
                80,
                60,
                1e3,
                std::ptr::null(),
                0.1,
                &mut info,
                std::ptr::null_mut(),
                0,
            )
        };
        assert_eq!(asked, -1);
    }
}
