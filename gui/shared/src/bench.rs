// SPDX-License-Identifier: Apache-2.0
//! Typed bench events to sweepersim-engine's view-bench.h. The handle owns the sweep,
//! preview state and last paired drive tick for one session.
use crate::strings as s;
use crate::{assets, stream::Beam, Live, Ray, Result};
use serde_json::Value;
use std::{
    collections::{BTreeMap, VecDeque},
    ffi::c_void,
    ptr::NonNull,
};

#[repr(C)]
#[derive(Default)]
struct Scan {
    abi: u32,
    size: u32,
    count: u32,
    hits: u32,
    last: u32,
    flags: u32,
    minimum: f64,
    maximum: f64,
    beams: *const Beam,
}
#[repr(C)]
#[derive(Default)]
struct Drive {
    abi: u32,
    size: u32,
    tick: u64,
    duty: f64,
    speed: f64,
}
unsafe extern "C" {
    fn sweepersim_native_view_bench_create_v1() -> *mut c_void;
    fn sweepersim_native_view_bench_free_v1(handle: *mut c_void);
    fn sweepersim_native_view_bench_scan_v1(
        handle: *mut c_void,
        mode: u32,
        x: f64,
        y: f64,
        rays: *const Beam,
        count: u32,
        out: *mut Scan,
    ) -> i32;
    fn sweepersim_native_view_bench_drive_v1(
        handle: *mut c_void,
        tick: u64,
        present: u32,
        left: f64,
        right: f64,
        vl: f64,
        vr: f64,
        out: *mut Drive,
    ) -> i32;
    fn sweepersim_native_view_bench_csv_v1(
        handle: *const c_void,
        format: u32,
        write: unsafe extern "C" fn(*mut c_void, *const u8, u32),
        ctx: *mut c_void,
    ) -> i32;
}

pub struct Bench(NonNull<c_void>);
// SAFETY: the engine's bench view is owned by this value alone and keeps
// nothing of the thread that made it.
unsafe impl Send for Bench {}
impl Drop for Bench {
    fn drop(&mut self) {
        unsafe { sweepersim_native_view_bench_free_v1(self.0.as_ptr()) }
    }
}
impl Bench {
    pub fn new() -> Result<Self> {
        NonNull::new(unsafe { sweepersim_native_view_bench_create_v1() })
            .map(Self)
            .ok_or_else(|| s::fault_cannot_create_bench_view())
    }

    pub fn update(
        &mut self,
        data: &Value,
        live: &mut Live,
        bins: usize,
        rays: &mut BTreeMap<usize, Ray>,
        trail: &mut VecDeque<(f64, f64)>,
    ) -> Result<bool> {
        self.drive(data, live)?;
        let lidar = &data["lidar"];
        let Some(samples) = lidar["rays"].as_array() else {
            return Ok(false);
        };
        live.rays = lidar["total"].as_u64().unwrap_or(live.rays);
        let mut batch = |mode, rows: &[Value]| -> Result<bool> {
            let input: Vec<_> = rows
                .iter()
                .filter_map(|row| {
                    let v = row.as_array().filter(|v| v.len() >= 7)?;
                    let tick = v[0].as_u64()?;
                    let bin = assets::ray_index(v[1].as_u64(), bins)?.try_into().ok()?;
                    let mut points = [0.; 5];
                    for (p, value) in points.iter_mut().zip(&v[2..]) {
                        *p = value.as_f64()?;
                    }
                    Some(Beam {
                        tick,
                        bin,
                        reserved: 0,
                        points,
                    })
                })
                .collect();
            let count = input
                .len()
                .try_into()
                .map_err(|_| s::fault_too_many_bench_rays())?;
            let size = size_of::<Scan>() as u32;
            let mut out = Scan {
                size,
                ..Scan::default()
            };
            let status = unsafe {
                sweepersim_native_view_bench_scan_v1(
                    self.0.as_ptr(),
                    mode,
                    live.x,
                    live.y,
                    input.as_ptr(),
                    count,
                    &mut out,
                )
            };
            if status != 0
                || out.abi != 1
                || out.size != size
                || (out.count != 0 && out.beams.is_null())
            {
                return Err(s::fault_bench_scan_abi_mismatch());
            }
            if out.flags & 1 != 0 {
                trail.clear();
            }
            if out.flags & 2 != 0 {
                trail.push_back((live.x, live.y));
            }
            // A pose-only update leaves the last sweep intact. Copy borrowed
            // rays before the next update, including an empty preview reset.
            if count != 0 || mode == 1 {
                rays.clear();
                if out.count != 0 {
                    for b in unsafe { std::slice::from_raw_parts(out.beams, out.count as usize) } {
                        let bin = b.bin as usize;
                        rays.insert(
                            bin,
                            Ray {
                                tick: b.tick,
                                bin,
                                points: b.points,
                            },
                        );
                    }
                }
            }
            Ok(count != 0)
        };
        let preview = lidar["preview"].as_array();
        if let Some(rows) = preview {
            batch(1, rows)?;
        }
        if preview.is_none() || !samples.is_empty() {
            batch(0, samples)
        } else {
            Ok(false)
        }
    }

    fn drive(&mut self, data: &Value, live: &mut Live) -> Result<()> {
        let motion = &data["motion"];
        let (Some(dl), Some(dr), Some(vl), Some(vr)) = (
            motion["duty"][0].as_f64(),
            motion["duty"][1].as_f64(),
            motion["wheels"][0].as_f64(),
            motion["wheels"][1].as_f64(),
        ) else {
            return Ok(());
        };
        let present = 1
            | (u32::from(data["sensors"].is_object()) << 1)
            | (u32::from(data["lidar"].is_object()) << 2);
        let size = size_of::<Drive>() as u32;
        let mut out = Drive {
            size,
            ..Drive::default()
        };
        match unsafe {
            sweepersim_native_view_bench_drive_v1(
                self.0.as_ptr(),
                live.ticks,
                present,
                dl,
                dr,
                vl,
                vr,
                &mut out,
            )
        } {
            0 => Ok(()),
            1 if out.abi == 1 && out.size == size && out.tick == live.ticks => {
                live.duty_l = dl;
                live.duty_r = dr;
                live.rim_l = vl;
                live.rim_r = vr;
                live.velocity = out.speed;
                Ok(())
            }
            _ => Err(s::fault_bench_drive_abi_mismatch()),
        }
    }

    pub fn csv(&self) -> String {
        let mut output = Vec::new();
        let rc = unsafe {
            sweepersim_native_view_bench_csv_v1(
                self.0.as_ptr(),
                1,
                crate::trace::append,
                std::ptr::from_mut(&mut output).cast(),
            )
        };
        if rc != 0 {
            return String::new();
        }
        String::from_utf8(output).unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    #[test]
    fn preview_timed_and_pose_only() {
        let mut bench = Bench::new().unwrap();
        let mut live = Live::default();
        let mut rays = BTreeMap::new();
        let mut trail = VecDeque::from([(1., 1.)]);
        let preview = json!({"lidar":{"preview":[[4,5,0,0,1,1,2]],"rays":[]}});
        assert!(!bench
            .update(&preview, &mut live, 8, &mut rays, &mut trail)
            .unwrap());
        assert_eq!(rays[&5].tick, 4);
        assert_eq!(trail, [(0., 0.)]);
        live.x = 0.004;
        let data = json!({"lidar":{"rays":[[10,2,0,0,3,4,5],[5,2,0,0,1,1,2],[8,8,0,0,4,5,6]]}});
        assert!(bench
            .update(&data, &mut live, 8, &mut rays, &mut trail)
            .unwrap());
        assert_eq!(rays.len(), 1);
        assert_eq!(rays[&2].tick, 10);
        assert_eq!(trail.len(), 1);
        live.x = 0.006;
        assert!(!bench
            .update(
                &json!({"lidar":{"rays":[]}}),
                &mut live,
                8,
                &mut rays,
                &mut trail
            )
            .unwrap());
        assert_eq!(trail, [(0., 0.), (0.006, 0.)]);
        assert_eq!(bench.csv().lines().nth(1), Some("2,10,0,0,3,4,5"));
    }
    #[test]
    fn drive_requires_complete_snapshot_once_per_tick() {
        let mut bench = Bench::new().unwrap();
        let mut row = json!({"motion":{"duty":[0.42,0.64],"wheels":[0.1,0.3]},"lidar":{}});
        let mut live = Live {
            ticks: 42,
            ..Live::default()
        };
        bench.drive(&row, &mut live).unwrap();
        assert_eq!(live.velocity, 0.);
        row["sensors"] = json!({});
        bench.drive(&row, &mut live).unwrap();
        assert_eq!((live.duty_l, live.rim_r, live.velocity), (0.42, 0.3, 0.2));
        row["motion"]["duty"][0] = json!(0.9);
        bench.drive(&row, &mut live).unwrap();
        assert_eq!(live.duty_l, 0.42);
        live.ticks += 1;
        bench.drive(&row, &mut live).unwrap();
        assert_eq!(live.duty_l, 0.9);
    }
}
