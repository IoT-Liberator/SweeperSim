// SPDX-License-Identifier: Apache-2.0
//! The robots as JSON, for the apps.

use super::*;
use crate::host::{EngineHost, HostSettings};
use crate::session::{Geometry, RangerKind, SessionHost};
use serde_json::{json, Value};

/// Every built-in robot, then those of the description files in `extra_json`
/// (a JSON array of paths or `--robot` values; null for none), as a JSON array
/// of `{"name", "sdf", "geometry"}` passed to `out` in one call. On failure
/// returns 1 and passes the reason instead.
///
/// # Safety
/// `extra_json` is null or a NUL-terminated string; `out` is callable with
/// `user` and keeps no pointer to the bytes.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_catalog(extra_json: *const c_char, out: Option<OutputFn>, user: *mut c_void) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(out) = out else { return ERROR };
        let extra = if extra_json.is_null() {
            Ok(Vec::new())
        } else {
            unsafe { CStr::from_ptr(extra_json) }.to_str().map_err(|e| e.to_string())
                .and_then(|text| serde_json::from_str::<Vec<PathBuf>>(text).map_err(|e| e.to_string()))
        };
        let listed = extra.and_then(|extra| EngineHost::new(HostSettings::default()).catalog(&extra).map_err(|e| e.to_string()));
        let (status, text) = match listed {
            Ok(robots) => {
                let robots: Vec<Value> = robots.iter().map(|r| {
                    json!({"name": r.model.id, "sdf": r.model.sdf.to_string_lossy(), "geometry": geometry(&r.geometry)})
                }).collect();
                (OK, Value::from(robots).to_string())
            }
            Err(message) => (ERROR, message),
        };
        unsafe { out(user, text.as_ptr(), text.len()) };
        status
    }))
    .unwrap_or(PANIC)
}

fn geometry(g: &Geometry) -> Value {
    json!({
        "radius": g.radius,
        "bumper_coverage": g.bumper_coverage,
        "bumper_trigger": g.bumper_trigger,
        "wheels": g.wheels.map(|w| json!({"position": w.position, "radius": w.radius, "width": w.width,
            "ticks_per_rev": w.ticks_per_rev, "sample_hz": w.sample_hz})),
        "rangers": g.rangers.iter().map(|r| json!({"name": r.name, "kind": match r.kind {
                RangerKind::Floor => "floor", RangerKind::Wall => "wall", RangerKind::Proximity => "proximity" },
            "position": r.position, "yaw": r.yaw, "trigger": r.trigger})).collect::<Vec<_>>(),
        "lidar": g.lidar.map(|l| json!({"position": l.position, "turret_radius": l.turret_radius})),
        "imu": g.imu,
        "dock_receivers": g.dock_receivers,
        "side_brushes": g.side_brushes,
    })
}
