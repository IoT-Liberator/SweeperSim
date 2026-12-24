// SPDX-License-Identifier: Apache-2.0
//! The robots as JSON, for the apps.

use super::*;
use crate::host::{EngineHost, HostSettings};
use crate::robot::ImageKind;
use crate::session::{Geometry, RangerKind, RobotDescriptor, SessionHost};
use serde_json::{json, Value};

/// Every built-in robot, then those of the description files in `extra_json`
/// (a JSON array of paths or `--robot` values; null for none), passed to `out`
/// in one call as `{"version": 1, "robots": [...]}`; native-options.h states
/// the members. `examples_json` is a JSON array of the firmware libraries the
/// caller brings (null for none); each robot's `offered` says which of them it
/// is offered first. On failure returns 1 and passes the reason instead.
///
/// # Safety
/// `extra_json` and `examples_json` are null or NUL-terminated strings; `out`
/// is callable with `user` and keeps no pointer to the bytes.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_catalog_v1(
    extra_json: *const c_char,
    examples_json: *const c_char,
    out: Option<OutputFn>,
    user: *mut c_void,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(out) = out else { return ERROR };
        let paths = |json: *const c_char| -> Result<Vec<PathBuf>, String> {
            if json.is_null() {
                return Ok(Vec::new());
            }
            // SAFETY: not null, and NUL-terminated by the caller's promise.
            let text = unsafe { CStr::from_ptr(json) }.to_str().map_err(|e| e.to_string())?;
            serde_json::from_str(text).map_err(|e| e.to_string())
        };
        let extra = paths(extra_json);
        let examples = paths(examples_json);
        let listed = extra.and_then(|extra| EngineHost::new(HostSettings::default()).catalog(&extra).map_err(|e| e.to_string()));
        let (status, text) = match listed {
            Ok(robots) => {
                match examples {
                    Ok(examples) => {
                        let examples = crate::host::read_firmware(&examples);
                        let robots: Vec<Value> = robots.iter().map(|r| robot(r, &examples)).collect();
                        (OK, json!({"version": 1, "robots": robots}).to_string())
                    }
                    Err(message) => (ERROR, message),
                }
            }
            Err(message) => (ERROR, message),
        };
        unsafe { out(user, text.as_ptr(), text.len()) };
        status
    }))
    .unwrap_or(PANIC)
}

fn robot(r: &RobotDescriptor, examples: &[crate::host::ExampleFirmware]) -> Value {
    let offered: serde_json::Map<String, Value> = crate::host::offered_firmware(&r.model.sdf.to_string_lossy(), examples)
        .into_iter()
        .map(|(slot, file)| (slot, Value::from(file.to_string_lossy())))
        .collect();
    let processors: Vec<Value> = r.processors.iter()
        .map(|p| json!({"slot": p.slot.0, "role": p.role, "chip": p.chip, "core": p.core, "linux": p.linux,
            "images": p.images.iter().map(|i| json!({"files": i.files, "warning": i.warning.as_ref().map(|w| w.text()),
                "map_saving": i.map_saving})).collect::<Vec<_>>()}))
        .collect();
    let choices: Vec<serde_json::Map<String, Value>> = r.choices.iter().map(|set| {
        set.iter().map(|(slot, kind)| {
            let kind = match kind {
                ImageKind::Image => "image",
                ImageKind::RegisterLibrary => "register_library",
                ImageKind::FirmwareLibrary => "firmware_library",
            };
            (slot.0.clone(), Value::from(kind))
        }).collect()
    }).collect();
    json!({"name": r.model.id, "sdf": r.model.sdf.to_string_lossy(), "geometry": geometry(&r.geometry),
        "profile": r.profile, "processors": processors, "choices": choices,
        "libraries_only": r.libraries_only, "mcu_bench": r.mcu_bench, "offered": offered})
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
