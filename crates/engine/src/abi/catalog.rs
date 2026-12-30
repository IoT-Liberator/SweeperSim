// SPDX-License-Identifier: Apache-2.0
//! The robots as JSON, for the apps.

use sweepersim_error::Error;
use super::{WriteFn, FAILED, OK, PANIC};
use crate::host::{EngineHost, HostSettings};
use crate::description::ImageKind;
use crate::session::{Geometry, RangerKind, RobotCommand, RobotDescriptor, SessionHost};
use serde_json::{json, Value};
use std::{
    ffi::{c_char, c_int, c_void, CStr},
    panic::{catch_unwind, AssertUnwindSafe},
    path::PathBuf,
};

/// Every built-in robot, then those of the description files in `extra_json`
/// (a JSON array of paths or `--robot` values; null for none), passed to `out`
/// in one call as `{"version": 1, "robots": [...]}`; session.h states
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
    out: Option<WriteFn>,
    user: *mut c_void,
) -> c_int {
    catch_unwind(AssertUnwindSafe(|| {
        let Some(out) = out else { return FAILED };
        let paths = |json: *const c_char| -> Result<Vec<PathBuf>, Error> {
            if json.is_null() {
                return Ok(Vec::new());
            }
            // SAFETY: not null, and NUL-terminated by the caller's promise.
            let text = unsafe { CStr::from_ptr(json) }.to_str().map_err(|e| Error::refused(e.to_string()).caused_by(e))?;
            serde_json::from_str(text).map_err(|e| Error::refused(e.to_string()).caused_by(e))
        };
        let extra = paths(extra_json);
        let examples = paths(examples_json);
        let listed = extra.and_then(|extra| EngineHost::new(HostSettings::default()).catalog(&extra).map_err(|e| Error::refused(e.to_string()).caused_by(e)));
        let (status, text) = match listed {
            Ok(robots) => {
                match examples {
                    Ok(examples) => {
                        let examples = crate::host::read_firmware(&examples);
                        let robots: Vec<Value> = robots.iter().map(|r| robot(r, &examples)).collect();
                        (OK, json!({"version": 1, "robots": robots}).to_string())
                    }
                    Err(message) => (FAILED, message.to_string()),
                }
            }
            Err(message) => (FAILED, message.to_string()),
        };
        // SAFETY: `out` is callable with `user`, by the caller's promise; `text` lives
        // through the call.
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
                "map_saving": i.map_saving, "robot_map": i.robot_map, "console_input": i.console_input}))
                .collect::<Vec<_>>()}))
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
    let removable: Vec<Value> = r.removable.iter()
        .map(|&(part, fitted)| json!({"id": part.id(), "fitted": fitted, "libraries": part.read_by_libraries()}))
        .collect();
    json!({"name": r.model.id, "sdf": r.model.sdf.to_string_lossy(), "geometry": geometry(&r.geometry),
        "profile": r.profile, "processors": processors, "choices": choices,
        "libraries_only": r.libraries_only, "library_robot_map": r.library_robot_map, "buttons": r.buttons, "board_names": r.board_names, "keys_on_robot": r.keys_on_robot, "commands": commands(r.commands), "removable": removable, "offered": offered})
}

/// Commands as the apps list them, each with the key of its title.
pub(super) fn commands(commands: &[RobotCommand]) -> Vec<Value> {
    commands.iter().map(|c| json!({"id": c.id, "title": c.title.code()})).collect()
}

fn geometry(g: &Geometry) -> Value {
    json!({
        "radius": g.radius,
        "height": g.height,
        "bumper_coverage": g.bumper_coverage,
        "bumper_trigger": g.bumper_trigger,
        "wheels": g.wheels.map(|w| json!({"position": w.position, "radius": w.radius, "width": w.width,
            "ticks_per_rev": w.ticks_per_rev, "sample_hz": w.sample_hz})),
        "rangers": g.rangers.iter().map(|r| json!({"name": r.name, "kind": match r.kind {
                RangerKind::Floor => "floor", RangerKind::Wall => "wall", RangerKind::Proximity => "proximity" },
            "position": r.position, "yaw": r.yaw, "trigger": r.trigger})).collect::<Vec<_>>(),
        "lidar": g.lidar.map(|l| json!({"position": l.position, "turret_radius": l.turret_radius,
            "samples": l.samples})),
        "imu": g.imu,
        "dock_receivers": g.dock_receivers,
        "main_brush": g.main_brush.map(|b| json!({"position": b.position, "width": b.width, "rpm": b.rpm})),
        "side_brushes": g.side_brushes.iter().map(|b| json!({"position": b.position, "sweep_radius": b.sweep_radius,
            "rpm_normal": b.rpm_normal, "rpm_wall_follow": b.rpm_wall_follow})).collect::<Vec<_>>(),
        "drive_limits": g.drive_limits,
    })
}
