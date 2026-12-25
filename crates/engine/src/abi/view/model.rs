// SPDX-License-Identifier: Apache-2.0
//! What the apps draw a robot from: the mesh files beside its description,
//! else a mesh made from the description's collision shapes.
use crate::robot;
use serde_json::{json, Value};
use std::ffi::{c_void, CStr};
use std::os::raw::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};

/// One mesh: the robot, or its station.
pub enum RobotMesh {
    /// A directory holding `scene.json`, `mesh.bin` and the textures.
    Files(PathBuf),
    Made { manifest: String, data: Vec<u8> },
}

pub struct RobotModel {
    /// The robot's mesh and, where there is one, its station's.
    pub meshes: Vec<RobotMesh>,
    /// The number the run's samples of this robot carry.
    pub profile: u32,
    /// Of the shell and of the highest part above the floor, millimetres.
    pub radius: f64,
    pub height: f64,
    /// Of the main and the side brushes.
    pub rpm: [f64; 2],
}

/// The model of the robot that the description file `description` describes.
pub fn robot_model(description: &Path) -> Result<RobotModel, String> {
    let value = description.to_str().ok_or("the path of the description is not text")?;
    let robot = robot::resolve_value(value)?.robot;
    let folder = description.parent().unwrap_or(Path::new(""));
    let mesh = folder.join("robot");
    let meshes = if mesh.join("scene.json").is_file() {
        let station = folder.join("dock");
        let station = station.join("scene.json").is_file().then_some(station);
        [Some(mesh), station].into_iter().flatten().map(RobotMesh::Files).collect()
    } else {
        let (manifest, data) = robot.model.mesh();
        vec![RobotMesh::Made { manifest: manifest.to_string(), data }]
    };
    let geometry = robot.geometry();
    Ok(RobotModel {
        meshes,
        profile: robot.model.profile,
        radius: geometry.radius * 1000.0,
        height: geometry.height * 1000.0,
        rpm: [
            geometry.main_brush.map_or(0.0, |b| b.rpm),
            geometry.side_brushes.first().map_or(0.0, |b| b.rpm_normal),
        ],
    })
}

type Output = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// Hands over a model: first a JSON text with `profile`, `radius`, `height`,
/// `rpm` and `meshes`, each either `{"folder": ...}` or `{"made": manifest}`,
/// then, in the same order, the data of each mesh that was made. Returns 0, or
/// 1 after handing over why there is no model.
///
/// # Safety
/// `description` must be a C string and `output` must accept `user`. The bytes
/// are valid only during the call that hands them over.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_model_v1(
    description: *const c_char,
    output: Option<Output>,
    user: *mut c_void,
) -> i32 {
    let Some(output) = output else { return 1 };
    let give = |bytes: &[u8]| unsafe { output(user, bytes.as_ptr(), bytes.len()) };
    let read = catch_unwind(AssertUnwindSafe(|| {
        if description.is_null() {
            return Err("no description is named".to_string());
        }
        let path = unsafe { CStr::from_ptr(description) }.to_str().map_err(|e| e.to_string())?;
        robot_model(Path::new(path))
    }));
    let model = match read {
        Ok(Ok(model)) => model,
        Ok(Err(why)) => {
            give(why.as_bytes());
            return 1;
        }
        Err(_) => return 1,
    };
    let meshes: Vec<Value> = model
        .meshes
        .iter()
        .map(|mesh| match mesh {
            RobotMesh::Files(folder) => json!({"folder": folder}),
            RobotMesh::Made { manifest, .. } => json!({"made": serde_json::from_str::<Value>(manifest).unwrap_or_default()}),
        })
        .collect();
    let head = json!({"profile": model.profile, "radius": model.radius, "height": model.height,
                      "rpm": model.rpm, "meshes": meshes});
    give(head.to_string().as_bytes());
    for mesh in &model.meshes {
        if let RobotMesh::Made { data, .. } = mesh {
            give(data);
        }
    }
    0
}
