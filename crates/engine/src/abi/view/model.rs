// SPDX-License-Identifier: Apache-2.0
//! What the apps draw a robot from: the mesh files beside its description,
//! else a mesh made from the description's collision shapes. The apps read no
//! mesh files themselves.
use crate::messages::Message;
use crate::description;
use crate::session::Removable;
pub use crate::description::mesh_file::{Image, Manifest, Material, Mesh, Part, Plate, BONES};
use serde_json::{json, Value};
use std::ffi::{c_void, CStr};
use std::os::raw::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::Path;

pub struct RobotModel {
    pub robot: Mesh,
    /// The mesh of its station, where there is one.
    pub station: Option<Mesh>,
    /// The number the run's samples of this robot carry.
    pub profile: u32,
    /// Of the shell and of the highest part above the floor, millimetres.
    pub radius: f64,
    pub height: f64,
    /// Of the main and the side brushes.
    pub rpm: [f64; 2],
    /// Which removable parts are on when a run starts, in the order of
    /// [`Removable::ALL`].
    pub fitted_at_start: [bool; 3],
    /// Why a mesh file is not drawn, for the user.
    pub fault: Option<String>,
}

/// The model of the robot that the description file `description` describes.
/// A mesh file that cannot be drawn costs the files, not the robot: it is then
/// made from the collision shapes, and `fault` says why.
pub fn robot_model(description: &Path) -> Result<RobotModel, String> {
    let value = description.to_str().ok_or("the path of the description is not text")?;
    let robot = description::resolve_value(value)?.robot;
    let profile = robot.model.profile;
    let removable: Vec<Removable> = robot.removable_parts().collect();
    let folder = description.parent().unwrap_or(Path::new(""));
    let described = |name: &str| {
        let mesh = folder.join(name);
        mesh.join("scene.json").is_file().then(|| Mesh::read(&mesh, profile, &removable))
    };
    let mut fault = None;
    let files = match described("robot") {
        Some(Ok(mesh)) => Some(mesh),
        Some(Err(why)) => {
            fault = Some(Message::MeshRobotFromShapes { why: &why }.text());
            None
        }
        None => None,
    };
    let (mesh, station) = match files {
        Some(mesh) => match described("dock") {
            Some(Ok(station)) => (mesh, Some(station)),
            Some(Err(why)) => {
                fault = Some(Message::MeshNoStation { why: &why }.text());
                (mesh, None)
            }
            None => (mesh, None),
        },
        // A station beside a made robot is not drawn.
        None => {
            let (manifest, data) = robot.model.mesh();
            (Mesh::made(manifest.to_string().as_bytes(), data, profile)?, None)
        }
    };
    let geometry = robot.geometry();
    Ok(RobotModel {
        robot: mesh,
        station,
        profile,
        radius: geometry.radius * 1000.0,
        height: geometry.height * 1000.0,
        rpm: [
            geometry.main_brush.map_or(0.0, |b| b.rpm),
            geometry.side_brushes.first().map_or(0.0, |b| b.rpm_normal),
        ],
        fitted_at_start: Removable::ALL.map(|part| robot.has_removable(part) && robot.fitted_at_start(part)),
        fault,
    })
}

type Output = unsafe extern "C" fn(*mut c_void, *const u8, usize);

/// Hands over a model: first a JSON text with `profile`, `radius`, `height`,
/// `rpm`, `fitted` (the ids of the removable parts on as a run starts),
/// `fault` (text or null) and `meshes`, the robot's and then, where
/// there is one, the station's: each the fields of `scene.json` with
/// `textures`, the file names. Then, for each mesh, its vertices with their
/// indices and the file of each texture, in the order of the names. Returns 0,
/// or 1 after handing over why there is no model.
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
    let meshes: Vec<&Mesh> = std::iter::once(&model.robot).chain(&model.station).collect();
    let described: Vec<Value> = meshes
        .iter()
        .map(|mesh| {
            let mut value = serde_json::to_value(&mesh.manifest).unwrap_or_default();
            value["textures"] = json!(mesh.textures.keys().collect::<Vec<_>>());
            value
        })
        .collect();
    let fitted: Vec<&str> = Removable::ALL
        .into_iter()
        .filter(|&part| model.fitted_at_start[part as usize])
        .map(Removable::id)
        .collect();
    let head = json!({"profile": model.profile, "radius": model.radius, "height": model.height,
                      "rpm": model.rpm, "fitted": fitted, "fault": model.fault, "meshes": described});
    give(head.to_string().as_bytes());
    for mesh in meshes {
        give(&mesh.data);
        for image in mesh.textures.values() {
            give(&image.file);
        }
    }
    0
}
