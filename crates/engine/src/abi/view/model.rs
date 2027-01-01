// SPDX-License-Identifier: Apache-2.0
//! What the apps draw a robot from: the mesh files beside its description,
//! else a mesh made from the description's collision shapes. The apps read no
//! mesh files themselves.
use crate::abi::WriteFn;
pub use crate::description::mesh_file::{Image, Manifest, Material, Mesh, Part, Plate, BONES};
use crate::description::{self, include::Base, mesh_from_shapes};
use crate::messages::Message;
use crate::session::Removable;
use serde_json::{json, Value};
use std::ffi::{c_void, CStr};
use std::os::raw::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::path::{Path, PathBuf};
use sweepersim_error::Error;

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

/// The model of the robot that the description file `description` describes,
/// at the station that the description file `station` describes, where a scene
/// stands one. A mesh file that cannot be drawn costs the files, not the robot:
/// it is then made from the collision shapes, and `fault` says why.
pub fn robot_model(description: &Path, station: Option<&Path>) -> Result<RobotModel, Error> {
    let value = description
        .to_str()
        .ok_or_else(|| Error::damaged("the path of the description is not text"))?;
    let selected = description::resolve_value(value)?;
    // The meshes of a file that includes a model lie with that model.
    let folder = match &selected.base {
        Some(Base::Folder(folder)) => folder.clone(),
        Some(Base::BuiltIn(dir)) => shipped(dir).unwrap_or_default(),
        None => description.parent().unwrap_or(Path::new("")).to_path_buf(),
    };
    let robot = selected.robot;
    let profile = robot.model.profile;
    let removable: Vec<Removable> = robot.removable_parts().collect();
    let described = |name: &str| {
        let mesh = folder.join(name);
        mesh.join("scene.json")
            .is_file()
            .then(|| Mesh::read(&mesh, profile, &removable))
    };
    let mut fault = None;
    let files = match described("robot") {
        Some(Ok(mesh)) => Some(mesh),
        Some(Err(why)) => {
            fault = Some(
                Message::MeshRobotFromShapes {
                    why: &why.to_string(),
                }
                .text(),
            );
            None
        }
        None => None,
    };
    let mesh = match files {
        Some(mesh) => mesh,
        None => {
            let (manifest, data) = robot.model.mesh();
            Mesh::made(manifest.to_string().as_bytes(), data, profile)?
        }
    };
    let station = match described("dock") {
        Some(Ok(drawing)) => Some(drawing),
        broken => {
            if let Some(Err(why)) = broken {
                fault.get_or_insert_with(|| {
                    Message::MeshStationDrawing {
                        why: &why.to_string(),
                    }
                    .text()
                });
            }
            // A robot with a station of its own meets that one.
            let made = shapes(robot.station, station, profile);
            made.unwrap_or_else(|why| {
                fault.get_or_insert(why.to_string());
                None
            })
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
        fitted_at_start: Removable::ALL
            .map(|part| robot.has_removable(part) && robot.fitted_at_start(part)),
        fault,
    })
}

/// The folder of a built-in robot among the files that come with the program:
/// beside it, in the bundle's resources, or at the root of a build tree.
fn shipped(dir: &str) -> Option<PathBuf> {
    let program = std::env::current_exe().ok()?;
    let mut places = program.ancestors().skip(1).take(4).flat_map(|above| {
        ["robots", "Resources/robots"].map(|robots| above.join(robots).join(dir))
    });
    let found = places.find(|folder| folder.join("robot").is_dir());
    // A test's program may lie in a build folder anywhere.
    #[cfg(test)]
    let found = found.or_else(|| {
        let tree = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
        Some(tree.join(dir)).filter(|folder| folder.join("robot").is_dir())
    });
    found
}

/// A station made from its collision shapes: the robot's own, else the one the
/// file `scene` describes.
fn shapes(own: Option<&str>, scene: Option<&Path>, profile: u32) -> Result<Option<Mesh>, Error> {
    let read = |file: &Path| {
        std::fs::read_to_string(file)
            .map_err(|e| Error::io(format!("dock {}: {e}", file.display()), e))
    };
    let Some(text) = own
        .map(|text| Ok(text.to_string()))
        .or_else(|| scene.map(read))
        .transpose()?
    else {
        return Ok(None);
    };
    let (manifest, data) = mesh_from_shapes::station(&text, profile)?;
    Mesh::made(manifest.to_string().as_bytes(), data, profile).map(Some)
}

/// A scene's drawing, in the format of a robot's mesh: the directory, or its
/// `scene.json`. Its vertices are map metres.
pub fn scene_drawing(path: &Path) -> Result<Mesh, Error> {
    let manifest = path.file_name().is_some_and(|name| name == "scene.json");
    let folder = if manifest {
        path.parent().unwrap_or(Path::new(""))
    } else {
        path
    };
    Mesh::read(folder, 0, &[])
}

/// Hands over a model: first a JSON text with `profile`, `radius`, `height`,
/// `rpm`, `fitted` (the ids of the removable parts on as a run starts),
/// `fault` (text or null) and `meshes`, the robot's and then, where
/// there is one, the station's: each the fields of `scene.json` with
/// `textures`, the file names. Then, for each mesh, its vertices with their
/// indices and the file of each texture, in the order of the names. Returns 0,
/// or 1 after handing over why there is no model.
///
/// # Safety
/// `description` must be a C string, `station` one or null, and `output` must
/// accept `user`. The bytes are valid only during the call that hands them over.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_model_v1(
    description: *const c_char,
    station: *const c_char,
    output: Option<WriteFn>,
    user: *mut c_void,
) -> i32 {
    let Some(output) = output else { return 1 };
    // SAFETY: the caller's `output` accepts `user`; the bytes live through the
    // call.
    let give = |bytes: &[u8]| unsafe { output(user, bytes.as_ptr(), bytes.len()) };
    let read = catch_unwind(AssertUnwindSafe(|| {
        if description.is_null() {
            return Err(Error::damaged("no description is named"));
        }
        let text = |path| {
            // SAFETY: both paths given to `text` are not null, and the caller passes
            // C strings.
            unsafe { CStr::from_ptr(path) }
                .to_str()
                .map_err(|e| Error::damaged(e.to_string()).caused_by(e))
        };
        let station = (!station.is_null()).then(|| text(station)).transpose()?;
        robot_model(Path::new(text(description)?), station.map(Path::new))
    }));
    let model = match read {
        Ok(Ok(model)) => model,
        Ok(Err(why)) => {
            give(why.to_string().as_bytes());
            return 1;
        }
        Err(_) => {
            give(super::super::PANICKED.as_bytes());
            return 1;
        }
    };
    let meshes: Vec<&Mesh> = std::iter::once(&model.robot)
        .chain(&model.station)
        .collect();
    let described: Vec<Value> = meshes.iter().map(|mesh| described(mesh)).collect();
    let fitted: Vec<&str> = Removable::ALL
        .into_iter()
        .filter(|&part| model.fitted_at_start[part as usize])
        .map(Removable::id)
        .collect();
    let head = json!({"profile": model.profile, "radius": model.radius, "height": model.height,
                      "rpm": model.rpm, "fitted": fitted, "fault": model.fault, "meshes": described});
    give(head.to_string().as_bytes());
    for mesh in meshes {
        give_files(mesh, &give);
    }
    0
}

/// The fields of `scene.json` with `textures`, the file names.
fn described(mesh: &Mesh) -> Value {
    let mut value = serde_json::to_value(&mesh.manifest).unwrap_or_default();
    value["textures"] = json!(mesh.textures.keys().collect::<Vec<_>>());
    value
}

/// The vertices with the indices, then the file of each texture, in the order of
/// the names.
fn give_files(mesh: &Mesh, give: &impl Fn(&[u8])) {
    give(&mesh.data);
    for image in mesh.textures.values() {
        give(&image.file);
    }
}

/// Hands over a scene's drawing as [`sweepersim_native_view_model_v1`] hands
/// over one mesh: the JSON text of its `scene.json` with `textures`, the
/// vertices with their indices, and the file of each texture. Returns 0, or 1
/// after handing over why there is none.
///
/// # Safety
/// `path` must be a C string and `output` must accept `user`. The bytes are
/// valid only during the call that hands them over.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_drawing_v1(
    path: *const c_char,
    output: Option<WriteFn>,
    user: *mut c_void,
) -> i32 {
    let Some(output) = output else { return 1 };
    // SAFETY: the caller's `output` accepts `user`; the bytes live through the
    // call.
    let give = |bytes: &[u8]| unsafe { output(user, bytes.as_ptr(), bytes.len()) };
    let read = catch_unwind(AssertUnwindSafe(|| {
        if path.is_null() {
            return Err(Error::damaged("no drawing is named"));
        }
        // SAFETY: not null, and the caller passes a C string.
        let path = unsafe { CStr::from_ptr(path) }
            .to_str()
            .map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        scene_drawing(Path::new(path))
    }));
    match read {
        Ok(Ok(mesh)) => {
            give(described(&mesh).to_string().as_bytes());
            give_files(&mesh, &give);
            0
        }
        Ok(Err(why)) => {
            give(why.to_string().as_bytes());
            1
        }
        Err(_) => {
            give(super::super::PANICKED.as_bytes());
            1
        }
    }
}
