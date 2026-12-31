// SPDX-License-Identifier: Apache-2.0
//! A scene file, before there is a session: its `lidar` command, its station
//! and whether its generated geometry would load.
use super::*;
use sweepersim_error::Error;

/// Check a scene's generated geometry as a session would load it: the mesh
/// against its grid, each region of the surface file against the mesh's floor,
/// and the soft bodies. Which surfaces a robot knows is checked when a session
/// with that robot opens the scene.
pub fn check_scene_geometry(
    (width, height, cell, grid): (usize, usize, f64, &str),
    start: [f64; 3],
    mesh: Option<&str>,
    surface: Option<&str>,
    soft: Option<&str>,
) -> Result<(), Error> {
    let mesh = mesh
        .map(|text| crate::scene::mesh::MeshScene::parse(text, width, height, cell, grid))
        .transpose()?;
    if let Some(text) = surface {
        let surface =
            crate::scene::floor_relief::Surface::parse(text, width, height, cell, grid, start)?;
        for (i, region) in surface.regions.iter().enumerate() {
            let mesh = mesh
                .as_ref()
                .ok_or_else(|| Error::fault("floor regions need a mesh"))?;
            crate::scene::geometry_files::Ground::region_triangles(mesh, i, region)?;
        }
    }
    if let Some(text) = soft {
        for (i, body) in crate::physics::soft::parse(text)?.iter().enumerate() {
            if let Some(mesh) = &mesh {
                body.check_mesh(mesh)
                    .map_err(|e| Error::fault(format!("soft body {} {e}", i + 1)).caused_by(e))?;
            }
        }
    }
    Ok(())
}

/// The `lidar ...` command for a scene file: the JSON scene format, or a
/// file that already holds the command; the geometry it names comes with it
/// (see `scene::geometry_files`).
pub(super) fn scene_command(asset: &Path, start: &StartPose) -> SessionResult<String> {
    let command =
        crate::scene::json::scene_file(asset).map_err(|e| SessionError::InvalidArgument {
            detail: e.to_string(),
        })?;
    let StartPose::World(pose) = start else {
        return Ok(command);
    };
    if pose.position_m[2] != 0.0 || pose.rpy_rad[0] != 0.0 || pose.rpy_rad[1] != 0.0 {
        return unsupported(
            "create",
            "the planar drive model starts on the floor, level",
        );
    }
    let mut words: Vec<String> = command.split_ascii_whitespace().map(String::from).collect();
    if words.len() < 8 {
        return invalid("short scene command");
    }
    words[4] = pose.position_m[0].to_string();
    words[5] = pose.position_m[1].to_string();
    words[6] = pose.rpy_rad[2].to_string();
    Ok(words.join(" "))
}

/// The station a scene file stands up: its description and `[x, y, yaw]`.
pub fn scene_station(asset: &Path) -> SessionResult<Option<(String, [f64; 3])>> {
    let invalid_scene = |detail: String| SessionError::InvalidArgument { detail };
    let command = scene_command(asset, &StartPose::Dock)?;
    let spec = crate::scene::command::SceneSpec::parse(&command)
        .map_err(|e| invalid_scene(e.to_string()))?;
    let read = |placed: crate::dock::Placement| {
        let text = std::fs::read_to_string(&placed.file);
        text.map(|text| (text, placed.at))
            .map_err(|e| invalid_scene(format!("dock {}: {e}", placed.file.display())))
    };
    spec.ground.dock.map(read).transpose()
}

/// Where the robot `robot` names stands seated in the scene's station, or in
/// its own where the scene stands one, if the scene has a station and the robot
/// has charging contacts.
pub fn scene_berth(asset: &Path, robot: &str) -> Result<Option<Berth>, Error> {
    let facts = robot_facts(robot)?;
    let station = scene_station(asset).map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
    let berth = station
        .zip(facts.contacts_ahead_m)
        .map(|((description, at), ahead)| {
            Berth::new(facts.station.unwrap_or(&description), at, ahead)
        });
    berth.transpose()
}

#[test]
fn compass_field_preserves_dock_approach_and_explicit_start_override() {
    let path = std::env::temp_dir().join(format!(
        "sweepersim-field-start-{}.json",
        std::process::id()
    ));
    std::fs::write(
        &path,
        r#"{"width":1,"height":1,"cell":4,"grid":".",
        "start":[3,3,3],"dockApproach":[1,2,0.5],"dockFile":"dock.sdf",
        "dock":[0,1.5,0],"magneticFieldUt":[12.5,0,-42]}"#,
    )
    .unwrap();
    let approach = scene_command(&path, &StartPose::Dock).unwrap();
    let at = Pose {
        position_m: [2., 1., 0.],
        rpy_rad: [0., 0., -0.5],
    };
    let world = scene_command(&path, &StartPose::World(at)).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(approach.starts_with("lidar 1 1 4 1 2 0.5 . "));
    assert!(approach.contains("dock=0,1.5,0,"));
    assert!(approach.contains("magneticFieldUt=12.5,0,-42"));
    assert_eq!(world, approach.replacen(" 1 2 0.5 ", " 2 1 -0.5 ", 1));
}
