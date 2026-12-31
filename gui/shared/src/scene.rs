// SPDX-License-Identifier: Apache-2.0
//! A scene file and its display mesh.
use crate::robot_model::{triangle, Figures, Model};
use crate::strings as s;
use crate::{err, Result};
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
    sync::Arc,
};
use sweepersim_engine::view::scene_drawing;

#[derive(serde::Deserialize)]
pub struct Scene {
    pub name: Option<String>,
    pub grid: String,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub mesh: Option<String>,
    pub soft: Option<String>,
    pub view: Option<String>,
    pub dock: Option<Vec<f64>>,
    /// The station's description: without one `dock` is only a marker.
    #[serde(rename = "dockFile")]
    pub dock_file: Option<String>,
    pub segments: Option<Vec<Room>>,
}
#[derive(serde::Deserialize)]
pub struct Room {
    pub name: String,
    pub x: f64,
    pub y: f64,
}
impl Scene {
    pub fn read(path: &Path) -> Result<Self> {
        let unreadable = |why: String| s::error_unreadable(&path.display().to_string(), &why);
        let text = fs::read(path).map_err(|e| unreadable(err(e)))?;
        let scene: Self = serde_json::from_slice(&text).map_err(|e| unreadable(err(e)))?;
        if scene.width.checked_mul(scene.height) != Some(scene.grid.len())
            || scene.grid.is_empty()
            || scene.cell <= 0.
        {
            return Err(unreadable(s::fault_invalid_scene()));
        }
        Ok(scene)
    }
    /// The station this scene, read from `file`, stands: its description and
    /// `[x, y, yaw]`.
    pub fn station(&self, file: &Path) -> Option<(PathBuf, [f64; 3])> {
        let at = <[f64; 3]>::try_from(self.dock.as_deref()?).ok()?;
        let folder = file.parent().unwrap_or(Path::new("."));
        Some((folder.join(self.dock_file.as_ref()?), at))
    }
    /// Whether no brush marks the floor at `(x, y)`: in a scene drawn from its
    /// grid, on a wall, on unknown ground and outside it.
    pub fn floorless(&self, x: f64, y: f64) -> bool {
        if self.mesh.is_some() {
            return false;
        }
        let (i, j) = ((x / self.cell).floor(), (y / self.cell).floor());
        if i < 0. || j < 0. || i >= self.width as f64 || j >= self.height as f64 {
            return true;
        }
        let cell = self
            .grid
            .as_bytes()
            .get(j as usize * self.width + i as usize);
        let floorless = crate::choices::brushes().floorless.as_bytes();
        cell.is_none_or(|c| floorless.contains(c))
    }
    pub fn extent(&self) -> (f64, f64) {
        (
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        )
    }
}
#[derive(Deserialize)]
struct DisplayFile {
    grid: String,
    groups: BTreeMap<String, Vec<f32>>,
}
/// What a scene's mesh is drawn from.
pub enum Display {
    /// The triangles of a display file: position, normal and colour.
    Flat(Vec<[f32; 9]>),
    /// A drawing in the robots' mesh format, in map metres.
    Drawing(Arc<Model>),
}
impl Default for Display {
    fn default() -> Self {
        Self::Flat(Vec::new())
    }
}
impl Display {
    /// There is nothing to draw: the floor plan stands for the scene.
    pub fn is_empty(&self) -> bool {
        matches!(self, Self::Flat(vertices) if vertices.is_empty())
    }
}
/// Reads files: not on the thread that draws.
pub fn mesh(file: &Path, scene: &Scene) -> Result<Display> {
    let Some(mesh) = &scene.mesh else {
        return Ok(Display::default());
    };
    let display = file
        .parent()
        .unwrap_or(Path::new("."))
        .join(scene.view.clone().unwrap_or_else(|| format!("{mesh}.view")));
    if display.is_dir() || display.file_name().is_some_and(|n| n == "scene.json") {
        let drawing = scene_drawing(&display).map_err(|e| e.to_string())?;
        let model = Model::new(0, drawing, None, Figures::default(), None);
        return Ok(Display::Drawing(Arc::new(model)));
    }
    if fs::metadata(&display).map_err(err)?.len() > 256 * 1024 * 1024 {
        return Err(s::fault_display_mesh_too_large());
    }
    let m: DisplayFile = serde_json::from_slice(&fs::read(display).map_err(err)?).map_err(err)?;
    if m.grid != scene.grid || m.groups.values().map(Vec::len).sum::<usize>() > 9000000 {
        return Err(s::fault_inconsistent_display_geometry());
    }
    let mut data = vec![];
    for (name, vertices) in m.groups {
        let color = name.parse::<u32>().map_err(err)?;
        if color > 0xffffff || vertices.len() % 9 != 0 || vertices.iter().any(|v| !v.is_finite()) {
            return Err(s::fault_invalid_display_mesh());
        }
        let rgb = [16, 8, 0].map(|s| ((color >> s) & 255u32) as f32 / 255.);
        for tri in vertices.chunks_exact(9) {
            triangle(&mut data, tri, rgb);
        }
    }
    Ok(Display::Flat(data))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn no_brush_marks_walls_or_unknown_ground_of_a_grid_scene() {
        let read = |more: &str| -> Scene {
            let text = format!(r##"{{"width":2,"height":2,"cell":0.5,"grid":".#?A"{more}}}"##);
            serde_json::from_str(&text).expect("a scene")
        };
        let at = [
            (0.2, 0.2),
            (0.7, 0.2),
            (0.2, 0.7),
            (0.7, 0.7),
            (-0.1, 0.2),
            (0.2, 1.1),
        ];
        let plain = read("");
        assert_eq!(
            at.map(|(x, y)| plain.floorless(x, y)),
            [false, true, true, false, true, true]
        );
        // A mesh is drawn with depth: its walls hide what lies in them.
        let meshed = read(r#","mesh":"room.mesh""#);
        assert!(at.iter().all(|&(x, y)| !meshed.floorless(x, y)));
    }

    /// A made-up 2 x 1 m room in the robots' mesh format, metres: a textured
    /// floor and a glass pane, in that order of materials and the other in the
    /// file.
    fn room(folder: &Path) {
        std::fs::create_dir_all(folder.join("drawn")).unwrap();
        std::fs::write(
            folder.join("scene.json"),
            r#"{"width":2,"height":1,"cell":1,"grid":"..","mesh":"room.mesh","view":"drawn"}"#,
        )
        .unwrap();
        let manifest = r#"{"version": 1, "id": 0, "vertexCount": 8, "indexCount": 12,
            "parts": [{"bone": "Case", "material": 0, "firstIndex": 0, "indexCount": 6},
                      {"bone": "Case", "material": 1, "firstIndex": 6, "indexCount": 6}],
            "materials": [
              {"color": [0.8, 0.9, 1, 0.3], "emission": [0, 0, 0], "metalness": 0, "roughness": 1, "texture": null},
              {"color": [1, 1, 1, 1], "emission": [0, 0, 0], "metalness": 0, "roughness": 1, "texture": "floor.png"}],
            "pivots": {"Case": [0, 0, 0]}}"#;
        std::fs::write(folder.join("drawn/scene.json"), manifest).unwrap();
        let mut data = Vec::new();
        let pane = [[1., 0., 0.], [1., 1., 0.], [1., 1., 2.4], [1., 0., 2.4]];
        let floor = [[0., 0., 0.], [2., 0., 0.], [2., 1., 0.], [0., 1., 0.]];
        for (corners, normal) in [(pane, [1., 0., 0.]), (floor, [0., 0., 1.])] {
            for at in corners {
                let vertex: [f32; 3] = at;
                data.extend(
                    vertex
                        .into_iter()
                        .chain(normal)
                        .chain([0., 0.])
                        .flat_map(f32::to_le_bytes),
                );
            }
        }
        for i in [0u32, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7] {
            data.extend(i.to_le_bytes());
        }
        std::fs::write(folder.join("drawn/mesh.bin"), data).unwrap();
        let file = std::fs::File::create(folder.join("drawn/floor.png")).unwrap();
        let mut encoder = png::Encoder::new(file, 2, 2);
        encoder.set_color(png::ColorType::Rgb);
        let mut writer = encoder.write_header().unwrap();
        writer
            .write_image_data(&[200, 0, 0, 0, 200, 0, 0, 0, 200, 9, 9, 9])
            .unwrap();
    }

    fn folder(name: &str) -> std::path::PathBuf {
        let folder = std::env::temp_dir().join(format!("sweepersim-{name}-{}", std::process::id()));
        room(&folder);
        folder
    }

    fn read(folder: &Path) -> Result<Display> {
        let file = folder.join("scene.json");
        mesh(&file, &Scene::read(&file).unwrap())
    }

    #[test]
    fn a_station_stands_only_where_the_scene_names_its_description() {
        let scene = |more: &str| -> Scene {
            let text = format!(r#"{{"width":1,"height":1,"cell":1,"grid":"."{more}}}"#);
            serde_json::from_str(&text).unwrap()
        };
        let file = Path::new("/scenes/house/house.json");
        let at = r#","dock":[1,2,3],"dockFile":"../dock.sdf""#;
        let (description, pose) = scene(at).station(file).unwrap();
        assert_eq!(pose, [1., 2., 3.]);
        assert_eq!(description, Path::new("/scenes/house/../dock.sdf"));
        assert!(scene(r#","dock":[1,2,3]"#).station(file).is_none());
        assert!(scene(r#","dockFile":"dock.sdf""#).station(file).is_none());
        assert!(scene("").station(file).is_none());
    }

    #[test]
    fn a_view_may_name_a_drawing_in_the_robots_mesh_format() {
        let folder = folder("drawing");
        let by_folder = read(&folder);
        let scene = std::fs::read_to_string(folder.join("scene.json")).unwrap();
        std::fs::write(
            folder.join("scene.json"),
            scene.replace("\"drawn\"", "\"drawn/scene.json\""),
        )
        .unwrap();
        let by_file = read(&folder);
        std::fs::remove_dir_all(&folder).unwrap();
        for display in [by_folder, by_file] {
            let Ok(Display::Drawing(model)) = display else {
                panic!("no drawing");
            };
            assert_eq!(model.parts.len(), 2);
            assert_eq!(model.images[&1].width, 2);
            assert!(model.materials[0].see_through() && !model.materials[1].see_through());
        }
    }

    #[test]
    fn a_broken_drawing_names_its_file_and_reason() {
        let folder = folder("broken-drawing");
        std::fs::write(folder.join("drawn/mesh.bin"), b"short").unwrap();
        let why = read(&folder).err().unwrap();
        std::fs::remove_dir_all(&folder).unwrap();
        assert!(why.contains("mesh.bin") && why.contains("5 bytes"), "{why}");
    }

    #[test]
    fn a_display_file_is_still_flat_triangles() {
        let folder = folder("flat");
        std::fs::write(
            folder.join("scene.json"),
            r#"{"width":2,"height":1,"cell":1,"grid":"..","mesh":"room.mesh"}"#,
        )
        .unwrap();
        std::fs::write(
            folder.join("room.mesh.view"),
            r#"{"grid":"..","groups":{"255":[0,0,0,1,0,0,0,1,0]}}"#,
        )
        .unwrap();
        let display = read(&folder);
        std::fs::remove_dir_all(&folder).unwrap();
        let Ok(Display::Flat(vertices)) = display else {
            panic!("no triangles");
        };
        assert_eq!(vertices.len(), 3);
    }
}
