// SPDX-License-Identifier: Apache-2.0
//! A scene file and its display mesh.
use crate::strings as s;
use crate::{err, robot_model::triangle, Result};
use serde::Deserialize;
use std::{collections::BTreeMap, fs, path::Path};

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
    pub fn extent(&self) -> (f64, f64) {
        (
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        )
    }
}
#[derive(Deserialize)]
struct Display {
    grid: String,
    groups: BTreeMap<String, Vec<f32>>,
}
pub fn mesh(file: &Path, scene: &Scene) -> Result<Vec<[f32; 9]>> {
    let Some(mesh) = &scene.mesh else {
        return Ok(vec![]);
    };
    let display = file
        .parent()
        .unwrap_or(Path::new("."))
        .join(scene.view.clone().unwrap_or_else(|| format!("{mesh}.view")));
    if fs::metadata(&display).map_err(err)?.len() > 256 * 1024 * 1024 {
        return Err(s::fault_display_mesh_too_large());
    }
    let m: Display = serde_json::from_slice(&fs::read(display).map_err(err)?).map_err(err)?;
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
    Ok(data)
}
