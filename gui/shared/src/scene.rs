// SPDX-License-Identifier: Apache-2.0
//! A scene file and its display mesh.
use crate::strings as s;
use crate::{err, robot_model::triangle, Result};
use serde::Deserialize;
use std::{collections::BTreeMap, fs, path::Path};

#[derive(serde::Deserialize)]
pub struct Plan {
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
impl Plan {
    pub fn read(path: &Path) -> Result<Self> {
        let plan: Self = serde_json::from_slice(&fs::read(path).map_err(err)?).map_err(err)?;
        if plan.width.checked_mul(plan.height) != Some(plan.grid.len())
            || plan.grid.is_empty()
            || plan.cell <= 0.
        {
            return Err(s::fault_invalid_scene());
        }
        Ok(plan)
    }
    pub fn extent(&self) -> (f64, f64) {
        (
            self.width as f64 * self.cell,
            self.height as f64 * self.cell,
        )
    }
}
#[derive(Deserialize)]
struct House {
    grid: String,
    groups: BTreeMap<String, Vec<f32>>,
}
pub fn house(scene: &Path, p: &Plan) -> Result<Vec<[f32; 9]>> {
    let Some(mesh) = &p.mesh else {
        return Ok(vec![]);
    };
    let view = scene
        .parent()
        .unwrap_or(Path::new("."))
        .join(p.view.clone().unwrap_or_else(|| format!("{mesh}.view")));
    if fs::metadata(&view).map_err(err)?.len() > 256 * 1024 * 1024 {
        return Err(s::fault_display_mesh_too_large());
    }
    let m: House = serde_json::from_slice(&fs::read(view).map_err(err)?).map_err(err)?;
    if m.grid != p.grid || m.groups.values().map(Vec::len).sum::<usize>() > 9000000 {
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
