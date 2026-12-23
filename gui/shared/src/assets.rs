// SPDX-License-Identifier: Apache-2.0
//! Canonical model file reader, shared by desktop renderers and the offline validator.
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
type Result<T> = std::result::Result<T, String>;
fn err(e: impl std::fmt::Display) -> String {
    e.to_string()
}
pub const NAMES: [&str; 4] = [
    "Roborock S50",
    "Roborock S6 Pure",
    "Reserved",
    "Xiaomi Mijia G1",
];
/// The directory under `robots/` of each model id.
pub(crate) const FILES: [&str; 4] = ["s50", "s6-pure", "", "mjstg1"];
pub const BONES: [&str; 18] = [
    "Case",
    "Bumper",
    "Cap",
    "Scanner",
    "Beam",
    "Left",
    "Right",
    "Fork",
    "Roller",
    "Main",
    "SideA",
    "SideB",
    "Dock",
    "Ground",
    "StationGround",
    "Indicator",
    "ArmL",
    "ArmR",
];
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub color: [f32; 4],
    pub emission: [f32; 3],
    pub metalness: f32,
    pub roughness: f32,
    pub texture: Option<String>,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Part {
    pub bone: String,
    pub material: usize,
    pub first_index: usize,
    pub index_count: usize,
    #[serde(skip)]
    pub joint: usize,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
struct Metadata {
    id: u32,
    version: u32,
    vertex_count: usize,
    index_count: usize,
    parts: Vec<Part>,
    materials: Vec<Material>,
    pivots: BTreeMap<String, [f32; 3]>,
}
pub struct Image {
    pub path: PathBuf,
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
}
pub struct Model {
    pub id: u32,
    pub vertices: Vec<u8>,
    pub indices: Vec<u8>,
    pub parts: Vec<Part>,
    pub materials: Vec<Material>,
    pub images: BTreeMap<usize, Image>,
    pub pivots: [[f32; 3]; 18],
    pub rpm: [f64; 2],
    pub radius: f32,
    pub height: f32,
}
fn png(path: &Path) -> Result<Image> {
    let mut dec = png::Decoder::new(fs::File::open(path).map_err(err)?);
    dec.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = dec.read_info().map_err(err)?;
    let mut data = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut data).map_err(err)?;
    data.truncate(info.buffer_size());
    let pixels = match info.color_type {
        png::ColorType::Rgba => data,
        png::ColorType::Rgb => data
            .chunks_exact(3)
            .flat_map(|v| [v[0], v[1], v[2], 255])
            .collect(),
        png::ColorType::Grayscale => data.iter().flat_map(|v| [*v, *v, *v, 255]).collect(),
        png::ColorType::GrayscaleAlpha => data
            .chunks_exact(2)
            .flat_map(|v| [v[0], v[0], v[0], v[1]])
            .collect(),
        _ => return Err("Unsupported PNG".into()),
    };
    Ok(Image {
        path: path.to_owned(),
        width: info.width,
        height: info.height,
        pixels,
    })
}
/// One exported mesh: the robot, or its station.
struct Mesh {
    vertices: Vec<u8>,
    indices: Vec<u8>,
    parts: Vec<Part>,
    materials: Vec<Material>,
    images: BTreeMap<usize, Image>,
    pivots: BTreeMap<String, [f32; 3]>,
}
fn mesh(folder: &Path, id: u32) -> Result<Mesh> {
    let mut meta: Metadata =
        serde_json::from_slice(&fs::read(folder.join("scene.json")).map_err(err)?).map_err(err)?;
    let mut vertices = fs::read(folder.join("mesh.bin")).map_err(err)?;
    let n = meta.vertex_count;
    let k = meta.index_count;
    if meta.version != 1
        || meta.id != id
        || n == 0
        || k == 0
        || n > 5000000
        || k > 15000000
        || vertices.len() != 32 * n + 4 * k
    {
        return Err("Bad mesh layout".into());
    }
    let indices = vertices.split_off(32 * n);
    if indices
        .chunks_exact(4)
        .any(|p| u32::from_le_bytes(p.try_into().unwrap()) as usize >= n)
        || vertices
            .chunks_exact(4)
            .any(|p| !f32::from_le_bytes(p.try_into().unwrap()).is_finite())
    {
        return Err("Invalid mesh vertex".into());
    }
    let mut count = 0;
    for part in &mut meta.parts {
        part.joint = BONES
            .iter()
            .position(|v| *v == part.bone)
            .ok_or("Unknown link")?;
        if part.first_index != count
            || part.index_count == 0
            || !meta.pivots.contains_key(&part.bone)
            || part.material >= meta.materials.len()
            || part.index_count % 3 != 0
            || part.first_index > k
            || part.index_count > k - part.first_index
        {
            return Err("Bad mesh span".into());
        }
        count += part.index_count;
    }
    if count != k {
        return Err("Incomplete mesh".into());
    }
    let mut images = BTreeMap::new();
    for (i, m) in meta.materials.iter().enumerate() {
        if let Some(name) = m.texture.as_deref().filter(|s| !s.is_empty()) {
            if Path::new(name).file_name().and_then(|v| v.to_str()) != Some(name)
                || !name.ends_with(".png")
            {
                return Err("Bad texture path".into());
            }
            images.insert(i, png(&folder.join(name))?);
        }
    }
    Ok(Mesh {
        vertices,
        indices,
        parts: meta.parts,
        materials: meta.materials,
        images,
        pivots: meta.pivots,
    })
}
impl Mesh {
    /// Add a second mesh. Parts stay in the order of their link names, which
    /// is the order the renderers draw in.
    fn join(&mut self, other: Mesh) {
        let vertex = (self.vertices.len() / 32) as u32;
        let index = self.indices.len() / 4;
        let material = self.materials.len();
        self.vertices.extend(other.vertices);
        for p in other.indices.chunks_exact(4) {
            let v = u32::from_le_bytes(p.try_into().unwrap()) + vertex;
            self.indices.extend(v.to_le_bytes());
        }
        self.parts.extend(other.parts.into_iter().map(|mut p| {
            p.first_index += index;
            p.material += material;
            p
        }));
        self.materials.extend(other.materials);
        self.images
            .extend(other.images.into_iter().map(|(i, v)| (i + material, v)));
        self.pivots.extend(other.pivots);
        self.parts.sort_by(|a, b| a.bone.cmp(&b.bone));
        let mut indices = Vec::with_capacity(self.indices.len());
        for part in &mut self.parts {
            let at = part.first_index * 4;
            part.first_index = indices.len() / 4;
            indices.extend_from_slice(&self.indices[at..at + part.index_count * 4]);
        }
        self.indices = indices;
    }
}
impl Model {
    /// Read a robot's directory: `robot.sdf`, the mesh in `robot/` and, where
    /// there is one, the station's mesh in `dock/`.
    pub fn read(folder: &Path, id: u32) -> Result<Self> {
        if !matches!(id, 1 | 2 | 4) {
            return Err("Unsupported model".into());
        }
        let mut meta = mesh(&folder.join("robot"), id)?;
        let dock = folder.join("dock");
        if dock.is_dir() {
            meta.join(mesh(&dock, id)?);
        }
        let pivots = BONES.map(|key| meta.pivots.get(key).copied().unwrap_or_default());
        let xml = fs::read_to_string(folder.join("robot.sdf")).map_err(err)?;
        let doc = roxmltree::Document::parse(&xml).map_err(err)?;
        let get = |tag: &str, group: &str, name: &str, index: usize| -> Result<f64> {
            doc.descendants()
                .find(|e| {
                    e.tag_name().name() == tag
                        && (group.is_empty() || e.attribute("name") == Some(group))
                })
                .and_then(|e| e.descendants().find(|e| e.tag_name().name() == name))
                .and_then(|e| e.text())
                .and_then(|s| s.split_ascii_whitespace().nth(index))
                .and_then(|n| n.parse().ok())
                .ok_or_else(|| format!("Missing {name}"))
        };
        let rpm = [
            get("main_brush", "", "rpm", 0)?,
            get(
                if id == 4 {
                    "side_brushes"
                } else {
                    "side_brush"
                },
                "",
                "rpm_normal",
                0,
            )?,
        ];
        let radius = get("collision", "shell", "radius", 0)? as f32 * 1000.;
        let height = (get("collision", "body", "pose", 2)? * 1000.
            + get("collision", "body", "length", 0)? * 500.) as f32;
        Ok(Self {
            id,
            vertices: meta.vertices,
            indices: meta.indices,
            parts: meta.parts,
            materials: meta.materials,
            images: meta.images,
            pivots,
            rpm,
            radius,
            height,
        })
    }
}
pub fn lidar_samples(file: &Path) -> Result<usize> {
    let s = fs::read_to_string(file).map_err(err)?;
    let doc = roxmltree::Document::parse(&s).map_err(err)?;
    let Some(lds) = doc
        .descendants()
        .find(|q| q.has_tag_name("sensor") && q.attribute("name") == Some("lds"))
    else {
        return Ok(0);
    };
    lds.descendants()
        .find(|q| q.has_tag_name("horizontal"))
        .and_then(|h| h.children().find(|c| c.has_tag_name("samples")))
        .and_then(|n| n.text())
        .and_then(|s| s.trim().parse::<usize>().ok())
        .filter(|&n| (1..=65536).contains(&n))
        .ok_or_else(|| "Invalid LiDAR sample count".into())
}
pub fn ray_index(index: Option<u64>, samples: usize) -> Option<usize> {
    index
        .and_then(|n| usize::try_from(n).ok())
        .filter(|&n| n < samples)
}
