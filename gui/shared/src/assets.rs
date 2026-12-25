// SPDX-License-Identifier: Apache-2.0
//! Canonical model file reader, shared by desktop renderers and the offline validator.
use crate::strings as s;
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
pub use sweepersim_robots::{by_id, title, Entry, MAX_ID, ROBOTS};
type Result<T> = std::result::Result<T, String>;
fn err(e: impl std::fmt::Display) -> String {
    e.to_string()
}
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
    /// The look the Mac app adds: highlight level, reflected studio, softbox
    /// highlights, and the emission while the scanner's lamp is lit.
    #[serde(default)]
    pub specular: f32,
    #[serde(default)]
    pub reflection: f32,
    #[serde(default)]
    pub softbox: f32,
    #[serde(default)]
    pub lamp: Option<[f32; 3]>,
}
#[derive(Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Part {
    pub bone: String,
    pub material: usize,
    pub first_index: usize,
    pub index_count: usize,
    /// The bristles of the main brush, which bend at the floor.
    #[serde(default)]
    pub bristles: bool,
    /// The generic rating plate.
    #[serde(default)]
    pub plate: bool,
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
    #[serde(default)]
    plate: Option<Plate>,
    #[serde(default, rename = "backdrop")]
    _backdrop: Option<[[f32; 3]; 3]>,
}
/// Where a robot's rating plate is, millimetres.
#[derive(Deserialize, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct Plate {
    pub center: [f32; 3],
    #[serde(rename = "size")]
    pub _size: [f32; 2],
}
pub struct Image {
    pub path: PathBuf,
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
}
pub struct Model {
    /// The number the run's samples of this robot carry.
    pub id: u32,
    pub plate: Option<Plate>,
    /// There is a station beside the robot.
    pub station: bool,
    pub vertices: Vec<u8>,
    pub indices: Vec<u8>,
    pub parts: Vec<Part>,
    pub materials: Vec<Material>,
    pub images: BTreeMap<usize, Image>,
    pub pivots: [[f32; 3]; 18],
    pub figures: Figures,
}
/// What a drawing takes from the robot's description beside its mesh.
#[derive(Clone, Copy, Default)]
pub struct Figures {
    /// Of the main and the side brushes.
    pub rpm: [f64; 2],
    /// Millimetres, as the mesh.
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
        _ => return Err(s::fault_unsupported_png()),
    };
    Ok(Image {
        path: path.to_owned(),
        width: info.width,
        height: info.height,
        pixels,
    })
}
/// One exported mesh: the robot, or its station.
pub struct Mesh {
    plate: Option<Plate>,
    vertices: Vec<u8>,
    indices: Vec<u8>,
    parts: Vec<Part>,
    materials: Vec<Material>,
    images: BTreeMap<usize, Image>,
    pivots: BTreeMap<String, [f32; 3]>,
}
/// The mesh in `folder`.
fn mesh(folder: &Path) -> Result<Mesh> {
    let manifest = fs::read(folder.join("scene.json")).map_err(err)?;
    let data = fs::read(folder.join("mesh.bin")).map_err(err)?;
    parse(&manifest, data, folder)
}
/// A mesh from its manifest and data, its textures in `folder`.
pub fn parse(manifest: &[u8], mut vertices: Vec<u8>, folder: &Path) -> Result<Mesh> {
    let mut meta: Metadata = serde_json::from_slice(manifest).map_err(err)?;
    let n = meta.vertex_count;
    let k = meta.index_count;
    if meta.version != 1
        || n == 0
        || k == 0
        || n > 5000000
        || k > 15000000
        || vertices.len() != 32 * n + 4 * k
    {
        return Err(s::fault_bad_mesh_layout());
    }
    let indices = vertices.split_off(32 * n);
    if indices
        .chunks_exact(4)
        .any(|p| u32::from_le_bytes(p.try_into().unwrap()) as usize >= n)
        || vertices
            .chunks_exact(4)
            .any(|p| !f32::from_le_bytes(p.try_into().unwrap()).is_finite())
    {
        return Err(s::fault_invalid_mesh_vertex());
    }
    let mut count = 0;
    for part in &mut meta.parts {
        part.joint = BONES
            .iter()
            .position(|v| *v == part.bone)
            .ok_or(s::fault_unknown_link())?;
        if part.first_index != count
            || part.index_count == 0
            || !meta.pivots.contains_key(&part.bone)
            || part.material >= meta.materials.len()
            || part.index_count % 3 != 0
            || part.first_index > k
            || part.index_count > k - part.first_index
        {
            return Err(s::fault_bad_mesh_span());
        }
        count += part.index_count;
    }
    if count != k {
        return Err(s::fault_incomplete_mesh());
    }
    let mut images = BTreeMap::new();
    for (i, m) in meta.materials.iter().enumerate() {
        if let Some(name) = m.texture.as_deref().filter(|s| !s.is_empty()) {
            if Path::new(name).file_name().and_then(|v| v.to_str()) != Some(name)
                || !name.ends_with(".png")
            {
                return Err(s::fault_bad_texture_path());
            }
            images.insert(i, png(&folder.join(name))?);
        }
    }
    Ok(Mesh {
        plate: meta.plate,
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
    /// Read a robot's directory: the mesh in `robot/` and, where there is
    /// one, the station's mesh in `dock/`.
    pub fn read(folder: &Path, id: u32, figures: Figures) -> Result<Self> {
        let robot = mesh(&folder.join("robot"))?;
        let dock = folder.join("dock");
        let station = dock.is_dir().then(|| mesh(&dock)).transpose()?;
        Ok(Self::new(id, robot, station, figures))
    }
    /// The robot's mesh with its station's, if it has one.
    pub fn new(id: u32, mut meta: Mesh, station: Option<Mesh>, figures: Figures) -> Self {
        let has_station = station.is_some();
        if let Some(station) = station {
            meta.join(station);
        }
        let pivots = BONES.map(|key| meta.pivots.get(key).copied().unwrap_or_default());
        Self {
            id,
            plate: meta.plate,
            station: has_station,
            vertices: meta.vertices,
            indices: meta.indices,
            parts: meta.parts,
            materials: meta.materials,
            images: meta.images,
            pivots,
            figures,
        }
    }
}
pub fn ray_index(index: Option<u64>, samples: usize) -> Option<usize> {
    index
        .and_then(|n| usize::try_from(n).ok())
        .filter(|&n| n < samples)
}
