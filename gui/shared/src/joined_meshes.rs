// SPDX-License-Identifier: Apache-2.0
//! A robot as the desktop renderers hold it: the meshes the engine read and
//! checked, joined.
use glam::Vec3;
use std::{collections::BTreeMap, sync::Arc};
use sweepersim_engine::view::Mesh;
pub use sweepersim_engine::view::{Image, Material, Part, Plate, BONES};
pub use sweepersim_robot_catalog::{by_id, title, Entry, MAX_ID, ROBOTS};
pub struct Model {
    /// The number the run's samples of this robot carry.
    pub id: u32,
    pub plate: Option<Plate>,
    /// The corners of the box round the station beside the robot, millimetres;
    /// none without one.
    pub station: Option<[Vec3; 2]>,
    pub vertices: Vec<u8>,
    pub indices: Vec<u8>,
    pub parts: Vec<Part>,
    pub materials: Vec<Material>,
    /// By the material that shows each.
    pub images: BTreeMap<usize, Arc<Image>>,
    pub pivots: [[f32; 3]; 18],
    pub figures: Figures,
    /// Why a mesh file is not drawn.
    pub fault: Option<String>,
}
/// Seen through: drawn after everything solid, and hides nothing drawn later.
pub trait SeeThrough {
    fn see_through(&self) -> bool;
}
impl SeeThrough for Material {
    fn see_through(&self) -> bool {
        self.color[3] < 1.
    }
}
/// What a drawing takes from the robot's description beside its mesh.
#[derive(Clone, Copy, Default)]
pub struct Figures {
    /// Of the main and the side brushes.
    pub rpm: [f64; 2],
    /// Millimetres, as the mesh.
    pub radius: f32,
    pub height: f32,
    /// The removable parts on as a run starts, in the order a part's
    /// [`Part::drawn`] takes them.
    pub fitted_at_start: [bool; 3],
}
impl Model {
    /// The robot's mesh with its station's, if it has one.
    pub fn new(
        id: u32,
        robot: Mesh,
        station: Option<Mesh>,
        figures: Figures,
        fault: Option<String>,
    ) -> Self {
        let mut model = Self {
            id,
            plate: robot.manifest.plate,
            station: station.as_ref().map(bounds),
            vertices: Vec::new(),
            indices: Vec::new(),
            parts: Vec::new(),
            materials: Vec::new(),
            images: BTreeMap::new(),
            pivots: [[0.; 3]; 18],
            figures,
            fault,
        };
        model.add(robot);
        if let Some(station) = station {
            model.add(station);
            model.order_parts();
        }
        model
    }
    fn add(&mut self, mesh: Mesh) {
        let vertex = (self.vertices.len() / 32) as u32;
        let index = self.indices.len() / 4;
        let material = self.materials.len();
        self.vertices.extend_from_slice(mesh.vertices());
        for p in mesh.indices().chunks_exact(4) {
            let v = u32::from_le_bytes(p.try_into().unwrap()) + vertex;
            self.indices.extend(v.to_le_bytes());
        }
        let textures: BTreeMap<String, Arc<Image>> = mesh
            .textures
            .into_iter()
            .map(|(name, image)| (name, Arc::new(image)))
            .collect();
        for (i, m) in mesh.manifest.materials.iter().enumerate() {
            if let Some(image) = m.texture.as_ref().and_then(|name| textures.get(name)) {
                self.images.insert(material + i, image.clone());
            }
        }
        for (bone, pivot) in mesh.manifest.pivots {
            if let Some(at) = BONES.iter().position(|b| *b == bone) {
                self.pivots[at] = pivot;
            }
        }
        self.parts
            .extend(mesh.manifest.parts.into_iter().map(|mut p| {
                p.first_index += index;
                p.material += material;
                p
            }));
        self.materials.extend(mesh.manifest.materials);
    }
    /// Parts in the order of their bones' names, which is the order the
    /// renderers draw in.
    fn order_parts(&mut self) {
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
fn bounds(mesh: &Mesh) -> [Vec3; 2] {
    mesh.vertices()
        .chunks_exact(32)
        .map(|v| {
            Vec3::from_array(std::array::from_fn(|k| {
                f32::from_le_bytes(v[4 * k..4 * k + 4].try_into().unwrap())
            }))
        })
        .fold([Vec3::MAX, Vec3::MIN], |[lo, hi], p| [lo.min(p), hi.max(p)])
}
