// SPDX-License-Identifier: Apache-2.0
//! The one reader of the mesh format (`robots/README.md`), for the files beside
//! a robot's description and for the meshes made from its collision shapes. A
//! mesh may come from anybody: its sizes are limited before anything is read or
//! allocated, and what the apps receive needs no further checks.

use crate::messages::Message;
use crate::session::Removable;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};
use sweepersim_error::Error;

/// The bones a part may move with, in the order of `view-rig.h`.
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

/// The largest `scene.json`, bytes.
const MANIFEST_BYTES: u64 = 1 << 20;
const VERTICES: usize = 5_000_000;
const INDICES: usize = 15_000_000;
const TEXTURE_FILE_BYTES: u64 = 16 << 20;
const TEXTURE_SIDE: u32 = 4096;
/// The pixels of all textured materials of a mesh together.
const TEXTURE_PIXELS: u64 = 2 * 4096 * 4096;
/// The farthest a pivot or the plate may be from the origin, mm.
const REACH: f32 = 100_000.0;

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Material {
    pub color: [f32; 4],
    pub emission: [f32; 3],
    pub metalness: f32,
    pub roughness: f32,
    pub texture: Option<String>,
    /// The optional look: highlight level, reflected studio, softbox
    /// highlights, and the emission while the scanner's lamp is lit.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub specular: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reflection: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub softbox: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lamp: Option<[f32; 3]>,
}

impl Material {
    /// Seen through: drawn after everything solid, and hides nothing drawn later.
    pub fn see_through(&self) -> bool {
        self.color[3] < 1.0
    }
}

#[derive(Deserialize, Serialize)]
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
    /// The id of a removable part: drawn only while that is on the robot.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub with: Option<String>,
    /// The id of a removable part: drawn only while that is off the robot.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub without: Option<String>,
    /// What `with` or `without` asks: the part, and whether it is on.
    #[serde(skip)]
    pub condition: Option<(Removable, bool)>,
    /// The place of `bone` in [`BONES`].
    #[serde(skip)]
    pub joint: usize,
}

impl Part {
    /// Whether the part is drawn while the removable parts are on the robot as
    /// `fitted` says, in the order of [`Removable::ALL`].
    pub fn drawn(&self, fitted: [bool; 3]) -> bool {
        self.condition
            .is_none_or(|(part, on)| fitted[part as usize] == on)
    }
}

/// Where a robot's rating plate is and how large, millimetres.
#[derive(Deserialize, Serialize, Clone, Copy)]
#[serde(deny_unknown_fields)]
pub struct Plate {
    pub center: [f32; 3],
    pub size: [f32; 2],
}

/// What `scene.json` says.
#[derive(Deserialize, Serialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Manifest {
    /// The `sim:profile` of the robot the mesh is of.
    pub id: u32,
    pub version: u32,
    pub vertex_count: usize,
    pub index_count: usize,
    pub parts: Vec<Part>,
    pub materials: Vec<Material>,
    pub pivots: BTreeMap<String, [f32; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub plate: Option<Plate>,
    /// The dark appearance's studio behind a robot that a plain one hides.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backdrop: Option<[[f32; 3]; 3]>,
}

/// A texture: its file and the RGBA pixels in it.
pub struct Image {
    pub path: PathBuf,
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
    pub file: Vec<u8>,
}

/// One checked mesh: the robot, or its station.
pub struct Mesh {
    pub manifest: Manifest,
    /// The vertices, then the indices, as `mesh.bin` has them.
    pub data: Vec<u8>,
    /// By the file name the materials give.
    pub textures: BTreeMap<String, Image>,
}

/// The bytes of a regular file of at most `limit` bytes.
fn bytes(path: &Path, limit: u64) -> Result<Vec<u8>, Error> {
    let file = path.display().to_string();
    let unreadable = |why: std::io::Error| {
        let sentence = Message::MeshUnreadable {
            file: &file,
            why: &why.to_string(),
        }
        .text();
        Error::io(sentence, why)
    };
    // Looked at before it is opened: opening a pipe would wait for its writer.
    let found = fs::metadata(path).map_err(unreadable)?;
    if !found.is_file() || found.len() > limit {
        return Err(Error::damaged(
            Message::MeshTooLarge { file: &file, limit }.text(),
        ));
    }
    let mut data = Vec::with_capacity(found.len() as usize);
    fs::File::open(path)
        .map_err(unreadable)?
        .take(limit + 1)
        .read_to_end(&mut data)
        .map_err(unreadable)?;
    if data.len() as u64 > limit {
        return Err(Error::damaged(
            Message::MeshTooLarge { file: &file, limit }.text(),
        ));
    }
    Ok(data)
}

fn png(path: PathBuf, pixels_left: u64) -> Result<Image, Error> {
    let name = path.display().to_string();
    let file = bytes(&path, TEXTURE_FILE_BYTES)?;
    let unreadable = |why: png::DecodingError| {
        Error::damaged(
            Message::MeshUnreadable {
                file: &name,
                why: &why.to_string(),
            }
            .text(),
        )
        .caused_by(why)
    };
    let mut decoder = png::Decoder::new_with_limits(
        file.as_slice(),
        png::Limits {
            bytes: TEXTURE_FILE_BYTES as usize,
        },
    );
    decoder.set_transformations(png::Transformations::normalize_to_color8());
    let mut reader = decoder.read_info().map_err(unreadable)?;
    // The header's size, before a buffer of it is made.
    let (width, height) = reader.info().size();
    if width > TEXTURE_SIDE
        || height > TEXTURE_SIDE
        || u64::from(width) * u64::from(height) > pixels_left
    {
        return Err(Error::damaged(
            Message::MeshTextureSize { file: &name }.text(),
        ));
    }
    let mut data = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut data).map_err(unreadable)?;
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
        png::ColorType::Indexed => {
            return Err(Error::damaged(
                Message::MeshTextureKind { file: &name }.text(),
            ))
        }
    };
    drop(reader);
    Ok(Image {
        path,
        width,
        height,
        pixels,
        file,
    })
}

/// The first number of the manifest that is not where it must be.
fn out_of_range(manifest: &Manifest) -> Option<&'static str> {
    let unit = |values: &[f32]| values.iter().all(|v| (0.0..=1.0).contains(v));
    let near = |values: &[f32]| values.iter().all(|v| v.abs() <= REACH);
    for m in &manifest.materials {
        let look = [m.specular, m.reflection, m.softbox];
        let checks = [
            ("color", unit(&m.color)),
            ("emission", unit(&m.emission)),
            ("metalness", unit(&[m.metalness])),
            ("roughness", unit(&[m.roughness])),
            (
                "specular, reflection, softbox",
                look.iter().flatten().all(|v| (0.0..=1.0).contains(v)),
            ),
            ("lamp", m.lamp.map_or(true, |v| unit(&v))),
        ];
        if let Some((field, _)) = checks.iter().find(|c| !c.1) {
            return Some(field);
        }
    }
    if !manifest.pivots.values().all(|p| near(p)) {
        Some("pivots")
    } else if !manifest.plate.map_or(true, |p| {
        near(&p.center) && near(&p.size) && p.size.iter().all(|&v| v > 0.0)
    }) {
        Some("plate")
    } else if !manifest
        .backdrop
        .map_or(true, |b| b.iter().all(|c| unit(c)))
    {
        Some("backdrop")
    } else {
        None
    }
}

impl Mesh {
    /// The mesh in `folder`, of the robot with the number `robot` and the
    /// removable parts `removable`.
    pub fn read(folder: &Path, robot: u32, removable: &[Removable]) -> Result<Self, Error> {
        let manifest_file = folder.join("scene.json");
        let manifest = Self::manifest(
            &manifest_file,
            &bytes(&manifest_file, MANIFEST_BYTES)?,
            robot,
            removable,
        )?;
        let data_file = folder.join("mesh.bin");
        let wants = 32 * manifest.vertex_count as u64 + 4 * manifest.index_count as u64;
        let data = bytes(&data_file, wants)?;
        Self::checked(manifest, data, &data_file, folder)
    }

    /// A mesh that is not in files, from what `scene.json` and `mesh.bin` of
    /// one would hold.
    pub(crate) fn made(manifest: &[u8], data: Vec<u8>, robot: u32) -> Result<Self, Error> {
        let name = Path::new("");
        Self::checked(
            Self::manifest(name, manifest, robot, &[])?,
            data,
            name,
            name,
        )
    }

    /// The manifest, with everything checked that does not need the data.
    fn manifest(
        path: &Path,
        text: &[u8],
        robot: u32,
        removable: &[Removable],
    ) -> Result<Manifest, Error> {
        let file = path.display().to_string();
        let file = file.as_str();
        let mut manifest: Manifest = serde_json::from_slice(text).map_err(|why| {
            Error::damaged(
                Message::MeshUnreadable {
                    file,
                    why: &why.to_string(),
                }
                .text(),
            )
            .caused_by(why)
        })?;
        if manifest.version != 1 {
            return Err(Error::newer(Message::MeshVersion { file }.text()));
        }
        if manifest.id != robot {
            let (id, own) = (u64::from(manifest.id), u64::from(robot));
            return Err(Error::damaged(
                Message::MeshOtherRobot { file, id, own }.text(),
            ));
        }
        let (vertices, indices) = (manifest.vertex_count, manifest.index_count);
        if vertices == 0 || vertices > VERTICES || indices == 0 || indices > INDICES {
            return Err(Error::damaged(Message::MeshCounts { file }.text()));
        }
        if let Some(field) = out_of_range(&manifest) {
            return Err(Error::damaged(Message::MeshRange { file, field }.text()));
        }
        let mut covered = 0;
        for part in &mut manifest.parts {
            let bone = part.bone.as_str();
            part.joint = BONES
                .iter()
                .position(|b| *b == bone)
                .ok_or_else(|| Error::damaged(Message::MeshBone { file, bone }.text()))?;
            if !manifest.pivots.contains_key(bone) {
                return Err(Error::damaged(Message::MeshPivot { file, bone }.text()));
            }
            let condition = match (&part.with, &part.without) {
                (Some(_), Some(_)) => {
                    return Err(Error::damaged(Message::MeshWithAndWithout { file }.text()))
                }
                (with, without) => with
                    .as_ref()
                    .map(|id| (id, true))
                    .or(without.as_ref().map(|id| (id, false))),
            };
            if let Some((id, on)) = condition {
                let found = removable.iter().find(|r| r.id() == id);
                let &found = found
                    .ok_or_else(|| Error::damaged(Message::MeshRemovable { file, id }.text()))?;
                part.condition = Some((found, on));
            }
            if part.material >= manifest.materials.len() {
                return Err(Error::damaged(Message::MeshMaterial { file }.text()));
            }
            if part.first_index != covered
                || part.index_count == 0
                || part.index_count % 3 != 0
                || part.index_count > indices - covered
            {
                return Err(Error::damaged(Message::MeshSpan { file }.text()));
            }
            covered += part.index_count;
        }
        if covered != indices {
            return Err(Error::damaged(Message::MeshSpan { file }.text()));
        }
        Ok(manifest)
    }

    fn checked(
        manifest: Manifest,
        data: Vec<u8>,
        path: &Path,
        folder: &Path,
    ) -> Result<Self, Error> {
        let file = path.display().to_string();
        let file = file.as_str();
        let vertices = manifest.vertex_count;
        let wants = 32 * vertices as u64 + 4 * manifest.index_count as u64;
        if data.len() as u64 != wants {
            return Err(Error::damaged(
                Message::MeshLength {
                    file,
                    has: data.len() as u64,
                    wants,
                }
                .text(),
            ));
        }
        let (positions, indices) = data.split_at(32 * vertices);
        let word = |b: &[u8]| [b[0], b[1], b[2], b[3]];
        if indices
            .chunks_exact(4)
            .any(|b| u32::from_le_bytes(word(b)) as usize >= vertices)
            || positions
                .chunks_exact(4)
                .any(|b| !f32::from_le_bytes(word(b)).is_finite())
        {
            return Err(Error::damaged(Message::MeshVertex { file }.text()));
        }
        let mut textures = BTreeMap::new();
        let mut pixels_left = TEXTURE_PIXELS;
        for material in &manifest.materials {
            let Some(name) = material.texture.as_deref() else {
                continue;
            };
            if Path::new(name).file_name().and_then(|v| v.to_str()) != Some(name)
                || !name.ends_with(".png")
            {
                return Err(Error::damaged(
                    Message::MeshTextureName { file, name }.text(),
                ));
            }
            if !textures.contains_key(name) {
                textures.insert(name.to_string(), png(folder.join(name), pixels_left)?);
            }
            // Counted for every material: an app may hold a copy for each.
            let image: &Image = &textures[name];
            let size = u64::from(image.width) * u64::from(image.height);
            pixels_left = pixels_left.checked_sub(size).ok_or_else(|| {
                Error::damaged(
                    Message::MeshTextureSize {
                        file: &image.path.display().to_string(),
                    }
                    .text(),
                )
            })?;
        }
        Ok(Self {
            manifest,
            data,
            textures,
        })
    }

    pub fn vertices(&self) -> &[u8] {
        &self.data[..32 * self.manifest.vertex_count]
    }

    pub fn indices(&self) -> &[u8] {
        &self.data[32 * self.manifest.vertex_count..]
    }
}
