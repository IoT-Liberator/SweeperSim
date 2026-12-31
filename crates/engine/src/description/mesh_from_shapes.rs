// SPDX-License-Identifier: Apache-2.0
//! A mesh of a robot or a station made from the collision shapes of its
//! description, in the format of the mesh files (`robots/README.md`), for one
//! that has none.
//! Parts are told apart by the names descriptions give their links and shapes.

use super::{rotate, rotation, Collision, JointKind, Link, Model, Shape};
use serde_json::{json, Value};
use std::f64::consts::{PI, TAU};
use sweepersim_error::{Context, Error};

/// sRGB colours of the parts.
const BODY: u32 = 0xd8dde3;
const BUMPER: u32 = 0x3b4654;
const TYRE: u32 = 0x202226;
const MARK: u32 = 0xaab3bd;
const ROLLER: u32 = 0x565d66;
const SCANNER: u32 = 0xe0722f;
const CAP: u32 = 0xb4561f;
const BRUSH: u32 = 0xb89b45;
const BEAM: u32 = 0x1a86ff;

/// Width of the bumper's arc as drawn, m.
const BUMPER_WIDTH: f64 = 0.016;
const SEGMENTS: usize = 64;

type V = [f64; 3];

fn add(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] + b[i])
}

/// A shape's own frame in the robot's: a point there is `centre + turn · p`.
#[derive(Clone, Copy)]
struct Frame {
    centre: V,
    turn: [[f64; 3]; 3],
}

impl Frame {
    const fn at(centre: V) -> Self {
        Self {
            centre,
            turn: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    fn of(link: &Link, shape: &Collision) -> Self {
        let [x, y, z, ..] = shape.pose;
        let (of_link, of_shape) = (rotation(link.pose), rotation(shape.pose));
        let turn = std::array::from_fn(|i| {
            std::array::from_fn(|k| (0..3).map(|j| of_link[i][j] * of_shape[j][k]).sum())
        });
        let offset = rotate(&of_link, [x, y, z]);
        Self {
            centre: add([link.pose[0], link.pose[1], link.pose[2]], offset),
            turn,
        }
    }
}

#[derive(Default)]
struct Builder {
    /// Position in millimetres and normal.
    vertices: Vec<[f32; 6]>,
    /// One list of triangles per bone and colour, in the order of the bones.
    parts: std::collections::BTreeMap<(&'static str, u32), Vec<u32>>,
}

impl Builder {
    /// A flat or smooth patch: each corner with its normal, counterclockwise
    /// seen from outside.
    fn face(&mut self, bone: &'static str, colour: u32, frame: Frame, corners: &[(V, V)]) {
        let first = self.vertices.len() as u32;
        for &(point, normal) in corners {
            let p = add(frame.centre, rotate(&frame.turn, point));
            let n = rotate(&frame.turn, normal);
            self.vertices.push(std::array::from_fn(|i| {
                if i < 3 {
                    (p[i] * 1000.0) as f32
                } else {
                    n[i - 3] as f32
                }
            }));
        }
        let indices = self.parts.entry((bone, colour)).or_default();
        for i in 1..corners.len() as u32 - 1 {
            indices.extend([first, first + i, first + i + 1]);
        }
    }

    /// A ring about the frame's Z axis between two angles: a full disc for an
    /// inner radius of zero and a whole turn.
    fn ring(
        &mut self,
        bone: &'static str,
        colour: u32,
        frame: Frame,
        radius: [f64; 2],
        height: [f64; 2],
        arc: [f64; 2],
    ) {
        let [inner, outer] = radius;
        let [low, high] = height;
        let steps = ((arc[1] - arc[0]) / TAU * SEGMENTS as f64).ceil().max(1.0) as usize;
        let at = |r: f64, a: f64, z: f64| [r * a.cos(), r * a.sin(), z];
        for step in 0..steps {
            let [a, b] =
                [step, step + 1].map(|i| arc[0] + (arc[1] - arc[0]) * i as f64 / steps as f64);
            let [na, nb] = [a, b].map(|x| [x.cos(), x.sin(), 0.0]);
            self.face(
                bone,
                colour,
                frame,
                &[
                    (at(outer, a, low), na),
                    (at(outer, b, low), nb),
                    (at(outer, b, high), nb),
                    (at(outer, a, high), na),
                ],
            );
            let (up, down) = ([0.0, 0.0, 1.0], [0.0, 0.0, -1.0]);
            self.face(
                bone,
                colour,
                frame,
                &[
                    (at(inner, a, high), up),
                    (at(outer, a, high), up),
                    (at(outer, b, high), up),
                    (at(inner, b, high), up),
                ],
            );
            self.face(
                bone,
                colour,
                frame,
                &[
                    (at(inner, a, low), down),
                    (at(inner, b, low), down),
                    (at(outer, b, low), down),
                    (at(outer, a, low), down),
                ],
            );
            if inner > 0.0 {
                let [ia, ib] = [na, nb].map(|n| [-n[0], -n[1], 0.0]);
                self.face(
                    bone,
                    colour,
                    frame,
                    &[
                        (at(inner, a, low), ia),
                        (at(inner, a, high), ia),
                        (at(inner, b, high), ib),
                        (at(inner, b, low), ib),
                    ],
                );
            }
        }
        // The two ends of an open arc.
        if arc[1] - arc[0] < TAU - 1e-6 {
            for (a, side) in [(arc[0], 1.0), (arc[1], -1.0)] {
                let normal = [side * a.sin(), -side * a.cos(), 0.0];
                let mut corners = [
                    at(inner, a, low),
                    at(outer, a, low),
                    at(outer, a, high),
                    at(inner, a, high),
                ];
                if side < 0.0 {
                    corners.reverse();
                }
                self.face(bone, colour, frame, &corners.map(|c| (c, normal)));
            }
        }
    }

    fn cylinder(
        &mut self,
        bone: &'static str,
        colour: u32,
        frame: Frame,
        radius: f64,
        length: f64,
    ) {
        self.ring(
            bone,
            colour,
            frame,
            [0.0, radius],
            [-length / 2.0, length / 2.0],
            [0.0, TAU],
        );
    }

    fn cuboid(&mut self, bone: &'static str, colour: u32, frame: Frame, at: V, size: V) {
        for axis in 0..3 {
            for side in [-1.0, 1.0] {
                let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
                let mut normal = [0.0; 3];
                normal[axis] = side;
                let mut corners =
                    [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[a, b]| {
                        let mut p = at;
                        p[axis] += side * size[axis] / 2.0;
                        p[u] += a * size[u] / 2.0;
                        p[v] += b * size[v] / 2.0;
                        (p, normal)
                    });
                if side < 0.0 {
                    corners.reverse();
                }
                self.face(bone, colour, frame, &corners);
            }
        }
    }

    fn sphere(&mut self, bone: &'static str, colour: u32, frame: Frame, radius: f64) {
        let point = |i: usize, j: usize| {
            let (a, b) = (TAU * i as f64 / 24.0, PI * j as f64 / 12.0 - PI / 2.0);
            let n = [b.cos() * a.cos(), b.cos() * a.sin(), b.sin()];
            (n.map(|v| v * radius), n)
        };
        for i in 0..24 {
            for j in 0..12 {
                self.face(
                    bone,
                    colour,
                    frame,
                    &[
                        point(i, j),
                        point(i + 1, j),
                        point(i + 1, j + 1),
                        point(i, j + 1),
                    ],
                );
            }
        }
    }

    fn shape(&mut self, bone: &'static str, colour: u32, link: &Link, shape: &Collision) {
        let frame = Frame::of(link, shape);
        match shape.shape {
            Shape::Cylinder { radius, length } => {
                self.cylinder(bone, colour, frame, radius, length)
            }
            Shape::Sphere { radius } => self.sphere(bone, colour, frame, radius),
            Shape::Box { size } => self.cuboid(bone, colour, frame, [0.0; 3], size),
        }
    }

    fn finish(self, profile: u32, pivots: serde_json::Map<String, Value>) -> (Value, Vec<u8>) {
        let mut data = Vec::new();
        for v in &self.vertices {
            data.extend(v.iter().chain(&[0.0, 0.0]).flat_map(|f| f.to_le_bytes()));
        }
        let mut colours: Vec<u32> = self.parts.keys().map(|&(_, c)| c).collect();
        colours.sort_unstable();
        colours.dedup();
        let (mut parts, mut first) = (Vec::new(), 0);
        for (&(bone, colour), indices) in &self.parts {
            let material = colours.binary_search(&colour).expect("a colour of a part");
            parts.push(json!({"bone": bone, "material": material, "firstIndex": first, "indexCount": indices.len()}));
            first += indices.len();
            data.extend(indices.iter().flat_map(|i| i.to_le_bytes()));
        }
        let materials: Vec<Value> = colours
            .iter()
            .map(|&colour| {
                let [r, g, b] = [16, 8, 0].map(|s| f64::from(colour >> s & 255) / 255.0);
                let emission = if colour == BEAM { [r, g, b] } else { [0.0; 3] };
                json!({"color": [r, g, b, 1.0], "emission": emission, "metalness": 0.0, "roughness": 0.65,
                       "texture": null, "specular": 0.14})
            })
            .collect();
        let manifest = json!({"version": 1, "id": profile, "vertexCount": self.vertices.len(), "indexCount": first,
                              "parts": parts, "materials": materials, "pivots": pivots});
        (manifest, data)
    }
}

/// The manifest and the data of a mesh of the station that `description` (its
/// SDF) describes, made from its collision boxes in the description's frame.
pub(crate) fn station(description: &str, profile: u32) -> Result<(Value, Vec<u8>), Error> {
    let document = roxmltree::Document::parse(description).context("dock")?;
    let mut mesh = Builder::default();
    for collision in document
        .descendants()
        .filter(|n| n.has_tag_name("collision"))
    {
        let shape = collision
            .descendants()
            .find(|n| n.has_tag_name("box"))
            .ok_or_else(|| Error::damaged("expected dock box"))?;
        let pose = crate::dock::numbers(collision, "pose")?;
        let size = crate::dock::numbers(shape, "size")?;
        // The floor the robot drives onto is darker than what it meets.
        let colour = if collision.attribute("name") == Some("plate") {
            BUMPER
        } else {
            BODY
        };
        let frame = Frame {
            centre: [pose[0], pose[1], pose[2]],
            turn: rotation(pose),
        };
        mesh.cuboid("Dock", colour, frame, [0.0; 3], size);
    }
    let pivots = [("Dock".to_string(), json!([0, 0, 0]))]
        .into_iter()
        .collect();
    Ok(mesh.finish(profile, pivots))
}

/// The bone a link's shapes belong to.
fn bone(link: &str) -> &'static str {
    match link {
        "front_bumper" => "Bumper",
        "lds_cap" => "Cap",
        "hub_left" => "ArmL",
        "hub_right" => "ArmR",
        "wheel_left" => "Left",
        "wheel_right" => "Right",
        "caster_fork" => "Fork",
        "caster_wheel" => "Roller",
        _ => "Case",
    }
}

impl Model {
    /// The manifest and the data of a mesh of this robot.
    pub(crate) fn mesh(&self) -> (Value, Vec<u8>) {
        let mut mesh = Builder::default();
        let mut pivots = serde_json::Map::new();
        let mut pivot = |bone: &str, at: V| {
            pivots
                .entry(bone.to_string())
                .or_insert_with(|| json!(at.map(|v| v * 1000.0)));
        };
        pivot("Case", [0.0; 3]);
        for link in &self.links {
            let at = [link.pose[0], link.pose[1], link.pose[2]];
            let of_link = bone(&link.name);
            // A swinging arm is drawn about its joint, not about its hub.
            let turns = self
                .joints
                .iter()
                .find(|j| j.kind == JointKind::Revolute && self.links[j.child].name == link.name);
            match of_link {
                "Bumper" | "Cap" => pivot(of_link, [0.0; 3]),
                "ArmL" | "ArmR" => pivot(of_link, turns.map_or(at, |j| j.origin)),
                _ => pivot(of_link, at),
            }
            for shape in &link.collisions {
                let frame = Frame::of(link, shape);
                match (of_link, shape.name.as_str(), shape.shape) {
                    // Only the front arc of the shell moves with the bumper.
                    ("Bumper", "shell", Shape::Cylinder { radius, length }) => {
                        let half = self.bumper_coverage / 2.0;
                        // A shade taller than the body, so that the arc shows from above.
                        let height = [-length / 2.0, length / 2.0 + 0.0015];
                        mesh.ring(
                            "Bumper",
                            BUMPER,
                            frame,
                            [radius - BUMPER_WIDTH, radius + 0.0003],
                            height,
                            [-half, half],
                        );
                        if half < PI - 1e-6 {
                            let rear = [half, TAU - half];
                            mesh.ring(
                                "Case",
                                BODY,
                                frame,
                                [radius - 0.006, radius],
                                [-length / 2.0, length / 2.0],
                                rear,
                            );
                        }
                    }
                    (_, "turret", Shape::Cylinder { radius, length }) => {
                        pivot("Scanner", frame.centre);
                        mesh.cylinder("Scanner", SCANNER, frame, radius, length);
                        // A window on one side, which shows the head turning.
                        mesh.cuboid(
                            "Scanner",
                            TYRE,
                            frame,
                            [radius - 0.004, 0.0, 0.0],
                            [0.01, radius * 0.6, length * 0.7],
                        );
                        pivot("Beam", frame.centre);
                        mesh.cuboid(
                            "Beam",
                            BEAM,
                            frame,
                            [radius * 2.2, 0.0, 0.0],
                            [radius * 2.4, 0.002, 0.002],
                        );
                    }
                    ("Left" | "Right", _, Shape::Cylinder { radius, length }) => {
                        mesh.shape(of_link, TYRE, link, shape);
                        // A mark across both faces, which shows the wheel turning.
                        mesh.cuboid(
                            of_link,
                            MARK,
                            frame,
                            [0.0, 0.0, 0.0],
                            [radius * 1.4, radius * 0.18, length + 0.001],
                        );
                    }
                    ("Cap", ..) => mesh.shape("Cap", CAP, link, shape),
                    ("Roller" | "Fork", ..) => mesh.shape(of_link, ROLLER, link, shape),
                    _ => mesh.shape(of_link, BODY, link, shape),
                }
            }
        }
        for (side, brush) in self.side_brushes.iter().enumerate() {
            let bone = ["SideA", "SideB"][side.min(1)];
            let at = brush.position;
            pivot(bone, at);
            let hub = Frame::at(at);
            mesh.cylinder(bone, BRUSH, hub, 0.012, 0.006);
            let mirror = if side == 0 { 1.0 } else { -1.0 };
            for arm in 0..brush.blades {
                let a = mirror * brush.blade_yaw + TAU * f64::from(arm) / f64::from(brush.blades);
                let turn = [
                    [a.cos(), -a.sin(), 0.0],
                    [a.sin(), a.cos(), 0.0],
                    [0.0, 0.0, 1.0],
                ];
                let length = brush.sweep_radius;
                let arm = Frame { centre: at, turn };
                mesh.cuboid(
                    bone,
                    BRUSH,
                    arm,
                    [length / 2.0, 0.0, -0.002],
                    [length, 0.006, 0.002],
                );
            }
        }
        if let Some(brush) = &self.main_brush {
            let at = brush.position;
            pivot("Main", at);
            // Its axis lies across the robot.
            let turn = [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];
            let roller = Frame { centre: at, turn };
            let radius = (at[2] - 0.001).max(0.004);
            mesh.cylinder("Main", BRUSH, roller, radius, brush.width);
            mesh.cuboid(
                "Main",
                TYRE,
                roller,
                [0.0; 3],
                [radius * 1.6, radius * 0.3, brush.width + 0.001],
            );
        }
        mesh.finish(self.profile, pivots)
    }
}
