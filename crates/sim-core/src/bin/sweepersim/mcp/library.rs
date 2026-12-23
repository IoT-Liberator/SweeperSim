//! What the server can offer without a repository (documents, ABI headers,
//! an example, robot and scene descriptions), what the client registers
//! (firmware artifacts and scenes), and the workspace those files live in.

use super::world::{self, Area, Packaged, Plan};
use serde_json::{json, Value};
use std::{
    collections::VecDeque,
    path::{Component, Path, PathBuf},
};

/// A reportable error: a stable code, a message and what to do about it.
pub struct Fail {
    pub code: &'static str,
    pub message: String,
    pub hint: Option<String>,
    pub details: Option<Value>,
}

impl Fail {
    pub fn new(code: &'static str, message: impl Into<String>) -> Self {
        Self { code, message: message.into(), hint: None, details: None }
    }
    pub fn hint(mut self, hint: impl Into<String>) -> Self {
        self.hint = Some(hint.into());
        self
    }
    pub fn details(mut self, details: Value) -> Self {
        self.details = Some(details);
        self
    }
    pub fn json(&self) -> Value {
        let mut e = json!({"code":self.code,"message":self.message});
        if let Some(hint) = &self.hint {
            e["hint"] = json!(hint);
        }
        if let Some(details) = &self.details {
            e["details"] = details.clone();
        }
        e
    }
}

pub type Answer<T = Value> = Result<T, Fail>;

pub fn invalid(message: impl Into<String>) -> Fail {
    Fail::new("invalid_argument", message)
}

macro_rules! text {
    ($path:literal) => {
        include_str!(concat!("../../../../../../", $path))
    };
}

#[derive(Clone, Copy)]
pub struct Resource {
    pub uri: &'static str,
    pub name: &'static str,
    pub description: &'static str,
    pub mime: &'static str,
    pub text: &'static str,
}

macro_rules! resource {
    ($uri:literal, $name:literal, $mime:literal, $description:literal, $text:expr) => {
        Resource { uri: $uri, name: $name, mime: $mime, description: $description, text: $text }
    };
}

pub const RESOURCES: &[Resource] = &all_resources();

/// Everything but the robot descriptions and the dock.
const COMMON: &[Resource] = &[
    resource!("sweepersim://guide", "User guide", "text/markdown", "Start here: workflow, every tool, limits and errors.", text!("docs/mcp.md")),
    resource!("sweepersim://robot/roborock_s50/io", "S50 sensors and actuators", "text/markdown", "What a software-in-the-loop library receives each 1 ms and what it may command.", include_str!("io.md")),
    resource!("sweepersim://linux-boot", "Booting your own Linux", "text/markdown", "Boot directory, entry state, memory map, timer and devices of the emulated R16; what a kernel must satisfy.", text!("docs/linux-boot.md")),
    resource!("sweepersim://abi/sil.h", "SIL C header", "text/x-c", "The three functions a software-in-the-loop library exports and the optional board I/O extension.", text!("crates/sweepersim-sil/include/sil.h")),
    resource!("sweepersim://firmware-interface", "Firmware interface", "text/markdown", "The complete contract of software in the loop: lifecycle, timing, units, every input and output, the link, faults, replay, versions.", text!("docs/firmware-interface.md")),
    resource!("sweepersim://abi/sil_contract/v2.rs", "SIL v2 Rust types", "text/x-rust", "Config, Input, Output and link frames of version 2.", text!("crates/sweepersim-sil/src/v2.rs")),
    resource!("sweepersim://abi/sweepersim_tape.h", "Recording reader in C", "text/x-c", "Header-only C reader of input recordings.", text!("crates/sweepersim-sil/include/sweepersim_tape.h")),
    resource!("sweepersim://abi/sil_tape.rs", "Recording reader", "text/x-rust", "Std-only reader of input recordings, to copy into a unit test.", text!("crates/sweepersim-sil/src/sil_tape.rs")),
    resource!("sweepersim://abi/sil_contract/io.rs", "Board I/O Rust types", "text/x-rust", "Board, Outputs and IrEdge of the extension.", text!("crates/sweepersim-sil/src/sil_contract/io.rs")),
    resource!("sweepersim://abi/sil_contract.rs", "SIL v1 Rust types", "text/x-rust", "Sensors, Ray and Actuation as Rust repr(C) structs.", text!("crates/sweepersim-sil/src/sil_contract.rs")),
    resource!("sweepersim://abi/node.h", "Processor node v1 C header", "text/x-c", "A native replacement for one processor, working on its registers.", text!("crates/sweepersim-sil/include/node.h")),
    resource!("sweepersim://abi/node_contract.rs", "Processor node v1 Rust types", "text/x-rust", "The node bus as Rust types.", text!("crates/sweepersim-sil/src/node_contract.rs")),
    resource!("sweepersim://example/Cargo.toml", "Example crate manifest", "text/plain", "Manifest of the example firmware library.", TEMPLATE_CARGO),
    resource!("sweepersim://example/src/lib.rs", "Example firmware: interface", "text/x-rust", "Exports and ABI structs of a complete example library.", text!("examples/native-firmware/src/lib.rs")),
    resource!("sweepersim://example/src/mcu.rs", "Example firmware: wheel control", "text/x-rust", "Wheel speed control of the example (role 1).", text!("examples/native-firmware/src/mcu.rs")),
    resource!("sweepersim://example/src/navigation.rs", "Example firmware: navigation", "text/x-rust", "Navigation of the example (role 2).", text!("examples/native-firmware/src/navigation.rs")),
    resource!("sweepersim://example/dock/lib.rs", "Example firmware: docking and charging", "text/x-rust", "Board I/O extension: dock infrared, seating, charging (template variant dock).", text!("examples/dock-firmware/src/lib.rs")),
    resource!("sweepersim://firmware/README.md", "Firmware builds and boards", "text/markdown", "Processor node example, stream format and CPU boundary signals.", text!("firmware/README.md")),
];

const DOCK_RESOURCE: Resource = resource!("sweepersim://dock/roborock_s50.sdf", "S50 dock model", "application/xml", "Geometry of the charging dock.", DOCK);

const COUNT: usize = COMMON.len() + sweepersim_robots::ROBOTS.len() + 1;

/// [`COMMON`], one description per robot, the dock.
const fn all_resources() -> [Resource; COUNT] {
    let mut all = [DOCK_RESOURCE; COUNT];
    let mut i = 0;
    while i < COMMON.len() {
        all[i] = COMMON[i];
        i += 1;
    }
    let mut r = 0;
    while r < sweepersim_robots::ROBOTS.len() {
        let robot = &sweepersim_robots::ROBOTS[r];
        all[i + r] = Resource {
            uri: robot.resource_uri,
            name: robot.resource_name,
            mime: "application/xml",
            // Only the default robot has boards.
            description: if r == 0 { "Geometry, dynamics, sensor placement and board wiring." } else { "Software in the loop only." },
            text: robot.sdf,
        };
        r += 1;
    }
    all
}

pub const DOCK: &str = text!("robots/s50/dock.sdf");

const TEMPLATE_CARGO: &str = r#"[package]
name = "my-firmware"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["cdylib"]

[profile.release]
debug = true

# Keep this crate out of any surrounding workspace.
[workspace]
"#;

/// The starter crate `firmware_template` writes.
pub const TEMPLATE: &[(&str, &str)] = &[
    ("Cargo.toml", TEMPLATE_CARGO),
    ("src/lib.rs", text!("examples/native-firmware/src/lib.rs")),
    ("src/mcu.rs", text!("examples/native-firmware/src/mcu.rs")),
    ("src/navigation.rs", text!("examples/native-firmware/src/navigation.rs")),
];

const V2_CARGO: &str = r#"[package]
name = "my-firmware"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["cdylib"]

[dependencies]
# The interface types, copied beside this crate.
sweepersim-sil = { path = "crates/sweepersim-sil" }

[profile.release]
debug = true

# Keep this crate out of any surrounding workspace.
[workspace]
"#;

/// A version 2 library over the types crate, with a copy of the crate.
pub const V2_TEMPLATE: &[(&str, &str)] = &[
    ("Cargo.toml", V2_CARGO),
    ("src/lib.rs", text!("examples/v2-firmware/src/lib.rs")),
    ("crates/sweepersim-sil/Cargo.toml", text!("crates/sweepersim-sil/Cargo.toml")),
    ("crates/sweepersim-sil/src/lib.rs", text!("crates/sweepersim-sil/src/lib.rs")),
    ("crates/sweepersim-sil/src/sil_contract.rs", text!("crates/sweepersim-sil/src/sil_contract.rs")),
    ("crates/sweepersim-sil/src/sil_contract/io.rs", text!("crates/sweepersim-sil/src/sil_contract/io.rs")),
    ("crates/sweepersim-sil/src/sil_contract/stream.rs", text!("crates/sweepersim-sil/src/sil_contract/stream.rs")),
    ("crates/sweepersim-sil/src/v2.rs", text!("crates/sweepersim-sil/src/v2.rs")),
    ("crates/sweepersim-sil/src/node_contract.rs", text!("crates/sweepersim-sil/src/node_contract.rs")),
    ("crates/sweepersim-sil/src/sil_tape.rs", text!("crates/sweepersim-sil/src/sil_tape.rs")),
];

/// The docking and charging library, one file.
pub const DOCK_TEMPLATE: &[(&str, &str)] = &[
    ("Cargo.toml", TEMPLATE_CARGO),
    ("src/lib.rs", text!("examples/dock-firmware/src/lib.rs")),
];

/// A scene: the floor plan the server evaluates against, and the files the
/// engine loads.
#[derive(Clone)]
pub struct Scene {
    pub id: String,
    pub description: String,
    pub class: &'static str,
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    /// Rows bottom-up, as in the scene file.
    pub grid: Vec<u8>,
    pub start: [f64; 3],
    pub dock: Option<[f64; 3]>,
    /// Scene JSON and the sibling files it names.
    files: Vec<(&'static str, String)>,
    /// The scene as `scene_register` takes it.
    pub form: Value,
    /// Cells with no floor or no room, beyond the walls; empty without any.
    pub no_go: Vec<bool>,
    /// What the text drawing shows beside walls.
    marks: Vec<(char, Area)>,
}

const ROOM: &str = text!("examples/native-firmware/scenes/room.json");
const DOCK_ROOM: &str = text!("examples/dock-s50.json");
const HOUSE: &str = text!("scenes/default/house.json");
const HOUSE_MESH: &str = text!("scenes/default/house.mesh");
const HOUSE_SURFACES: &str = text!("scenes/default/surfaces.xml");
const HOUSE_FURNITURE: &str = text!("scenes/default/furniture.xml");

fn pose(value: &Value) -> Option<[f64; 3]> {
    let a = value.as_array()?;
    let n = |i: usize| a.get(i).and_then(Value::as_f64).filter(|v| v.is_finite());
    (a.len() == 3).then_some(())?;
    Some([n(0)?, n(1)?, n(2)?])
}

impl Scene {
    fn from_json(id: &str, description: &str, class: &'static str, doc: &Value) -> Answer<Scene> {
        let size = |k: &str| doc[k].as_u64().filter(|v| (1..=2000).contains(v)).ok_or_else(|| invalid(format!("scene {k} must be 1..2000")));
        let (width, height) = (size("width")? as usize, size("height")? as usize);
        let cell = doc["cell"].as_f64().filter(|c| (0.01..=0.5).contains(c)).ok_or_else(|| invalid("scene cell must be 0.01..0.5 metres"))?;
        let grid = doc["grid"].as_str().unwrap_or("").as_bytes().to_vec();
        if grid.len() != width * height || !grid.iter().all(|c| matches!(c, b'#' | b'?' | b'.' | b'A'..=b'J')) {
            return Err(invalid("scene grid must hold width*height characters out of # ? . A-J, rows bottom-up"));
        }
        let start = pose(&doc["dockApproach"]).ok_or_else(|| invalid("scene needs a start pose [x,y,yaw]"))?;
        // A scene may mark the station's place without standing a dock there.
        let dock = pose(&doc["dock"]);
        Ok(Scene { id: id.into(), description: description.into(), class, width, height, cell, grid, start, dock, files: Vec::new(),
            form: Value::Null, no_go: Vec::new(), marks: Vec::new() })
    }

    fn builtin(id: &str, description: &str, class: &'static str, text: &str, edit: impl Fn(&mut Value)) -> Scene {
        let mut doc: Value = serde_json::from_str(text).expect("packaged scene");
        edit(&mut doc);
        let mut scene = Self::from_json(id, description, class, &doc).unwrap_or_else(|_| panic!("packaged scene {id}"));
        let packaged = Packaged {
            doc: &doc,
            mesh: doc.get("mesh").map(|_| HOUSE_MESH),
            surfaces: doc.get("surface").map(|_| HOUSE_SURFACES),
            soft: doc.get("soft").map(|_| HOUSE_FURNITURE),
        };
        let (form, marks) = world::describe(scene.plan(), &scene.grid, scene.start, scene.dock, &packaged);
        scene.form = form;
        scene.marks = marks;
        let mut files = Vec::new();
        if doc.get("mesh").is_some() {
            files.push(("house.mesh", HOUSE_MESH.to_owned()));
        }
        if doc.get("surface").is_some() {
            files.push(("surfaces.xml", HOUSE_SURFACES.to_owned()));
        }
        if doc.get("soft").is_some() {
            files.push(("furniture.xml", HOUSE_FURNITURE.to_owned()));
        }
        if let Some(object) = doc.as_object_mut() {
            object.remove("view");
        }
        if doc.get("dockFile").is_some() {
            doc["dockFile"] = json!("dock.sdf");
            files.push(("dock.sdf", DOCK.to_owned()));
        }
        files.insert(0, ("scene.json", doc.to_string()));
        scene.files = files;
        scene
    }

    pub fn builtins() -> Vec<Scene> {
        vec![
            Self::builtin("room", "4 x 3 m walled room with a box, a wall stub and a floor drop.", "synthetic", ROOM, |_| {}),
            Self::builtin("dock_room", "5 x 5 m walled room with a charging dock at the left wall; starts in front of it.", "synthetic", DOCK_ROOM, |_| {}),
            Self::builtin("house", "The default house: rooms, furniture and floor surfaces. Starts near the dock position (no dock body).", "default_house", HOUSE, |_| {}),
            Self::builtin("house_dock", "The default house with the charging dock standing.", "default_house", HOUSE, |doc| {
                doc["dockFile"] = json!("dock.sdf");
                // Clear of the dock body, on its axis.
                if let Some([x, y, yaw]) = pose(&doc["dock"]) {
                    doc["dockApproach"] = json!([x + 0.232 * yaw.cos(), y + 0.232 * yaw.sin(), yaw]);
                }
            }),
        ]
    }

    /// A client's scene, from a grid or from rectangles, with what
    /// `world` adds. A member the engine has no use for is an error, so no
    /// path inside a scene can reach the file system. Its floor surfaces are
    /// checked against those of `robot`.
    pub fn client(id: &str, doc: &Value, robot: &str) -> Answer<Scene> {
        let object = doc.as_object().ok_or_else(|| invalid("scene is an object"))?;
        let gridded = object.contains_key("grid");
        let own: &[&str] = if gridded {
            &["width", "height", "cell", "grid", "dockApproach", "start_pose", "drop", "dock"]
        } else {
            &["width_m", "height_m", "cell_m", "walls", "start_pose", "drop", "dock"]
        };
        let allowed: Vec<&str> = own.iter().chain(world::FEATURES.iter()).copied().collect();
        if object.keys().any(|k| !allowed.contains(&k.as_str())) {
            return Err(invalid("The scene has a member the engine has no use for.")
                .hint(format!("This form takes: {}.", allowed.join(", "))));
        }
        let start = doc.get("start_pose").or_else(|| doc.get("dockApproach").filter(|_| gridded));
        if gridded && object.contains_key("start_pose") && object.contains_key("dockApproach") {
            return Err(invalid("Give start_pose or dockApproach, not both."));
        }
        let start = start.cloned().ok_or_else(|| invalid("scene needs start_pose [x,y,yaw]"))?;
        let mut clean = serde_json::Map::new();
        clean.insert("dockApproach".into(), start);
        for key in ["drop", "dock"] {
            if let Some(v) = doc.get(key) {
                clean.insert(key.into(), v.clone());
            }
        }
        if gridded {
            for key in ["width", "height", "cell", "grid"] {
                if let Some(v) = doc.get(key) {
                    clean.insert(key.into(), v.clone());
                }
            }
        } else {
            let metres = |k: &str, low: f64, high: f64| {
                doc[k].as_f64().filter(|v| (low..=high).contains(v)).ok_or_else(|| invalid(format!("scene {k} must be {low}..{high}")))
            };
            let cell = if doc.get("cell_m").is_some() { metres("cell_m", 0.01, 0.5)? } else { 0.05 };
            let width = (metres("width_m", 0.5, 50.0)? / cell).round() as usize;
            let height = (metres("height_m", 0.5, 50.0)? / cell).round() as usize;
            if width == 0 || height == 0 || width > 2000 || height > 2000 || width * height > 1_000_000 {
                return Err(invalid("scene is too large: at most 1,000,000 cells"));
            }
            let mut grid = vec![b'.'; width * height];
            for y in 0..height {
                for x in 0..width {
                    if x == 0 || y == 0 || x + 1 == width || y + 1 == height {
                        grid[y * width + x] = b'#';
                    }
                }
            }
            clean.insert("width".into(), json!(width));
            clean.insert("height".into(), json!(height));
            clean.insert("cell".into(), json!(cell));
            clean.insert("grid".into(), json!(String::from_utf8(grid).expect("ascii")));
        }
        let mut files = Vec::new();
        if clean.contains_key("dock") {
            if pose(&clean["dock"]).is_none() {
                return Err(invalid("scene dock must be [x,y,yaw]"));
            }
            clean.insert("dockFile".into(), json!("dock.sdf"));
            files.push(world::dock_file());
        }
        let mut doc_out = Value::Object(clean);
        let mut scene = Self::from_json(id, "Registered by the client.", "client", &doc_out)?;
        let plan = scene.plan();
        // Walls, then the openings cut through them.
        for (key, paint) in [("walls", b'#'), ("doors", b'.')] {
            let Some(value) = doc.get(key) else { continue };
            let items = value.as_array().ok_or_else(|| invalid(format!("scene {key} is a list of [x0,y0,x1,y1]")))?;
            for item in items {
                let r = world::rect(plan, Some(item), key)?;
                let index = |v: f64, n: usize| ((v / plan.cell).floor().max(0.0) as usize).min(n - 1);
                for y in index(r[1], plan.height)..=index(r[3], plan.height) {
                    for x in index(r[0], plan.width)..=index(r[2], plan.width) {
                        let border = x == 0 || y == 0 || x + 1 == plan.width || y + 1 == plan.height;
                        if paint == b'.' && border {
                            return Err(invalid("scene doors: the outer border cannot be opened"));
                        }
                        scene.grid[y * plan.width + x] = paint;
                    }
                }
            }
        }
        let built = world::build(plan, &scene.grid, doc, scene.start, scene.dock, robot)?;
        scene.grid = built.grid;
        scene.no_go = built.no_go;
        scene.marks = built.marks;
        doc_out["grid"] = json!(String::from_utf8_lossy(&scene.grid));
        for (member, name) in built.members {
            doc_out[member] = json!(name);
        }
        files.extend(built.files);
        files.insert(0, ("scene.json", doc_out.to_string()));
        scene.files = files;
        scene.form = doc.clone();
        Ok(scene)
    }

    pub fn plan(&self) -> Plan {
        Plan { width: self.width, height: self.height, cell: self.cell }
    }

    /// The scene as structured data, with the legend of its members.
    pub fn json(&self) -> String {
        let note = if self.class == "client" {
            "The scene as it was registered."
        } else {
            "A description in the form scene_register takes. The built-in scene's mesh is more detailed: legs, overhangs and strips are bounding shapes of its parts, outlines are to the grid's cells and parts inside a soft body are left out, so registering this gives an approximation."
        };
        json!({"id":self.id,"legend":world::LEGEND,"note":note,"scene":self.form}).to_string()
    }

    /// Write the scene under `dir` and return the file the engine opens.
    pub fn materialize(&self, dir: &Path) -> std::io::Result<PathBuf> {
        for (name, text) in &self.files {
            std::fs::write(dir.join(name), text)?;
        }
        Ok(dir.join("scene.json"))
    }

    pub fn at(&self, x: f64, y: f64) -> u8 {
        let (i, j) = ((x / self.cell).floor(), (y / self.cell).floor());
        if i < 0.0 || j < 0.0 || i >= self.width as f64 || j >= self.height as f64 {
            return b'?';
        }
        self.grid[j as usize * self.width + i as usize]
    }

    pub fn open(c: u8) -> bool {
        !matches!(c, b'#' | b'?')
    }

    /// Cells whose centre a disc of `radius` can sweep from the start pose:
    /// the floor plan shrunk by the radius, flood filled, then grown again.
    /// An estimate from the floor plan alone; furniture that exists only in
    /// the mesh and floor drops are not considered.
    pub fn reachable(&self, radius: f64) -> Vec<bool> {
        let (w, h) = (self.width as isize, self.height as isize);
        let r = (radius / self.cell).ceil() as isize;
        let disc: Vec<(isize, isize)> = (-r..=r)
            .flat_map(|dy| (-r..=r).map(move |dx| (dx, dy)))
            .filter(|(dx, dy)| ((dx * dx + dy * dy) as f64).sqrt() * self.cell <= radius)
            .collect();
        let inside = |x: isize, y: isize| x >= 0 && y >= 0 && x < w && y < h;
        let open = |x: isize, y: isize| {
            inside(x, y) && Self::open(self.grid[(y * w + x) as usize]) && !self.no_go.get((y * w + x) as usize).is_some_and(|b| *b)
        };
        // Body centres that do not overlap anything.
        let fits: Vec<bool> = (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .map(|(x, y)| open(x, y) && disc.iter().all(|(dx, dy)| open(x + dx, y + dy)))
            .collect();
        let mut seen = vec![false; fits.len()];
        let mut queue = VecDeque::new();
        let (sx, sy) = ((self.start[0] / self.cell) as isize, (self.start[1] / self.cell) as isize);
        // The start may touch a wall; take every fitting centre next to it.
        for (dx, dy) in &disc {
            let (x, y) = (sx + dx, sy + dy);
            if inside(x, y) && fits[(y * w + x) as usize] && !seen[(y * w + x) as usize] {
                seen[(y * w + x) as usize] = true;
                queue.push_back((x, y));
            }
        }
        let mut covered = vec![false; fits.len()];
        while let Some((x, y)) = queue.pop_front() {
            for (dx, dy) in &disc {
                let (i, j) = (x + dx, y + dy);
                if open(i, j) {
                    covered[(j * w + i) as usize] = true;
                }
            }
            for (i, j) in [(x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)] {
                if inside(i, j) && fits[(j * w + i) as usize] && !seen[(j * w + i) as usize] {
                    seen[(j * w + i) as usize] = true;
                    queue.push_back((i, j));
                }
            }
        }
        covered
    }

    pub fn summary(&self) -> Value {
        json!({"id":self.id,"class":self.class,"description":self.description,
            "size_m":[self.width as f64 * self.cell, self.height as f64 * self.cell],"cell_m":self.cell,
            "start_pose":self.start,"dock_pose":self.dock})
    }

    /// The floor plan as text, top row first, shrunk to at most 80 columns.
    pub fn ascii(&self) -> String {
        let k = self.width.div_ceil(80).max(1);
        let mut out = format!(
            "Scene {}: {} Each character is {:.2} m; # wall, . floor, ? outside, S start, D dock. x grows right, y grows up.\n",
            self.id, self.description, k as f64 * self.cell
        );
        if !self.marks.is_empty() {
            out.push_str(&format!("{}. Details: resource sweepersim://scene/{}.json\n", world::MARKS, self.id));
        }
        let mark = |x0: usize, y0: usize, p: [f64; 3]| {
            let (i, j) = ((p[0] / self.cell) as usize, (p[1] / self.cell) as usize);
            (x0..x0 + k).contains(&i) && (y0..y0 + k).contains(&j)
        };
        for row in (0..self.height.div_ceil(k)).rev() {
            let y0 = row * k;
            for col in 0..self.width.div_ceil(k) {
                let x0 = col * k;
                let cells = (y0..(y0 + k).min(self.height))
                    .flat_map(|y| (x0..(x0 + k).min(self.width)).map(move |x| self.grid[y * self.width + x]));
                let mut c = '?';
                for cell in cells {
                    if cell == b'#' {
                        c = '#';
                        break;
                    }
                    if Self::open(cell) {
                        c = '.';
                    }
                }
                let size = k as f64 * self.cell;
                let middle = [(x0 as f64 * self.cell) + size / 2.0, (y0 as f64 * self.cell) + size / 2.0];
                // Later marks win; thin things count if they touch the character.
                for (symbol, area) in &self.marks {
                    let reach = if matches!(symbol, 'o' | '=') { size / 2.0 } else { 0.0 };
                    if area.holds(middle, reach) && (c != '#' || *symbol == 'o') && c != '?' {
                        c = *symbol;
                    }
                }
                if mark(x0, y0, self.start) {
                    c = 'S';
                } else if self.dock.is_some_and(|d| mark(x0, y0, d)) {
                    c = 'D';
                }
                out.push(c);
            }
            out.push('\n');
        }
        out
    }
}

/// The directory the owner named. Client paths are resolved inside it and
/// never echoed back.
#[derive(Clone)]
pub struct Workspace(Option<PathBuf>);

impl Workspace {
    pub fn new(dir: Option<&str>) -> Result<Self, &'static str> {
        match dir {
            None => Ok(Self(None)),
            Some(dir) => {
                let dir = Path::new(dir).canonicalize().map_err(|_| "--workspace is not an existing directory")?;
                if !dir.is_dir() {
                    return Err("--workspace is not an existing directory");
                }
                Ok(Self(Some(dir)))
            }
        }
    }

    pub fn root(&self) -> Answer<&Path> {
        self.0.as_deref().ok_or_else(|| {
            Fail::new("permission_denied", "This server has no workspace.")
                .hint("The owner starts it with --workspace DIR to allow file access inside DIR.")
        })
    }

    pub fn enabled(&self) -> bool {
        self.0.is_some()
    }

    fn relative(&self, name: &str) -> Answer<PathBuf> {
        let root = self.root()?;
        let given = Path::new(name);
        let relative = if given.is_absolute() { given.strip_prefix(root).map_err(|_| outside())? } else { given };
        if name.is_empty() || !relative.components().all(|c| matches!(c, Component::Normal(_) | Component::CurDir)) {
            return Err(outside());
        }
        Ok(root.join(relative))
    }

    /// An existing file or directory inside the workspace, links resolved.
    pub fn existing(&self, name: &str) -> Answer<PathBuf> {
        let path = self.relative(name)?;
        let real = path.canonicalize().map_err(|_| Fail::new("not_found", "No such file in the workspace.").hint("Paths are relative to the workspace directory; build the artifact first."))?;
        if real.starts_with(self.root()?) {
            Ok(real)
        } else {
            Err(outside())
        }
    }

    /// A file to create or overwrite inside the workspace.
    pub fn target(&self, name: &str) -> Answer<PathBuf> {
        let path = self.relative(name)?;
        let root = self.root()?;
        // Create missing directories one at a time, refusing links out.
        let mut at = root.to_path_buf();
        let parent = path.parent().ok_or_else(outside)?;
        for part in parent.strip_prefix(root).map_err(|_| outside())?.components() {
            at.push(part);
            if std::fs::symlink_metadata(&at).is_err() {
                std::fs::create_dir(&at).map_err(|_| Fail::new("io_error", "Cannot create the directory."))?;
            }
            if !at.canonicalize().is_ok_and(|real| real.starts_with(root) && real.is_dir()) {
                return Err(outside());
            }
        }
        if std::fs::symlink_metadata(&path).is_ok_and(|m| !m.is_file()) {
            return Err(outside());
        }
        Ok(path)
    }
}

fn outside() -> Fail {
    Fail::new("permission_denied", "The path is not inside the workspace.").hint("Use a plain relative path below the workspace directory.")
}

pub fn digest(bytes: &[u8]) -> String {
    let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x100_0000_01b3));
    format!("fnv1a64:{hash:016x}")
}

/// [`digest`] of a file too large to hold in memory.
fn file_digest(path: &Path) -> std::io::Result<String> {
    use std::io::Read;
    let mut file = std::fs::File::open(path)?;
    let mut block = vec![0u8; 1 << 20];
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    loop {
        let n = file.read(&mut block)?;
        if n == 0 {
            return Ok(format!("fnv1a64:{hash:016x}"));
        }
        hash = block[..n].iter().fold(hash, |h, b| (h ^ u64::from(*b)).wrapping_mul(0x100_0000_01b3));
    }
}

pub const KINDS: [&str; 4] = ["sil_library", "node_library", "mcu_image", "linux_boot"];

#[derive(Clone)]
pub struct Artifact {
    pub kind: &'static str,
    /// Where the current build is; read again at every session.
    pub path: PathBuf,
    pub kernel: Option<PathBuf>,
    pub origin: &'static str,
}

impl Artifact {
    /// A `linux_boot` artifact that is one file: a flash image. It is never
    /// copied: the robot reads and writes the registered file.
    fn is_flash_image(&self) -> bool {
        self.kind == "linux_boot" && self.kernel.is_none()
    }

    /// This artifact with its files copied under `dir`, so that a rebuild
    /// cannot change what a batch runs. A flash image stays where it is.
    pub fn pin(&self, dir: &Path, id: &str) -> Answer<Artifact> {
        let unreadable = || Fail::new("not_found", format!("The registered artifact {id} can no longer be read.")).hint("Rebuild it at the registered path, or register it again.");
        let mut pinned = self.clone();
        if self.is_flash_image() {
            return Ok(pinned);
        }
        if self.kind == "linux_boot" {
            let kernel = self.kernel.as_ref().ok_or_else(unreadable)?;
            pinned.path = dir.join(id);
            copy_tree(&self.path, &pinned.path, 0).map_err(|_| unreadable())?;
            let copy = dir.join(format!("{id}.kernel"));
            std::fs::copy(kernel, &copy).map_err(|_| unreadable())?;
            pinned.kernel = Some(copy);
        } else {
            let extension = self.path.extension().and_then(|e| e.to_str()).unwrap_or("bin");
            pinned.path = dir.join(format!("{id}.{extension}"));
            std::fs::copy(&self.path, &pinned.path).map_err(|_| unreadable())?;
        }
        Ok(pinned)
    }

    /// Copy the current build into the session's directory, so that a
    /// rebuild cannot change a running session, and describe it.
    pub fn snapshot(&self, dir: &Path, slot: &str) -> Answer<(Value, String)> {
        let unreadable = || Fail::new("not_found", format!("The registered {slot} artifact can no longer be read.")).hint("Rebuild it at the registered path, or register it again.");
        if self.is_flash_image() {
            // The board reads a sid16.bin beside the image; a client's is
            // refused also when it appears after registration.
            if self.origin == "client" && self.path.with_file_name("sid16.bin").symlink_metadata().is_ok() {
                return Err(Fail::new("permission_denied", "Device identity files are not accepted; remove sid16.bin."));
            }
            let digest = file_digest(&self.path).map_err(|_| unreadable())?;
            return Ok((json!({"kind":self.kind,"path":self.path}), digest));
        }
        if self.kind == "linux_boot" {
            let kernel = self.kernel.as_ref().ok_or_else(unreadable)?;
            let digest = digest(&std::fs::read(kernel).map_err(|_| unreadable())?);
            return Ok((json!({"kind":self.kind,"path":self.path,"kernel":kernel}), digest));
        }
        let bytes = std::fs::read(&self.path).map_err(|_| unreadable())?;
        let extension = self.path.extension().and_then(|e| e.to_str()).unwrap_or("bin");
        let copy = dir.join(format!("{slot}-artifact.{extension}"));
        std::fs::write(&copy, &bytes).map_err(|_| Fail::new("io_error", "Cannot write the session directory."))?;
        Ok((json!({"kind":self.kind,"path":copy}), digest(&bytes)))
    }
}

/// A boot directory, without device identity files.
fn copy_tree(from: &Path, to: &Path, depth: u8) -> std::io::Result<()> {
    std::fs::create_dir(to)?;
    for entry in std::fs::read_dir(from)? {
        let entry = entry?;
        let (path, name) = (entry.path(), entry.file_name());
        if name == "sid16.bin" {
            continue;
        }
        if path.is_dir() {
            if depth < 8 && !entry.file_type()?.is_symlink() {
                copy_tree(&path, &to.join(name), depth + 1)?;
            }
        } else {
            std::fs::copy(&path, to.join(name))?;
        }
    }
    Ok(())
}

pub fn valid_id(id: &str) -> bool {
    !id.is_empty() && id.len() <= 48 && id.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || matches!(b, b'_' | b'-'))
}

/// A private directory removed when dropped.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new() -> std::io::Result<Self> {
        let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos());
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!("sweepersim-mcp-{}-{nanos}-{n}", std::process::id()));
        let mut builder = std::fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        builder.create(&path)?;
        Ok(Self(path.canonicalize()?))
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}
