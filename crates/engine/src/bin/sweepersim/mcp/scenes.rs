// SPDX-License-Identifier: Apache-2.0
//! The scenes the server offers and those a client registers.

use super::fail::{invalid, Answer};
use super::scene_features::{self, Chassis, Packaged, Plan};
use crate::scene::{pose, Scene, DOCK};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use sweepersim_engine::PACKAGED_SCENES;

const DOCK_ROOM: &str = include_str!("../../../../../../scenes/dock-room.json");

impl Scene {
    /// A scene of the simulator's own: `text`, and the files beside it that
    /// the engine reads.
    fn builtin(
        id: &str,
        description: &str,
        class: &'static str,
        text: &str,
        beside: [Option<(&'static str, &'static str)>; 3],
        edit: impl Fn(&mut Value),
    ) -> Scene {
        let mut doc: Value = serde_json::from_str(text).expect("packaged scene");
        edit(&mut doc);
        let mut scene = Self::from_json(id, description, class, &doc)
            .unwrap_or_else(|_| panic!("packaged scene {id}"));
        let [mesh, surfaces, soft] = beside.map(|file| file.map(|(_, text)| text));
        let packaged = Packaged {
            doc: &doc,
            mesh,
            surfaces,
            soft,
        };
        let (form, marks) = scene_features::describe(
            scene.plan(),
            &scene.grid,
            scene.start,
            scene.dock,
            &packaged,
        );
        scene.form = form;
        scene.marks = marks;
        let mut files: Vec<_> = beside
            .into_iter()
            .flatten()
            .map(|(name, text)| (name, text.to_owned()))
            .collect();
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

    /// The packaged scenes, the default one also with its dock standing, and a
    /// room with a dock.
    pub fn builtins() -> Vec<Scene> {
        let dock_room =
            "5 x 5 m walled room with a charging dock at the left wall; starts in front of it.";
        let mut scenes = vec![Self::builtin(
            "dock_room",
            dock_room,
            "synthetic",
            DOCK_ROOM,
            [None; 3],
            |_| {},
        )];
        for (i, p) in PACKAGED_SCENES.iter().enumerate() {
            let beside = [p.mesh, p.surface, p.soft];
            let class = if i == 0 { "default_house" } else { "synthetic" };
            scenes.push(Self::builtin(
                p.id,
                p.description,
                class,
                p.json,
                beside,
                |_| {},
            ));
            if i == 0 {
                let id = format!("{}_dock", p.id);
                let description = format!("{} With the charging dock standing.", p.description);
                scenes.push(Self::builtin(
                    &id,
                    &description,
                    class,
                    p.json,
                    beside,
                    |doc| {
                        doc["dockFile"] = json!("dock.sdf");
                        // Clear of the dock body, on its axis.
                        if let Some([x, y, yaw]) = pose(&doc["dock"]) {
                            doc["dockApproach"] =
                                json!([x + 0.232 * yaw.cos(), y + 0.232 * yaw.sin(), yaw]);
                        }
                    },
                ));
            }
        }
        scenes
    }

    /// A client's scene, from a grid or from rectangles, with what
    /// `world` adds. A member the engine has no use for is an error, so no
    /// path inside a scene can reach the file system.
    pub fn client(id: &str, doc: &Value, robot: Chassis) -> Answer<Scene> {
        let object = doc
            .as_object()
            .ok_or_else(|| invalid("scene is an object"))?;
        let gridded = object.contains_key("grid");
        let own: &[&str] = if gridded {
            &[
                "width",
                "height",
                "cell",
                "grid",
                "dockApproach",
                "start_pose",
                "drop",
                "dock",
            ]
        } else {
            &[
                "width_m",
                "height_m",
                "cell_m",
                "walls",
                "start_pose",
                "drop",
                "dock",
            ]
        };
        let allowed: Vec<&str> = ["version"]
            .iter()
            .chain(own)
            .chain(scene_features::FEATURES.iter())
            .copied()
            .collect();
        if object.keys().any(|k| !allowed.contains(&k.as_str())) {
            return Err(invalid("The scene has a member the engine has no use for.")
                .hint(format!("This form takes: {}.", allowed.join(", "))));
        }
        if let Some(version) = object.get("version") {
            sweepersim_engine::host::check_scene_version(&version.to_string())
                .map_err(|e| invalid(e.to_string()))?;
        }
        let start = doc
            .get("start_pose")
            .or_else(|| doc.get("dockApproach").filter(|_| gridded));
        if gridded && object.contains_key("start_pose") && object.contains_key("dockApproach") {
            return Err(invalid("Give start_pose or dockApproach, not both."));
        }
        let start = start
            .cloned()
            .ok_or_else(|| invalid("scene needs start_pose [x,y,yaw]"))?;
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
                doc[k]
                    .as_f64()
                    .filter(|v| (low..=high).contains(v))
                    .ok_or_else(|| invalid(format!("scene {k} must be {low}..{high}")))
            };
            let cell = if doc.get("cell_m").is_some() {
                metres("cell_m", 0.01, 0.5)?
            } else {
                0.05
            };
            let width = (metres("width_m", 0.5, 50.0)? / cell).round() as usize;
            let height = (metres("height_m", 0.5, 50.0)? / cell).round() as usize;
            if width == 0
                || height == 0
                || width > 2000
                || height > 2000
                || width * height > 1_000_000
            {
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
            clean.insert(
                "grid".into(),
                json!(String::from_utf8(grid).expect("ascii")),
            );
        }
        let mut files = Vec::new();
        if clean.contains_key("dock") {
            if pose(&clean["dock"]).is_none() {
                return Err(invalid("scene dock must be [x,y,yaw]"));
            }
            clean.insert("dockFile".into(), json!("dock.sdf"));
            files.push(scene_features::dock_file());
        }
        let mut doc_out = Value::Object(clean);
        let mut scene = Self::from_json(id, "Registered by the client.", "client", &doc_out)
            .map_err(|e| invalid(e.to_string()))?;
        let plan = scene.plan();
        // Walls, then the openings cut through them.
        for (key, paint) in [("walls", b'#'), ("doors", b'.')] {
            let Some(value) = doc.get(key) else { continue };
            let items = value
                .as_array()
                .ok_or_else(|| invalid(format!("scene {key} is a list of [x0,y0,x1,y1]")))?;
            for item in items {
                let r = scene_features::rect(plan, Some(item), key)?;
                let index =
                    |v: f64, n: usize| ((v / plan.cell).floor().max(0.0) as usize).min(n - 1);
                for y in index(r[1], plan.height)..=index(r[3], plan.height) {
                    for x in index(r[0], plan.width)..=index(r[2], plan.width) {
                        let border =
                            x == 0 || y == 0 || x + 1 == plan.width || y + 1 == plan.height;
                        if paint == b'.' && border {
                            return Err(invalid("scene doors: the outer border cannot be opened"));
                        }
                        scene.grid[y * plan.width + x] = paint;
                    }
                }
            }
        }
        let built = scene_features::build(plan, &scene.grid, doc, scene.start, scene.dock, robot)?;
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

    /// The scene as `robot` finds it: what a client registered is built for
    /// the robot of each session, a packaged scene is as packaged.
    pub fn for_robot(&self, robot: Chassis) -> Answer<Scene> {
        if self.class == "client" {
            Scene::client(&self.id, &self.form, robot)
        } else {
            Ok(self.clone())
        }
    }

    pub fn plan(&self) -> Plan {
        Plan {
            width: self.width,
            height: self.height,
            cell: self.cell,
        }
    }

    /// The scene as structured data, with the legend of its members.
    pub fn json(&self) -> String {
        let note = if self.class == "client" {
            "The scene as it was registered."
        } else {
            "A description in the form scene_register takes. The built-in scene's mesh is more detailed: legs, overhangs and strips are bounding shapes of its parts, outlines are to the grid's cells and parts inside a soft body are left out, so registering this gives an approximation."
        };
        json!({"id":self.id,"legend":scene_features::LEGEND,"note":note,"scene":self.form})
            .to_string()
    }

    /// Write the scene under `dir` and return the file the engine opens.
    pub fn materialize(&self, dir: &Path) -> std::io::Result<PathBuf> {
        for (name, text) in &self.files {
            std::fs::write(dir.join(name), text)?;
        }
        Ok(dir.join("scene.json"))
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
            out.push_str(&format!(
                "{}. Details: resource sweepersim://scene/{}.json\n",
                scene_features::MARKS,
                self.id
            ));
        }
        let mark = |x0: usize, y0: usize, p: [f64; 3]| {
            let (i, j) = ((p[0] / self.cell) as usize, (p[1] / self.cell) as usize);
            (x0..x0 + k).contains(&i) && (y0..y0 + k).contains(&j)
        };
        for row in (0..self.height.div_ceil(k)).rev() {
            let y0 = row * k;
            for col in 0..self.width.div_ceil(k) {
                let x0 = col * k;
                let cells = (y0..(y0 + k).min(self.height)).flat_map(|y| {
                    (x0..(x0 + k).min(self.width)).map(move |x| self.grid[y * self.width + x])
                });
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
                let middle = [
                    (x0 as f64 * self.cell) + size / 2.0,
                    (y0 as f64 * self.cell) + size / 2.0,
                ];
                // Later marks win; thin things count if they touch the character.
                for (symbol, area) in &self.marks {
                    let reach = if matches!(symbol, 'o' | '=') {
                        size / 2.0
                    } else {
                        0.0
                    };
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
