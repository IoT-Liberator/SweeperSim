// SPDX-License-Identifier: Apache-2.0
//! Models, firmware artifacts, templates and scenes of this server.

use super::*;
use sweepersim_engine::host::{offered_firmware, read_firmware, recorded_processors};

impl Adapter {
    pub(super) fn model(&self, id: &Value) -> Answer<&Model> {
        self.models
            .iter()
            .find(|m| *id == m.facts.id.as_str())
            .ok_or_else(|| {
                let known: Vec<&str> = self.models.iter().map(|m| m.facts.id.as_str()).collect();
                invalid("Unknown model.").hint(format!("Models: {}.", known.join(", ")))
            })
    }

    pub(super) fn default_slots(&self, model: &Model) -> Value {
        // The owner's libraries, where their slots are this robot's.
        let owner = &self.options.libraries;
        if !owner.is_empty()
            && owner
                .iter()
                .all(|(slot, _)| slot == "all" || model.facts.slots.contains(slot))
        {
            return Value::Object(
                owner
                    .iter()
                    .map(|(slot, _)| (slot.clone(), json!(format!("owner_{slot}"))))
                    .collect(),
            );
        }
        // Else what the engine offers of the examples beside the server.
        let examples: Vec<PathBuf> = self.examples().map(|(_, path)| path.clone()).collect();
        let offered = offered_firmware(&model.source, &read_firmware(&examples))
            .into_iter()
            .filter_map(|(slot, file)| {
                let id = self.artifacts.iter().find(|(_, a)| a.path == file)?.0;
                Some((slot, json!(id)))
            });
        Value::Object(offered.collect())
    }

    /// The example libraries beside the server.
    fn examples(&self) -> impl Iterator<Item = (&'static str, &PathBuf)> {
        SWEEPS
            .into_iter()
            .chain([DEMO])
            .filter_map(|id| Some((id, &self.artifacts.get(id)?.path)))
    }

    /// The slots of the robot that each example library fills.
    pub(super) fn libraries_of(&self, model: &Model) -> Value {
        let fills = self.examples().filter_map(|(id, path)| {
            let library = read_firmware(std::slice::from_ref(path)).pop()?;
            let slots = library.slots(&model.source);
            (!slots.is_empty()).then(|| (id.to_owned(), json!(slots)))
        });
        Value::Object(fills.collect())
    }

    pub(super) fn scrub(&self, dir: &std::path::Path, copies: &[(PathBuf, String)]) -> Scrub {
        let mut list: Vec<(String, String)> = copies
            .iter()
            .map(|(p, name)| (path_text(p), name.clone()))
            .collect();
        list.push((path_text(dir), "<session>".into()));
        for model in self.models.iter().filter(|m| !m.builtin) {
            list.push((model.source.clone(), "<robot>".into()));
        }
        for artifact in self.artifacts.values() {
            list.push((path_text(&artifact.path), "<artifact>".into()));
        }
        if let Ok(root) = self.workspace.root() {
            list.push((path_text(root), "<workspace>".into()));
        }
        if let Some(exe) = std::env::current_exe()
            .ok()
            .and_then(|e| e.parent().map(path_text))
        {
            list.push((exe, "<server>".into()));
        }
        if let Ok(home) = std::env::var("HOME").or_else(|_| std::env::var("USERPROFILE")) {
            list.push((home, "<home>".into()));
        }
        Scrub(list)
    }

    pub(super) fn artifact(&self, id: &str) -> Answer<&Artifact> {
        self.artifacts.get(id).ok_or_else(|| {
            let known: Vec<&str> = self.artifacts.keys().map(String::as_str).collect();
            invalid("A slot names no registered artifact.").hint(format!(
                "Registered ids: {}. Add your own with firmware_register.",
                known.join(", ")
            ))
        })
    }

    pub(super) fn register(&mut self, args: &Value) -> Answer<Value> {
        if !self.options.allow_code {
            return Err(no_code());
        }
        let id = args["id"].as_str().unwrap_or("");
        if !valid_id(id) {
            return Err(invalid("id must be 1-48 characters of a-z, 0-9, _ and -."));
        }
        if self.artifacts.get(id).is_some_and(|a| a.origin != "client") {
            return Err(invalid(
                "This id belongs to the server or its owner; choose another.",
            ));
        }
        let kind = KINDS
            .into_iter()
            .find(|k| args["kind"] == *k)
            .expect("schema enum");
        let path = self
            .workspace
            .existing(args["path"].as_str().unwrap_or(""))?;
        let mut kernel = None;
        let (mut tree, mut initrd) = (None, None);
        let direct_kernel = kind == "linux_boot" && args.get("tree").is_some();
        if !direct_kernel && (args.get("tree").is_some() || args.get("initrd").is_some()) {
            return Err(invalid(
                "tree and initrd go with a linux_boot artifact whose path is a kernel.",
            ));
        }
        let disk_image = kind == "linux_boot" && path.is_file() && !direct_kernel;
        if disk_image {
            if args.get("kernel").is_some() {
                return Err(invalid(
                    "A flash image holds its own kernel; kernel goes with a boot directory.",
                ));
            }
            let beside = path.parent().map(|dir| dir.join("sid16.bin"));
            if beside.is_some_and(|file| std::fs::symlink_metadata(file).is_ok()) {
                return Err(Fail::new(
                    "permission_denied",
                    "Device identity files are not accepted; remove sid16.bin.",
                ));
            }
        } else if direct_kernel {
            if !path.is_file() || args.get("kernel").is_some() {
                return Err(invalid(
                    "With tree, path is your own arm64 Image; kernel goes with a boot directory.",
                ));
            }
            tree = Some(
                self.workspace
                    .existing(args["tree"].as_str().unwrap_or(""))?,
            );
            initrd = args["initrd"]
                .as_str()
                .map(|file| self.workspace.existing(file))
                .transpose()?;
        } else if kind == "linux_boot" {
            if !path.is_dir() {
                return Err(invalid("A linux_boot artifact is a flash image file, or a directory with params, fex.bin, flat.cpio and app/start."));
            }
            let root = self.workspace.root()?;
            for name in ["params", "fex.bin", "flat.cpio", "app/start"] {
                let ok = path
                    .join(name)
                    .canonicalize()
                    .is_ok_and(|p| p.starts_with(root) && p.is_file());
                if !ok {
                    return Err(invalid(format!(
                        "The boot directory lacks {name} (or it links outside the workspace)."
                    )));
                }
            }
            if std::fs::symlink_metadata(path.join("sid16.bin")).is_ok() {
                return Err(Fail::new(
                    "permission_denied",
                    "Device identity files are not accepted; remove sid16.bin.",
                ));
            }
            let image = args["kernel"].as_str().ok_or_else(|| {
                invalid("A linux_boot artifact needs kernel: your own ARM zImage or Image.")
            })?;
            kernel = Some(self.workspace.existing(image)?);
        } else {
            if args.get("kernel").is_some() {
                return Err(invalid("kernel applies to linux_boot only."));
            }
            if !path.is_file() {
                return Err(invalid("The artifact path must be a file."));
            }
        }
        if self.artifacts.len() >= MAX_ARTIFACTS && !self.artifacts.contains_key(id) {
            return Err(Fail::new(
                "limit_exceeded",
                "Too many artifacts; reuse an id.",
            ));
        }
        let artifact = Artifact {
            kind,
            path,
            kernel,
            tree,
            initrd,
            origin: "client",
        };
        let dir = TempDir::new()
            .map_err(|_| Fail::new("backend_failure", "Cannot create a temporary directory."))?;
        let (_, digest) = artifact.snapshot(&dir.0, "check")?;
        self.artifacts.insert(id.to_owned(), artifact);
        Ok(json!({"artifact":{"id":id,"kind":kind,"digest":digest},
            "note":"The file is read again at every session_create, session_reset, session_replay and batch scenario, so a rebuild needs no new registration."}))
    }

    /// `sweepersim replay` in its own process: the server never loads client code.
    pub(super) fn firmware_replay(&mut self, args: &Value) -> Answer<Value> {
        let recording = self
            .workspace
            .existing(args["recording"].as_str().unwrap_or(""))?;
        let dir = TempDir::new()
            .map_err(|_| Fail::new("backend_failure", "Cannot create a temporary directory."))?;
        let mut command = std::process::Command::new(
            std::env::current_exe()
                .map_err(|_| Fail::new("backend_failure", "Cannot find the server's program."))?,
        );
        command.arg("replay").arg(&recording).arg("--json");
        let mut copies = vec![(recording.clone(), "<recording>".to_owned())];
        // The recording names the slots, the navigating processor first.
        let names =
            recorded_processors(&recording).ok_or_else(|| invalid("This is not a recording."))?;
        if args["slots"]
            .as_object()
            .into_iter()
            .flatten()
            .any(|(slot, _)| !names.contains(slot))
        {
            return Err(invalid(format!(
                "The recording's slots are {}.",
                names.join(", ")
            )));
        }
        for slot in &names {
            let Some(id) = args["slots"][slot].as_str() else {
                continue;
            };
            let artifact = self.artifact(id)?;
            if artifact.kind != "firmware_library" {
                return Err(invalid("A replay takes firmware_library artifacts."));
            }
            if artifact.origin == "client" && !self.options.allow_code {
                return Err(no_code());
            }
            let (spec, _) = artifact.snapshot(&dir.0, slot)?;
            let path = PathBuf::from(spec["path"].as_str().unwrap_or(""));
            command
                .arg("--processor")
                .arg(format!("{slot}=library:{}", path.display()));
            copies.push((path, id.to_owned()));
        }
        let scrub = self.scrub(&dir.0, &copies);
        let limit = Duration::from_secs(self.options.hang * 30);
        let began = std::time::Instant::now();
        let mut report = replay_child(command, &dir.0, limit, &scrub)?;
        // Steps are 1 ms each; `compared` counts the outputs of every processor.
        let steps = report["steps"].as_u64().unwrap_or(0);
        stamp(&mut report, wall_ms(began), steps);
        Ok(report)
    }

    pub(super) fn template(&mut self, args: &Value) -> Answer<Value> {
        let dir = args["directory"]
            .as_str()
            .unwrap_or("")
            .trim_end_matches('/');
        let mut targets = Vec::new();
        for (name, text) in TEMPLATE {
            let target = self.workspace.target(&format!("{dir}/{name}"))?;
            if target.exists() {
                return Err(invalid(
                    "The directory already holds these files; choose another.",
                ));
            }
            targets.push((target, format!("{dir}/{name}"), *text));
        }
        let mut written = Vec::new();
        for (target, name, text) in targets {
            std::fs::write(target, text)
                .map_err(|_| Fail::new("io_error", "Cannot write the file."))?;
            written.push(name);
        }
        let file = format!(
            "{}my_firmware{}",
            std::env::consts::DLL_PREFIX,
            std::env::consts::DLL_SUFFIX
        );
        Ok(json!({"files":written,
            "build":format!("cargo build --release   (in {dir}; no dependencies outside the directory)"),
            "register":{"id":"mine","kind":"firmware_library","path":format!("{dir}/target/release/{file}")},
            "note":"The library is the whole robot: give its id in the slot all."}))
    }

    pub(super) fn register_scene(&mut self, args: &Value) -> Answer<Value> {
        let id = args["id"].as_str().unwrap_or("");
        if !valid_id(id) {
            return Err(invalid("id must be 1-48 characters of a-z, 0-9, _ and -."));
        }
        if self.scenes.get(id).is_some_and(|s| s.class != "client") {
            return Err(invalid("This id belongs to a built-in scene."));
        }
        if self.scenes.len() >= MAX_SCENES && !self.scenes.contains_key(id) {
            return Err(Fail::new("limit_exceeded", "Too many scenes; reuse an id."));
        }
        let doc = match (args.get("scene"), args["path"].as_str()) {
            (Some(doc), None) => doc.clone(),
            (None, Some(name)) => {
                let path = self.workspace.existing(name)?;
                let text = std::fs::metadata(&path)
                    .ok()
                    .filter(|m| m.is_file() && m.len() < 4 << 20)
                    .and_then(|_| std::fs::read_to_string(&path).ok())
                    .ok_or_else(|| {
                        invalid("The scene file is not readable JSON of at most 4 MiB.")
                    })?;
                serde_json::from_str(&text).map_err(|_| invalid("The scene file is not JSON."))?
            }
            _ => return Err(invalid("Give exactly one of scene or path.")),
        };
        // Judged here by the server's first robot, and again by each session's.
        let scene = Scene::client(id, &doc, (&self.models[0].facts).into())?;
        if !Scene::open(scene.at(scene.start[0], scene.start[1])) {
            return Err(invalid("The start pose is on a wall or outside the floor."));
        }
        let summary = scene.summary();
        let map = scene.ascii();
        self.scenes.insert(id.to_owned(), Arc::new(scene));
        Ok(json!({"scene_info":summary,"map":map}))
    }
}
