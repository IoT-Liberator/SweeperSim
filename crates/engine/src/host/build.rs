// SPDX-License-Identifier: Apache-2.0
//! A session's configuration checked and turned into the plan of its robot's
//! thread and what the session can do: firmware libraries, chips the session
//! steps, or the board with both its processors.

use super::options;
use super::*;
use crate::description::Selected;
use crate::robot_classes::Setup;

pub(super) struct Built {
    pub(super) mode: RunMode,
    pub(super) processors: Vec<ProcessorSpec>,
    pub(super) floors: Vec<String>,
    pub(super) plan: session_loop::RobotPlan,
    pub(super) capabilities: Capabilities,
    pub(super) start: Pose,
}

/// How often a run is sampled, ms: every 200 unless the session asks otherwise.
pub(super) fn sample_ms(config: &SessionConfig) -> SessionResult<u64> {
    match config.recording.signal_interval {
        None => Ok(200),
        Some(interval) if interval.0 >= MS && interval.0 % MS == 0 => Ok(interval.0 / MS),
        Some(_) => invalid("samples are whole milliseconds"),
    }
}

/// What every kind of run takes from the configuration, read once.
struct Asked<'a> {
    config: &'a SessionConfig,
    mode: RunMode,
    spec: crate::scene::command::SceneSpec,
    /// The scene as the engine was given it.
    command: String,
    scene_state: Arc<SceneState>,
    start: Pose,
    robot_map: MapRequest,
}

impl EngineHost {
    pub(super) fn build(&self, config: &SessionConfig, attach: &Attach) -> SessionResult<Built> {
        if config
            .battery_soc
            .is_some_and(|soc| !(0.0..=1.0).contains(&soc))
        {
            return invalid("the battery's state of charge lies in 0..1");
        }
        // A session's model belongs to it: read it once.
        let source = config.robot.sdf.to_string_lossy();
        let choice = crate::description::resolve_value(&source).map_err(|e| {
            SessionError::InvalidArgument {
                detail: e.to_string(),
            }
        })?;
        if choice.id() != config.robot.id {
            return unsupported(
                "create",
                format!(
                    "robot id {} does not match its SDF {}",
                    config.robot.id, source
                ),
            );
        }
        let filled = config
            .slots
            .iter()
            .map(|(slot, image)| (slot.0.as_str(), kind_of(image)))
            .collect();
        check_set(&choice.robot, &filled)?;
        let Some(mode) = config.mode() else {
            return invalid("no processor slot is filled");
        };
        if mode != RunMode::FirmwareLibraries && config.libraries != LibraryOptions::default() {
            return unsupported(
                "create",
                "link, storage and recordings belong to sessions of firmware libraries",
            );
        }
        let topology = choice.robot.topology();
        if let Some(end) = config.end {
            if end.0 == 0 || end.0 > 86_400 * 1000 * MS {
                return invalid("the end of the timeline must lie in (0, 86400 s]");
            }
        }
        existing(&config.scene.asset, "scene")?;
        let command = scene_command(&config.scene.asset, &config.scene.start)?;
        let mut spec = crate::scene::command::SceneSpec::parse(&command).map_err(|e| {
            SessionError::InvalidArgument {
                detail: e.to_string(),
            }
        })?;
        seat(&mut spec, &choice.robot, &config.scene.start)?;
        let start = Pose {
            position_m: [spec.start[0], spec.start[1], 0.0],
            rpy_rad: [0.0, 0.0, spec.start[2]],
        };
        let scene_state = Arc::new(SceneState {
            revision: 0,
            config: config.scene.clone(),
        });
        let asked = Asked {
            config,
            mode,
            spec,
            command,
            scene_state,
            start,
            robot_map: attach.robot_map.clone(),
        };
        match mode {
            RunMode::FirmwareLibraries => libraries(asked, choice),
            // Chips a session steps and paces: one processor that does both, or
            // the board's MCU without its Linux processor. A pair of them runs
            // on the board.
            _ if topology == Topology::Direct
                || (topology == Topology::Distributed
                    && !config.slots.contains_key(&SlotId(
                        crate::description::lanes(&choice.robot.processors)[0].clone(),
                    ))) =>
            {
                images(asked, Arc::new(choice.robot), &self.settings)
            }
            RunMode::VendorImages | RunMode::OwnImages | RunMode::RegisterLibraries => {
                self.build_emulated(asked, Arc::new(choice.robot))
            }
        }
    }

    /// A run of the board with both its processors.
    fn build_emulated(&self, asked: Asked, robot: Arc<Robot>) -> SessionResult<Built> {
        let Asked {
            config,
            mode,
            spec,
            command: scene,
            scene_state,
            start,
            robot_map,
        } = asked;
        let processors = robot.processors.clone();
        let names = crate::description::lanes(&robot.processors);
        let floors = robot.floor_names();
        let [ap_slot, mcu_slot] = [names[0].as_str(), names[1].as_str()];
        options::check(&robot, config)?;
        let Some(pair) = emulated_pair(&robot) else {
            return unsupported("create", crate::description::board_refusal());
        };
        let mut capabilities = (pair.capabilities)(&robot, config.board.start_press_at);
        if config.board.board_access {
            capabilities.deadlines = DeadlineSupport::Any {
                resolution: VirtualDuration(500_000),
            };
        }
        // Only an image its owner calls their own can be read back.
        if matches!(
            config.slots.get(&SlotId(mcu_slot.into())),
            Some(SlotImage::Custom { .. })
        ) {
            let operations = &mut capabilities
                .slots
                .get_mut(&SlotId(mcu_slot.into()))
                .unwrap()
                .operations;
            operations.extend([SlotOperation::Registers, SlotOperation::ReadPhysicalMemory]);
        }
        let mut library = |name: &str| -> SessionResult<Option<PathBuf>> {
            let id = SlotId(name.into());
            let SlotImage::RegisterLibrary { path } = &config.slots[&id] else {
                return Ok(None);
            };
            existing(path, &format!("{name} register library"))?;
            capabilities.slots.get_mut(&id).unwrap().execution = Execution::Native;
            Ok(Some(path.clone()))
        };
        let ap_is_library = library(ap_slot)?.is_some();
        let mcu_is_library = library(mcu_slot)?.is_some();
        let artifacts = |name: &str| match config.slots[&SlotId(name.into())].artifacts() {
            Some(artifacts) => artifacts,
            None => unreachable!("a processor slot has no boot image"),
        };
        if !mcu_is_library {
            let ImageArtifacts::Raw(firmware) = artifacts(mcu_slot) else {
                return unsupported("create", RAW_MCU_IMAGE_ONLY);
            };
            existing(firmware, "MCU image")?;
        }
        // Never locate a worker, Linux directory or shared emulator for a
        // local AP.
        let (unicorn, shim, worker) = if ap_is_library {
            (PathBuf::new(), PathBuf::new(), None)
        } else {
            match artifacts(ap_slot) {
                ImageArtifacts::BootDirectory { root, kernel } => {
                    existing(root, "AP boot directory")?;
                    if let Some(kernel) = kernel {
                        existing(kernel, "kernel image")?;
                    }
                }
                ImageArtifacts::FlashImage(image) => existing(image, "flash image")?,
                _ => {
                    return unsupported(
                        "create",
                        "the emulated AP boots from a boot directory or a flash image",
                    )
                }
            }
            let worker = match crate::processor::allwinner_r16::locate(
                self.settings.unicorn_worker.as_deref(),
            ) {
                Ok(worker) => worker,
                Err(error) => return invalid(error.to_string()),
            };
            let packed = packed_emulator(&worker);
            let (packed_library, packed_shims) = packed.unzip();
            let (Some(unicorn), Some(shim)) = (
                self.settings.unicorn_library.clone().or(packed_library),
                self.settings.shim_dir.clone().or(packed_shims),
            ) else {
                return invalid(Message::WorkerNoEmulator.text());
            };
            (unicorn, shim, Some(worker))
        };
        if let Some(file) = &config.board.chip_id_file {
            existing(file, "chip ID file")?;
        }
        if let Pace::Factor(_) = config.pace {
            return unsupported("create", "the board paces at 1x or not at all");
        }
        // A board that boots Linux takes its one timed press before the start.
        let scheduled = config
            .board
            .start_press_at
            .map(|at| session_loop::Scheduled {
                at,
                button: "start",
                refusal: format!(
                    "the board schedules only one Start/Clean press, at {} s",
                    at.0 as f64 / 1e9
                ),
            });
        let class = class_of(robot.board.as_deref());
        let images: BTreeMap<String, SlotImage> = config
            .slots
            .iter()
            .map(|(slot, image)| (slot.0.clone(), image.clone()))
            .collect();
        let (seed, battery_soc) = (config.seed, config.battery_soc);
        let chosen = (config.coupling == Coupling::Parallel, config.board.clone());
        let scene_name = config
            .scene
            .asset
            .file_name()
            .map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let record_slam = config
            .board
            .record_slam
            .clone()
            .map(|path| (path, scene_name));
        let setup = move |readouts| {
            let (parallel, board) = chosen.clone();
            let processors = crate::robot_classes::Processors::Images {
                robot: robot.clone(),
                images: images.clone(),
                seed,
            };
            let options = ClassOptions::EmulatedPair(BoardRun {
                scene: scene.clone(),
                unicorn: unicorn.clone(),
                shim: shim.clone(),
                worker: worker.clone(),
                parallel,
                speed: board.ap_speed,
                map_saving: board.map_saving,
                chip_id_file: board.chip_id_file.clone(),
                record_slam: record_slam.clone(),
                magnetic_field_ut: board.magnetic_field_ut,
                board_view: board.board_access,
                ..Default::default()
            });
            Setup {
                battery_soc,
                map_request: robot_map.clone(),
                options,
                ..Setup::new(processors, spec.clone(), scene_state.clone(), readouts, 200)
            }
        };
        let plan = session_loop::RobotPlan {
            setup: Box::new(setup),
            class,
            manner: Manner {
                backend: "emulated",
                self_paced: true,
                live_inputs: true,
            },
            end: config.end,
            initial: at_time_zero(),
            scheduled,
        };
        Ok(Built {
            mode,
            processors,
            floors,
            plan,
            capabilities,
            start,
        })
    }
}

/// A run of firmware libraries.
fn libraries(asked: Asked, choice: Selected) -> SessionResult<Built> {
    let Asked {
        config,
        mode,
        spec,
        scene_state,
        start,
        ..
    } = asked;
    let processors = choice.robot.processors.clone();
    let floors = choice.robot.floor_names();
    let slot = |name: &str| &config.slots[&SlotId(name.into())];
    let library = |name: &str| -> SessionResult<PathBuf> {
        let SlotImage::FirmwareLibrary { path } = slot(name) else {
            unreachable!()
        };
        existing(path, &format!("{name} library"))?;
        Ok(path.clone())
    };
    let sample_ms = sample_ms(config)?;
    options::check(&choice.robot, config)?;
    let hash = |bytes: &[u8]| format!("fnv1a64:{:016x}", crate::encoding::fnv1a64(bytes));
    let scene_bytes =
        std::fs::read(&config.scene.asset).map_err(|e| SessionError::InvalidArgument {
            detail: format!("scene: {e}"),
        })?;
    let identity = vec![
        ("robot_sdf", hash(choice.text().as_bytes())),
        ("scene", hash(&scene_bytes)),
        (
            "start",
            format!(
                "{:?},{:?},{:?}",
                spec.start[0], spec.start[1], spec.start[2]
            ),
        ),
        ("seed", config.seed.to_string()),
    ];
    let selected = Arc::new(choice.robot);
    let capabilities = native_for(&selected);
    let libraries = config
        .slots
        .keys()
        .map(|slot| Ok((slot.0.clone(), library(&slot.0)?)))
        .collect::<SessionResult<Vec<_>>>()?;
    let mut library_set = crate::library_runner::engine::LibrarySet::of(selected, &libraries)
        .map_err(|e| SessionError::InvalidArgument {
            detail: e.to_string(),
        })?;
    if let Some(link) = &config.libraries.link {
        link.check().map_err(|e| SessionError::InvalidArgument {
            detail: e.to_string(),
        })?;
        if let Err(detail) = library_set.join(link.clone()) {
            return unsupported("create", detail);
        }
    }
    library_set.storage = config.libraries.storage.clone();
    library_set.seed = config.seed;
    library_set.record = config.libraries.record.clone();
    library_set.identity = identity;
    let battery_soc = config.battery_soc;
    let initial = crate::robot_classes::library_clock(0, &processors);
    let class = class_of(library_set.robot.board.as_deref());
    let setup = move |readouts| {
        let processors = crate::robot_classes::Processors::Libraries(library_set.clone());
        Setup {
            battery_soc,
            ..Setup::new(
                processors,
                spec.clone(),
                scene_state.clone(),
                readouts,
                sample_ms,
            )
        }
    };
    let plan = session_loop::RobotPlan {
        setup: Box::new(setup),
        class,
        manner: Manner {
            backend: "robot",
            self_paced: false,
            live_inputs: false,
        },
        end: config.end,
        initial,
        scheduled: None,
    };
    Ok(Built {
        mode,
        processors,
        floors,
        plan,
        capabilities,
        start,
    })
}

/// A run of chips that the session steps and paces.
fn images(asked: Asked, robot: Arc<Robot>, settings: &HostSettings) -> SessionResult<Built> {
    let Asked {
        config,
        mode,
        spec,
        scene_state,
        start,
        robot_map,
        ..
    } = asked;
    let names = crate::description::lanes(&robot.processors);
    // The board's MCU without its Linux processor.
    let alone = robot.topology() == Topology::Distributed;
    options::check(&robot, config)?;
    for (slot, image) in &config.slots {
        match (alone, image.artifacts()) {
            (true, Some(ImageArtifacts::Raw(firmware))) => existing(firmware, "MCU image")?,
            (true, _) => return unsupported("create", RAW_MCU_IMAGE_ONLY),
            (false, Some(ImageArtifacts::FlashImage(flash))) => existing(flash, "flash image")?,
            (
                false,
                Some(ImageArtifacts::Kernel {
                    image,
                    tree,
                    initrd,
                }),
            ) => {
                existing(image, "kernel image")?;
                existing(tree, "device tree")?;
                if let Some(initrd) = initrd {
                    existing(initrd, "initial RAM disk")?;
                }
            }
            (false, _) => {
                let detail = format!(
                    "slot {} boots from a flash image, or from a kernel and its device tree",
                    slot.0
                );
                return unsupported("create", detail);
            }
        }
    }
    let images: BTreeMap<String, SlotImage> = config
        .slots
        .iter()
        .map(|(slot, image)| (slot.0.clone(), image.clone()))
        .collect();
    let sample_ms = sample_ms(config)?;
    let cpu = config.board.cpu;
    let arm64 = robot
        .processors
        .iter()
        .any(|p| crate::description::is_arm64(&p.chip));
    if arm64 {
        crate::processor::rk3308::engine(cpu).map_err(|why| SessionError::Unsupported {
            operation: "create".into(),
            detail: why.to_string(),
        })?;
    }
    let shim_dir = settings.shim_dir.clone();
    let (board_view, without_stand_in) = (config.board.board_access, config.board.without_stand_in);
    let (capabilities, backend) = if alone {
        let image = &config.slots[&SlotId(names[1].clone())];
        let Some(pair) = emulated_pair(&robot) else {
            return unsupported("create", crate::description::board_refusal());
        };
        (
            (pair.motion_alone)(&robot, image, !without_stand_in),
            "emulated",
        )
    } else {
        (images_for(config, &robot), "robot")
    };
    let processors = robot.processors.clone();
    let floors = robot.floor_names();
    let (seed, battery_soc) = (config.seed, config.battery_soc);
    let class = class_of(robot.board.as_deref());
    let setup = move |readouts| {
        let processors = crate::robot_classes::Processors::Images {
            robot: robot.clone(),
            images: images.clone(),
            seed,
        };
        let options = if alone {
            ClassOptions::EmulatedPair(BoardRun {
                board_view,
                without_stand_in,
                ..Default::default()
            })
        } else {
            ClassOptions::None
        };
        Setup {
            battery_soc,
            map_request: robot_map.clone(),
            options,
            cpu,
            shim_dir: shim_dir.clone(),
            ..Setup::new(
                processors,
                spec.clone(),
                scene_state.clone(),
                readouts,
                sample_ms,
            )
        }
    };
    let plan = session_loop::RobotPlan {
        setup: Box::new(setup),
        class,
        manner: Manner {
            backend,
            self_paced: false,
            live_inputs: alone,
        },
        end: config.end,
        initial: at_time_zero(),
        scheduled: None,
    };
    Ok(Built {
        mode,
        processors,
        floors,
        plan,
        capabilities,
        start,
    })
}

/// The ARM emulator a package holds for the worker at `worker`, and the folder
/// of its shims: beside it, in `worker` or in the app bundle's `Frameworks`.
pub(super) fn packed_emulator(worker: &Path) -> Option<(PathBuf, PathBuf)> {
    let file = if cfg!(windows) {
        "unicorn.dll"
    } else if cfg!(target_os = "macos") {
        "libunicorn.2.dylib"
    } else {
        "libunicorn.so.2"
    };
    [".", "worker", "../Frameworks"]
        .map(|folder| worker.with_file_name(folder))
        .into_iter()
        .map(|folder| (folder.join(file), folder))
        .find(|(library, _)| library.is_file())
}
