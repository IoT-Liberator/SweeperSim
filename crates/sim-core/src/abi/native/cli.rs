// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-bench --allwinner-r16-native`: the same run from a command line.

use super::*;

pub(super) fn cli_config() -> Result<(allwinner_r16::Config, allwinner_r16::Publish), String> {
    config_from(std::env::args_os().skip(1))
}

pub(super) fn config_from(
    args: impl Iterator<Item = std::ffi::OsString>,
) -> Result<(allwinner_r16::Config, allwinner_r16::Publish), String> {
    let mut args = args.peekable();
    let mut root = None;
    let mut flash = None;
    let mut kernel = None;
    let mut firmware = None;
    let mut scene_file = None;
    let mut scene_json = None;
    let mut magnetic_field_ut = None;
    let mut unicorn_lib = None;
    let mut shim_dir = None;
    let mut worker = None;
    let mut seconds = None;
    let mut auto_clean = false;
    let mut realtime = false;
    let mut parallel = true;
    let mut trace = false;
    let mut trace_duty = false;
    let mut record_slam: Option<PathBuf> = None;
    let mut ap_speed = allwinner_r16::ApSpeed::default();
    let mut map_saving = false;
    let mut publish = allwinner_r16::Publish::default();
    while let Some(arg) = args.next() {
        let flag = arg.to_str().ok_or("invalid option encoding")?;
        match flag {
            "--allwinner-r16-native" => {}
            // The model is chosen once per process by robot::active(); check
            // the value here so a bad one fails before the worker starts.
            "--robot" => {
                let value = args.next().and_then(|v| v.into_string().ok()).filter(|v| !v.is_empty());
                crate::robot::resolve_value(&value.ok_or("--robot ID|FILE")?)?;
            }
            "--auto-clean" => auto_clean = true,
            "--magnetic-field-ut" => {
                let value = args.next().and_then(|v| v.into_string().ok())
                    .ok_or("--magnetic-field-ut needs UTF-8 X,Y,Z")?;
                magnetic_field_ut = Some(value.parse()?);
            }
            "--trace-mcu" => trace = true,
            // The phone app's "Map saving" on the fresh data partition.
            "--map-saving" => map_saving = true,
            // Write what the AP receives, with the true pose, to FILE (slam_record.rs).
            "--record-slam" => {
                record_slam = Some(PathBuf::from(args.next().filter(|v| !v.is_empty()).ok_or("--record-slam FILE")?));
            }
            // Per physics span: the duty applied, the pose after it, and
            // whether the duty changed inside it, on stderr (see bench/closed_loop).
            "--trace-duty" => trace_duty = true,
            // The robot's own map every SECONDS of virtual time (allwinner_r16::RobotMap).
            "--robot-map" => {
                let value = args.next().and_then(|v| v.into_string().ok()).unwrap_or_default();
                publish.robot_map = allwinner_r16::robot_map_period(&value).map_err(|e| format!("--{e}"))?;
            }
            // Unattended runs go as fast as the host allows unless asked.
            "--pace" => {
                realtime = match args.next().as_deref().and_then(|v| v.to_str()) {
                    Some("realtime") => true,
                    Some("legacy") => false,
                    _ => return Err("--pace legacy|realtime".into()),
                }
            }
            // Parallel runs the MCU beside the AP and delivers AP bytes one
            // slice later. Serial is the timeline of the reference run.
            "--sync" => {
                parallel = match args.next().as_deref().and_then(|v| v.to_str()) {
                    Some("parallel") => true,
                    Some("serial") => false,
                    _ => return Err("--sync serial|parallel".into()),
                }
            }
            // Experimental: guest code per 0.5 ms slice, as a multiple of the
            // model's 400,000 bytes.
            "--ap-speed" => {
                let value = args.next().and_then(|v| v.into_string().ok()).ok_or("--ap-speed N")?;
                ap_speed = allwinner_r16::ApSpeed::parse(&value)?;
            }
            "--seconds" => {
                let value = args.next().ok_or("--seconds N")?;
                let n = value.to_str().and_then(|s| s.parse::<f64>().ok()).ok_or("--seconds N")?;
                seconds = duration(n)?;
            }
            "--root" | "--flash" | "--linux-image" | "--firmware" | "--scene" | "--scene-command"
            | "--unicorn-library" | "--shim-dir" | "--unicorn-worker" => {
                let value = args.next().ok_or_else(|| format!("{flag} requires a path"))?;
                if value.is_empty() || value.to_string_lossy().starts_with("--") {
                    return Err(format!("{flag} requires a path"));
                }
                let slot = match flag {
                    "--root" => &mut root,
                    // A whole-disk image in place of --root, read and written.
                    "--flash" => &mut flash,
                    "--linux-image" => &mut kernel,
                    "--firmware" => &mut firmware,
                    "--scene" => &mut scene_json,
                    "--scene-command" => &mut scene_file,
                    "--unicorn-library" => &mut unicorn_lib,
                    // The worker executable; by default the one beside sweepersim-bench.
                    "--unicorn-worker" => &mut worker,
                    _ => &mut shim_dir,
                };
                *slot = Some(PathBuf::from(value));
            }
            _ => return Err(format!("unknown native option {flag}")),
        }
    }
    if let Some(path) = record_slam {
        let from = scene_json.as_ref().or(scene_file.as_ref()).ok_or("--record-slam needs a scene file")?;
        let name = from.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        publish.record_slam = Some((path, name));
    }
    let scene = match (scene_json, scene_file) {
        (Some(file), None) | (None, Some(file)) => self::scene_file(&file)?,
        _ => return Err("--scene SCENE.json or --scene-command FILE required".into()),
    };
    let config = allwinner_r16::Config {
        robot: std::sync::Arc::new(crate::robot::try_selected()?.robot.clone()),
        nodes: Default::default(),
        boot: match (root, flash) {
            (Some(root), None) => allwinner_r16::BootSource::Directory(root),
            (None, Some(image)) => allwinner_r16::BootSource::Flash(image),
            _ => return Err("one of --root DIR or --flash FILE is required".into()),
        },
        kernel,
        firmware: firmware.ok_or("--firmware FILE required")?,
        scene,
        magnetic_field_ut,
        unicorn_lib: unicorn_lib.ok_or("--unicorn-library FILE required")?,
        shim_dir: shim_dir.ok_or("--shim-dir DIR required")?,
        worker,
        seconds,
        auto_clean,
        realtime,
        parallel,
        trace,
        trace_duty,
        ap_speed,
        map_saving,
    };
    Ok((config, publish))
}

pub(crate) fn cli() -> Result<(), String> {
    let (config, publish) = cli_config()?;
    let (tx, rx) = mpsc::sync_channel(QUEUE_CAPACITY);
    std::thread::Builder::new()
        .name("sweepersim-allwinner-r16-input".into())
        .spawn(move || {
            let mut input = io::stdin().lock();
            loop {
                let mut line = String::new();
                match (&mut input).take(MAX_COMMAND as u64 + 1).read_line(&mut line) {
                    Ok(0) => break,
                    Ok(n) if n <= MAX_COMMAND => {}
                    Ok(_) => {
                        eprintln!("R16_NATIVE_ERROR control command too long");
                        let _ = tx.send(String::from("quit"));
                        break;
                    }
                    Err(err) => {
                        eprintln!("R16_NATIVE_ERROR stdin: {err}");
                        let _ = tx.send(String::from("quit"));
                        break;
                    }
                }
                let Ok(command) = command_line(&line) else {
                    eprintln!("R16_NATIVE_ERROR invalid control command");
                    continue;
                };
                if tx.send(command.to_owned()).is_err() || command == "quit" {
                    break;
                }
            }
        })
        .map_err(|e| format!("cannot start control reader: {e}"))?;
    // EOF is not quit: unattended boot tests commonly use /dev/null.
    let mut next = || rx.try_recv().ok();
    let mut stdout = io::stdout().lock();
    allwinner_r16::run_publishing(config, publish, None, &mut stdout, &mut next).map_err(|e| e.to_string())?;
    stdout.flush().map_err(|e| e.to_string())
}
