// SPDX-License-Identifier: Apache-2.0
//! `sweepersim`: the headless command line of the simulator.
//!
//! CLI runs and the MCP server over local stdio both use EngineHost and the
//! Session contract.
//!
//! Exit codes: 0 success, 1 the run ended before its deadline (wall limit,
//! stop), 2 configuration error, 3 run failure (backend failure, lost
//! output).

use sweepersim_error::Error;
mod mcp;
mod options;
mod repeat;
mod replay;
mod run;
mod run_evaluation;
mod scene;

use std::process::ExitCode;

pub struct Exit {
    pub code: i32,
    pub message: String,
}

pub fn exit(code: i32, message: impl Into<String>) -> Exit {
    Exit {
        code,
        message: message.into(),
    }
}

const RUN_USAGE: &str = concat!(
    "\
sweepersim run [--config FILE.toml|FILE.json] [options]
  Run one independent session headless to a virtual deadline and write its
  typed events as newline-delimited JSON, then a summary record.
  --scene FILE               scene JSON, or a file with the `lidar ...` command
  --start X,Y,YAW            start pose in scene metres/radians (default: the scene's)
  libraries in the processor slots:
    --processor SLOT=library:FILE    a firmware library; SLOT all is the whole robot
    --processor SLOT=registers:FILE  a register library instead of that processor's
                                     emulated image (S50)
  emulated mode, from your own images (S50 and K10+):
    --root DIR               Linux boot directory (Image, params, fex.bin, flat.cpio, app/start)
    --linux-image FILE       boot another raw kernel from the same directory (own image)
    --device-tree FILE       with --linux-image and without --root: boot an arm64 kernel and
                             its device tree directly (as the K10+'s chip is booted)
    --cpu auto|emulate|virtualize
                             how the K10+'s 64-bit processor is run. auto, the
                             default: virtualised where this computer can, else
                             emulated, which is slow and wants --shim-dir or an
                             installed SweeperSim
                             On a Mac, sign the K10+'s worker after each build:
                             codesign --force --sign - --entitlements
                             crates/hypervisor-worker/entitlements.plist
                             sweepersim-hypervisor-worker
    --initrd FILE            its initial RAM disk
    --flash FILE             instead of --root: boot from a whole-disk flash image.
                             The robot probably changes this file.
                             Keep a backup of the original image.
    --firmware FILE          vendor MCU flash image (or --custom-firmware FILE)
    --no-stand-in            the MCU alone: nothing asks it for its version or drives it;
                             its link carries only what --send puts there
    --unicorn-library FILE --shim-dir DIR          this host's ARM emulator
                             (default: the one of the package)
    --unicorn-worker FILE    the process that runs it (default: beside sweepersim)
    --magnetic-field-ut X,Y,Z  override the scene field in microtesla (+Z up)
    --chip-id-file FILE      emulated S50: the 16 bytes of your own chip's ID, in place
                             of sid16.bin beside the image. Do not share the file.
    --map-saving             emulated: turn the robot's \"Map saving\" setting on
    --ap-speed N             N x the original model's guest code per 0.5 ms AP slice
                             (N > 0, at most three decimals, at most 64; default 4;
                             1 is the original timebase)
    --sync serial|parallel   AP/MCU coupling (default parallel)
  --for DURATION             virtual end of the run, e.g. 600s, 250ms, 10m
  --pace realtime|max|N      host pacing (default max); emulated: realtime or max
  --press-start-at TIME      press Start/Clean at a virtual time (emulated: 120s only)
  --press-hold DURATION      how long the button is held (default 250ms)
  --command-at TIME ID       give a command of the phone app at a virtual time, repeatable: clean
                             or dock, on the K10+ run from a flash image
  --trace                    optional producers: MCU bus events (emulated), lidar frames (firmware libraries)
  --send CHANNEL=HEX[@TIME]  bytes for a serial port, repeatable; the MCU alone takes them on
                             mcu.usart1.rx (service console; with a time, as the firmware has
                             set no baud rate at the start) and mcu.usart2.rx (the link to Linux),
                             an emulated Linux on ap.uart0.rx, without a time
  --registers                when the run ends, record the registers of each image of your own;
                             with two emulated chips not together with --for, which stops them
                             for good: end the run with --wall-limit
  --record-slam FILE         emulated: record what Linux receives, with the true pose,
                             for sweepersim-slam-replay
  --sample-interval DURATION ground-truth sample interval with firmware libraries (default 200ms)
  --output FILE              events and summary (default stdout)
  --wall-limit DURATION      pause and give up after this much wall time (exit 1)
  --pause-at TIME --pause-hold DURATION   diagnostic: pause once, wait, resume
  sessions of firmware libraries (docs/firmware-interface.md):
    --link on|baud=N,latency=D,jitter=D,seed=N   the two processors talk over a serial link with faults
    --link-fault KIND[,dir=ap_to_mcu|mcu_to_ap][,p=P][,from=D][,to=D][,delay=D]  repeatable;
                             KIND is drop, duplicate, reorder, corrupt, delay or silence
    --storage DIR            persistent storage of the libraries, kept between runs
    --record-inputs FILE     record what each library is given and returns
    --record-from D --record-to D --record-max-mb N   bounds (default: all, at most 256 MiB)
  --robot ID|FILE            robot model, also SWEEPERSIM_ROBOT (the option wins; default roborock_s50).
                             ID is ",
    sweepersim_robot_catalog::id_list!(),
    "\n                             (case and -/_ ignored); a value with / or ending in .sdf is a file first, any other value an id first, then a file
  --seed N
  --max-trace-bytes N        events held until they are written (default 16 MiB)",
);

const OTHER_USAGE: &str = "\
sweepersim repeat --runs N [--jobs J] [--keep DIR] [--beside FILE]... RUN_OPTIONS
  Do the same run with seeds 1..N, one after another unless --jobs says more, and print a
  table of each with their median, smallest and largest. RUN_OPTIONS are those of run, with
  a scene file and --for. --beside adds a row for a recording of the same format (--output
  of run). --keep leaves seed-N.ndjson in DIR.
sweepersim replay RECORDING --processor SLOT=library:FILE ... [--json]
    one library for each processor of the recording
  Feed a recording to new builds and report the first step and output that differs
  (exit 0 same, 1 differs, 3 it cannot be replayed).
sweepersim names [--robot ID|FILE]
  The figures, inputs and outputs of the firmware interface that one robot has.
  For a description file it also says why a mesh beside it is not drawn.
sweepersim capabilities [--json]
  What each backend's adapter supports.
sweepersim mcp --robot ID|FILE.sdf [--robot ID|FILE.sdf]... [--workspace DIR [--allow-code]] [--processor SLOT=library:FILE]...
  Firmware test bench for MCP clients over local stdio, see docs/mcp.md.
  --workspace DIR names the only directory clients may read and write; --allow-code lets
  them run their own builds from it, with the owner's rights. --unicorn-library, --shim-dir,
  --unicorn-worker enable emulated Linux; --hang-timeout-s N bounds a silent firmware.
sweepersim --version
Exit codes: 0 success, 1 deadline not reached, 2 configuration error, 3 run failure.";

fn usage() -> String {
    format!("{RUN_USAGE}\n{OTHER_USAGE}")
}

fn names(args: &[String]) -> Exit {
    let robot = match args {
        [] => environment_robot(),
        [flag, value] if flag == "--robot" => Some(value.clone()),
        _ => return exit(2, "usage: sweepersim names [--robot ID|FILE]"),
    };
    match sweepersim_engine::host::firmware_names(robot.as_deref()) {
        Ok(text) => {
            print!("{text}");
            for sentence in sweepersim_engine::host::unread_members(None, robot.as_deref()) {
                eprintln!("sweepersim: {sentence}");
            }
            if let Some(fault) = mesh_fault(robot.as_deref()) {
                eprintln!("sweepersim: {fault}");
            }
            exit(0, "success")
        }
        Err(e) => exit(2, format!("configuration error: {e}")),
    }
}

/// Why a mesh beside the robot's description file is not drawn.
fn mesh_fault(robot: Option<&str>) -> Option<String> {
    let description = sweepersim_engine::host::robot_model(robot).ok()?.sdf;
    // A built-in robot's source names no file.
    if !description.is_file() {
        return None;
    }
    sweepersim_engine::view::robot_model(&description, None)
        .ok()?
        .fault
}

/// `SWEEPERSIM_ROBOT`, the robot of a command that names none.
fn environment_robot() -> Option<String> {
    std::env::var("SWEEPERSIM_ROBOT")
        .ok()
        .filter(|value| !value.is_empty())
}

fn capabilities(args: &[String]) -> Exit {
    use sweepersim_engine::host::{emulated_capabilities, json, native_capabilities, robot_model};
    use sweepersim_engine::session::{Capabilities, SessionOperation};
    let json_output = match args {
        [] => false,
        [flag] if flag == "--json" => true,
        _ => return exit(2, "usage: sweepersim capabilities [--json]"),
    };
    let native = match native_capabilities(environment_robot().as_deref()) {
        Ok(native) => native,
        Err(e) => return exit(2, format!("configuration error: {e}")),
    };
    let emulated = match emulated_capabilities(
        environment_robot().as_deref(),
        Some(options::START_PRESS_AT),
    ) {
        Ok(emulated) => emulated,
        Err(e) => return exit(2, format!("configuration error: {e}")),
    };
    let robot = match robot_model(environment_robot().as_deref()) {
        Ok(model) => model.id,
        Err(e) => return exit(2, format!("configuration error: {e}")),
    };
    let backends: [(&str, Result<Capabilities, Error>); 2] =
        [("native", Ok(native)), ("emulated", emulated)];
    if json_output {
        for (name, caps) in &backends {
            let record = json::Object::new()
                .str("record", "capabilities")
                .str("backend", name)
                .str("robot", &robot);
            let record = match caps {
                Ok(caps) => record.raw("capabilities", &json::capabilities(caps)),
                Err(why) => record
                    .raw("capabilities", "null")
                    .str("why", &why.to_string()),
            };
            println!("{}", record.finish());
        }
        return exit(0, "success");
    }
    use SessionOperation::*;
    let all = [
        Start,
        RunUntil,
        Resume,
        Pause,
        Stop,
        Reset,
        SetPace,
        Step,
        Observation,
        Metrics,
        Events,
        ConfigureTrace,
        Inject,
    ];
    println!("robot: {robot} (SWEEPERSIM_ROBOT names another)");
    for (name, caps) in &backends {
        let names = |ops: &mut dyn Iterator<Item = &SessionOperation>| {
            ops.map(|op| format!("{op:?}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        println!("{name}:");
        let caps = match caps {
            Ok(caps) => caps,
            Err(why) => {
                println!("  none: {why}");
                continue;
            }
        };
        println!("  supported:   {}", names(&mut caps.operations.iter()));
        println!(
            "  unsupported: {}",
            names(&mut all.iter().filter(|op| !caps.operations.contains(op)))
        );
        println!("  deadlines:   {:?}", caps.deadlines);
        println!(
            "  inputs:      {:?}; buttons {:?}",
            caps.input_landing, caps.buttons
        );
        let injectable: Vec<&str> = caps
            .channels
            .iter()
            .filter(|c| c.can_inject)
            .map(|c| c.id.0.as_str())
            .collect();
        println!("  bus inputs:  {injectable:?}");
        let steps = [
            ("sync_boundary", caps.sync_step),
            ("native_tick", caps.native_tick),
        ];
        let steps: Vec<&str> = steps
            .iter()
            .filter(|(_, on)| *on)
            .map(|(n, _)| *n)
            .collect();
        println!("  steps:       {steps:?}");
        println!(
            "  pace:        factors: {}; changes while running: {}",
            caps.pace_factors, caps.pace_while_running
        );
        println!("  event times: {:?}", caps.event_timing);
        let channels: Vec<&str> = caps.channels.iter().map(|c| c.id.0.as_str()).collect();
        println!("  channels:    {}", channels.join(", "));
        let signals: Vec<&str> = caps.signals.iter().map(|s| s.id.0.as_str()).collect();
        println!("  signals:     {}", signals.join(", "));
    }
    exit(0, "success")
}

fn dispatch(args: &[String]) -> Exit {
    match args.first().map(String::as_str) {
        Some("run") if args.iter().any(|a| a == "--help" || a == "-h") => {
            println!("{RUN_USAGE}");
            exit(0, "success")
        }
        Some("run") => match options::parse(&args[1..]) {
            Ok(spec) => run::run(spec),
            Err(message) => exit(2, format!("configuration error: {message}")),
        },
        Some("repeat") => repeat::run(&args[1..]),
        Some("names") => names(&args[1..]),
        Some("capabilities") => capabilities(&args[1..]),
        Some("replay") => replay::run(&args[1..]),
        Some("mcp") => mcp::serve(&args[1..]),
        // Started by `mcp` only: one session in its own process.
        Some("mcp-worker") => mcp::worker::end(if mcp::worker::serve() == ExitCode::SUCCESS {
            0
        } else {
            3
        }),
        Some("--help" | "-h" | "help") => {
            println!("{}", usage());
            exit(0, "success")
        }
        Some("--version") if args.len() == 1 => {
            println!("sweepersim {}", sweepersim_engine::VERSION);
            exit(0, "success")
        }
        _ => exit(2, usage()),
    }
}

fn main() -> ExitCode {
    let Ok(args) = std::env::args_os()
        .skip(1)
        .map(|arg| arg.into_string())
        .collect::<Result<Vec<_>, _>>()
    else {
        eprintln!("sweepersim: options must be UTF-8");
        return ExitCode::from(2);
    };
    let outcome = dispatch(&args);
    if outcome.code != 0 {
        eprintln!("sweepersim: {}", outcome.message);
    }
    let code = outcome.code.clamp(0, 255);
    // What is still buffered would be lost by leaving without exit handlers.
    let _ = std::io::Write::flush(&mut std::io::stdout());
    sweepersim_engine::host::leave_if_library_stuck(code);
    ExitCode::from(code as u8)
}
