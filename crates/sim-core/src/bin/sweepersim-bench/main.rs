// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-bench`: the command line of the MCU bench, the live line protocol and the
//! modes the desktop apps and tools start.

use sweepersim_engine::commands::{self, Options, Robot, ROBOT_RULE};
use std::sync::Arc;
use std::{env, process::ExitCode};

fn parse_options() -> Result<Option<Options>, String> {
    let mut args = env::args().skip(1);
    let mut ram_kib = 64;
    let mut end = 180_000_000;
    let mut image = env::var_os("SWEEPERSIM_FIRMWARE");
    let mut trace = false;
    let mut imu = false;
    let mut live = false;
    let mut external = false;
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--sram" => {
                ram_kib = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .filter(|n| matches!(n, 48 | 64))
                    .ok_or("--sram 48|64")?
            }
            "--ticks" => {
                end = args
                    .next()
                    .and_then(|s| s.parse().ok())
                    .ok_or("--ticks N")?
            }
            "--firmware" => image = Some(args.next().ok_or("--firmware FILE")?.into()),
            "--trace" => trace = true,
            "--imu" => imu = true,
            "--live" => live = true,
            "--external" => external = true,
            // `main` resolved it.
            "--robot" => {
                args.next().ok_or("--robot ID|FILE")?;
            }
            "--help" | "-h" => {
                println!(
                    "sweepersim-bench [--live] [--firmware FILE] [--robot ID|FILE] [--sram 48|64] [--imu] [--ticks N] [--trace]\n\
                    --robot ID|FILE: robot model, also SWEEPERSIM_ROBOT (the option wins). Default: the built-in Roborock S50. {}\n\
                    --live: state, step N, version, drive MPS RAD_S, lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH], lds-bumper MS, bin in|out, quit. The BMI160 IMU is modelled.\n\
                    lds-bumper MS: assert PD0 (spring-suspended LDS top-turret contact, active-low) for MS virtual ms; firmware emits TLV 0x25.\n\
                    --live --firmware -: stdin starts with a u32 LE length and the firmware bytes.\n\
                    --live --external: use rx HEX for AP bytes instead of the synthetic controller.\n\
                    64 KiB: boot and request MCU version, optionally exercise SPI2 via PA15.\n\
                    48 KiB: negative control, the vendor firmware's RAM test must fail.\n\
                    FILE defaults to SWEEPERSIM_FIRMWARE. No Linux guest or device access.",
                    ROBOT_RULE
                );
                return Ok(None);
            }
            _ => return Err(format!("unknown option {arg}")),
        }
    }
    if external && !live {
        return Err("--external requires --live".into());
    }
    let image = image
        .or_else(|| live.then(Default::default))
        .ok_or("Set SWEEPERSIM_FIRMWARE or pass --firmware FILE")?
        .into();
    Ok(Some(Options {
        external,
        image,
        ram_kib,
        end,
        imu: imu || live,
        trace,
        trace_duty: false,
        live,
    }))
}

fn run_mcu(robot: Arc<Robot>) -> ExitCode {
    let run = || match parse_options()? {
        Some(opts) => commands::probe(&opts, robot),
        None => Ok(()),
    };
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn main() -> std::process::ExitCode {
    let args: Vec<_> = std::env::args_os().collect();
    let robot = match commands::robot(&args, std::env::var_os("SWEEPERSIM_ROBOT").as_deref()) {
        Ok(robot) => robot,
        Err(e) => {
            eprintln!("error: {e}");
            return std::process::ExitCode::from(2);
        }
    };
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    if std::env::args_os().any(|arg| arg == "--allwinner-r16-native") {
        return match commands::allwinner_r16_native(robot) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("R16_NATIVE_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    if std::env::args_os().any(|arg| arg == "--replay-duty") {
        return match commands::duty_replay(robot) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(err) => {
                eprintln!("REPLAY_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    if std::env::args_os().any(|arg| arg == "--sil") {
        return match commands::sil(robot) {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("SIL_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    let handle = match std::thread::Builder::new()
        .name("sweepersim-stm32".to_string())
        .spawn(move || run_mcu(robot))
    {
        Ok(handle) => handle,
        Err(err) => {
            eprintln!("error: failed to spawn sweepersim-stm32 thread: {err}");
            return std::process::ExitCode::FAILURE;
        }
    };

    match handle.join() {
        Ok(code) => code,
        Err(_) => {
            eprintln!("error: sweepersim-stm32 thread panicked");
            std::process::ExitCode::FAILURE
        }
    }
}
