// SPDX-License-Identifier: GPL-2.0-only
//! sweepersim-unicorn-worker: runs the Allwinner R16 of the simulator on Unicorn 2.1.4,
//! one quantum at a time, for the host process that started it.
//!
//! Copyright (C) 2026 Răzvan-Corneliu VILT. This program is free software; you can
//! redistribute it and/or modify it under the terms of the GNU General Public
//! License, version 2 only, as published by the Free Software Foundation
//! (see LICENSE). It loads Unicorn 2.1.4 built with
//! `tools/unicorn/speed.patch`.
//!
//! `sweepersim-unicorn-worker --shm NAME --session HEX [--wake pipe|address]
//! [--spin-us N] --unicorn-library FILE --shim-dir DIR`
//!
//! The worker never writes to stdout: with the `pipe` channel stdout carries
//! its wake-ups to the host. It ends when its stdin reaches end of file.

mod board;
mod engine;

use sweepersim_chip_allwinner_r16::{disk::Disk, CIRCUIT_POINTS};
use board::{Board, Boot, Decide};
use engine::Ram;
use sweepersim_worker_link::endpoint::{Decider, WorkerArgs};
use sweepersim_worker_link::layout::{Profile, PROFILE_ALLWINNER_R16};
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::{caps, op, status, BoardText, DrainReply, PointValue, QuantumRequest, Text, Value, NOTIFY_DECISION};
use sweepersim_worker_link::{Envelope, IpcError, Worker};
use std::path::PathBuf;
use std::process::ExitCode;

impl Decide for Decider<'_> {
    fn decide(&self, kind: u32) {
        Decider::decide(self, kind)
    }
}

struct Options {
    unicorn_lib: PathBuf,
    shim_dir: PathBuf,
    sid_file: Option<PathBuf>,
}

fn options(rest: &[String]) -> Result<Options, String> {
    let mut args = rest.iter();
    let (mut unicorn_lib, mut shim_dir, mut sid_file) = (None, None, None);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--unicorn-library" => unicorn_lib = args.next().map(PathBuf::from),
            "--shim-dir" => shim_dir = args.next().map(PathBuf::from),
            "--sid-file" => sid_file = args.next().map(PathBuf::from),
            _ => return Err(format!("unknown option {arg}")),
        }
    }
    Ok(Options {
        unicorn_lib: unicorn_lib.ok_or("--unicorn-library FILE required")?,
        shim_dir: shim_dir.ok_or("--shim-dir DIR required")?,
        sid_file,
    })
}

/// What the text of `INIT` says: what boots (`entry`, `kernel`, `budget`),
/// the flash image behind the eMMC, read and written in place, and the
/// circuits.
fn board_text(text: &str) -> Result<(Boot, Vec<Circuit>, Option<Disk>), String> {
    let (mut boot, mut circuits, mut flash) = (Boot::default(), Vec::new(), None);
    for line in text.lines().filter(|l| !l.is_empty()) {
        let (key, rest) = line.split_once(' ').unwrap_or((line, ""));
        let numbers = || -> Result<Vec<u64>, String> {
            let words = rest.split(' ').map(|w| w.strip_prefix("0x").map_or_else(|| w.parse(), |h| u64::from_str_radix(h, 16)));
            words.collect::<Result<_, _>>().map_err(|_| format!("unreadable line {line:?}"))
        };
        match key {
            "entry" => {
                let [pc, r1, r2, cpsr] = numbers()?[..] else { return Err(format!("{line:?}: expected PC R1 R2 CPSR")) };
                (boot.pc, boot.r1, boot.r2, boot.cpsr) = (pc as u32, r1 as u32, r2 as u32, cpsr as u32);
            }
            "kernel" => {
                let [offset, len] = numbers()?[..] else { return Err(format!("{line:?}: expected OFFSET LENGTH")) };
                (boot.kernel_offset, boot.kernel_len) = (offset, len);
            }
            "budget" => boot.slice_budget = numbers()?.first().copied().unwrap_or(0),
            "flash" => flash = Some(Disk::open(std::path::Path::new(rest), true)?),
            _ => circuits.push(line.parse()?),
        }
    }
    Ok((boot, circuits, flash))
}

/// The quantum thread runs at least at user-initiated quality of service
/// (it keeps a higher class it inherited: a process started from a terminal
/// begins at user-interactive), and the process holds the same activity the
/// app holds, so that a parent the system naps or hides does not drag the
/// emulated CPU down with it.
#[cfg(target_os = "macos")]
fn stay_awake() {
    use std::ffi::{c_char, c_void};
    #[link(name = "Foundation", kind = "framework")]
    unsafe extern "C" {
        fn pthread_set_qos_class_self_np(qos: u32, relative: i32) -> i32;
        fn qos_class_self() -> u32;
        fn objc_getClass(name: *const c_char) -> *mut c_void;
        fn sel_registerName(name: *const c_char) -> *mut c_void;
        fn objc_msgSend();
        fn objc_autoreleasePoolPush() -> *mut c_void;
        fn objc_autoreleasePoolPop(pool: *mut c_void);
    }
    const QOS_CLASS_USER_INITIATED: u32 = 0x19;
    // NSActivityUserInitiatedAllowingIdleSystemSleep | NSActivityLatencyCritical,
    // as gui/SwiftUI/session/NativeRuntime.swift asks for the app.
    const OPTIONS: u64 = (0x00FF_FFFF & !(1 << 20)) | 0xFF_0000_0000;
    unsafe {
        // QoS classes order by value: interactive 0x21 > initiated 0x19 > ...
        if qos_class_self() < QOS_CLASS_USER_INITIATED
            && pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0) != 0
        {
            eprintln!("sweepersim-unicorn-worker: cannot raise the thread's quality of service");
        }
        type Id = *mut c_void;
        let send0: unsafe extern "C" fn(Id, Id) -> Id = std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let send_text: unsafe extern "C" fn(Id, Id, *const c_char) -> Id =
            std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let begin: unsafe extern "C" fn(Id, Id, u64, Id) -> Id = std::mem::transmute(objc_msgSend as unsafe extern "C" fn());
        let pool = objc_autoreleasePoolPush();
        let info = send0(objc_getClass(c"NSProcessInfo".as_ptr()), sel_registerName(c"processInfo".as_ptr()));
        let reason = send_text(
            objc_getClass(c"NSString".as_ptr()),
            sel_registerName(c"stringWithUTF8String:".as_ptr()),
            c"Allwinner R16 emulation for the simulator".as_ptr(),
        );
        let activity = if info.is_null() || reason.is_null() {
            std::ptr::null_mut()
        } else {
            begin(info, sel_registerName(c"beginActivityWithOptions:reason:".as_ptr()), OPTIONS, reason)
        };
        if activity.is_null() {
            eprintln!("sweepersim-unicorn-worker: no process activity; App Nap may throttle the worker");
        } else {
            // Held for the life of the process.
            send0(activity, sel_registerName(c"retain".as_ptr()));
        }
        objc_autoreleasePoolPop(pool);
    }
}

#[cfg(not(target_os = "macos"))]
fn stay_awake() {}

/// Only the R16, and only with its own geometry: the engine maps guest RAM and
/// the MMIO window where the profile says, so a header with the right id but
/// another base or size must be refused before READY, not met at INIT.
fn accept_profile(profile: &Profile) -> Result<(), String> {
    let r16 = Profile::allwinner_r16();
    if profile.id != PROFILE_ALLWINNER_R16 {
        return Err("this worker emulates only the Allwinner R16 profile".into());
    }
    let geometry = |p: &Profile| (p.ram_base, p.ram_size, p.mmio_base, p.mmio_size);
    if geometry(profile) != geometry(&r16) {
        let (rb, rs, mb, ms) = geometry(profile);
        let (xrb, xrs, xmb, xms) = geometry(&r16);
        return Err(format!(
            "geometry RAM {rb:#x}+{rs:#x} MMIO {mb:#x}+{ms:#x}, but the R16 has RAM {xrb:#x}+{xrs:#x} MMIO {xmb:#x}+{xms:#x}"
        ));
    }
    Ok(())
}

fn main() -> ExitCode {
    let args = match WorkerArgs::parse(std::env::args().skip(1)) {
        Ok(args) => args,
        Err(e) => {
            eprintln!("sweepersim-unicorn-worker: {e}");
            return ExitCode::from(2);
        }
    };
    let opts = match options(&args.rest) {
        Ok(opts) => opts,
        Err(e) => {
            eprintln!("sweepersim-unicorn-worker: {e}");
            return ExitCode::from(2);
        }
    };
    // The host's death, or its close of our stdin, ends us even while the
    // main thread is inside the engine.
    if let Err(e) = sweepersim_worker_link::lifetime::exit_when_stdin_closes(args.wake) {
        eprintln!("sweepersim-unicorn-worker: no stdin watcher ({e}); the end of stdin is noticed between commands");
    }
    stay_awake();
    let mut worker = match Worker::attach(&args, caps::BOARD, accept_profile) {
        Ok(worker) => worker,
        Err(e) => {
            eprintln!("sweepersim-unicorn-worker: {e}");
            return ExitCode::from(2);
        }
    };
    match serve(&mut worker, &opts) {
        Ok(()) | Err(IpcError::HostGone) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("sweepersim-unicorn-worker: {e}");
            ExitCode::from(3)
        }
    }
}

/// Look a point up, put a value on it or read it.
fn point(board: &mut Board, opcode: u32, command: &Envelope) -> Result<PointValue, String> {
    let io = board.devices();
    if opcode == op::POINT {
        let name = command.get::<Text>().as_string();
        return Ok(PointValue::new(io.point(&name)?, &Value::Open));
    }
    let request: PointValue = command.get();
    if opcode == op::GET_POINT {
        return Ok(PointValue::new(request.point, &io.value(request.point)));
    }
    let value = request.value().ok_or("a value of an unknown kind")?;
    match &value {
        Value::Numbers(numbers) if request.point >= CIRCUIT_POINTS => io.set(request.point, numbers),
        _ => return Err(format!("point {:#x} does not take {value:?}", request.point)),
    }
    Ok(PointValue::new(request.point, &value))
}

fn serve(worker: &mut Worker, opts: &Options) -> Result<(), IpcError> {
    let profile = worker.profile();
    let (host, len) = worker.ram();
    let ram = Ram { host, base: profile.ram_base, size: len };
    let mmio = (profile.mmio_base, profile.mmio_size);
    let mut board: Option<Board> = None;
    loop {
        let command = *worker.next()?;
        let began = std::time::Instant::now();
        let opcode = command.opcode;
        if !matches!(opcode, op::INIT | op::SHUTDOWN) && command.generation != worker.generation() {
            worker.reply_text(
                status::STALE_GENERATION,
                &format!("generation {} is not the current {}", command.generation, worker.generation()),
            )?;
            continue;
        }
        match opcode {
            op::INIT => {
                if command.generation <= worker.generation() {
                    worker.reply_text(status::BAD_REQUEST, "INIT needs a newer generation")?;
                    continue;
                }
                worker.set_generation(command.generation);
                // The old engine closes before the new one maps the same RAM.
                drop(board.take());
                let text = command.get::<BoardText>().as_string();
                let opened = board_text(&text).and_then(|(boot, circuits, disk)| unsafe {
                    let (unicorn, shims, sid) = (&opts.unicorn_lib, &opts.shim_dir, opts.sid_file.as_deref());
                    Board::open(unicorn, shims, sid, disk, &circuits, ram, mmio, &boot)
                });
                match opened {
                    Ok(mut opened) => {
                        let status = opened.status();
                        board = Some(opened);
                        worker.reply(status::OK, &status)?;
                    }
                    Err(e) => worker.reply_text(status::ENGINE_ERROR, &e)?,
                }
            }
            op::RUN_QUANTUM => {
                let Some(board) = board.as_mut() else {
                    worker.reply_empty(status::NOT_INITIALIZED)?;
                    continue;
                };
                let request: QuantumRequest = command.get();
                let (mut tx, mut rx, decider) = worker.split();
                let notify = request.flags & NOTIFY_DECISION != 0;
                let decide = notify.then_some(&decider as &dyn Decide);
                match board.quantum(&request, &mut rx, &mut tx, decide) {
                    Ok(mut reply) => {
                        reply.worker_ns = began.elapsed().as_nanos() as u64;
                        worker.reply(status::OK, &reply)?
                    }
                    Err(e) => worker.reply_text(status::ENGINE_ERROR, &e)?,
                }
            }
            op::DELIVER => {
                let Some(board) = board.as_mut() else {
                    worker.reply_empty(status::NOT_INITIALIZED)?;
                    continue;
                };
                match board.deliver(&mut worker.rx()) {
                    Ok(()) => {
                        let status = board.status();
                        worker.reply(status::OK, &status)?;
                    }
                    Err(e) => worker.reply_text(status::BAD_REQUEST, &e)?,
                }
            }
            op::DRAIN => {
                let Some(board) = board.as_mut() else {
                    worker.reply_empty(status::NOT_INITIALIZED)?;
                    continue;
                };
                match board.flush(&mut worker.tx()) {
                    Ok(waiting) => worker.reply(status::OK, &DrainReply { waiting })?,
                    Err(e) => worker.reply_text(status::BAD_REQUEST, &e)?,
                }
            }
            op::READ_REGS => match board.as_ref().map(Board::regs) {
                None => worker.reply_empty(status::NOT_INITIALIZED)?,
                Some(Ok(regs)) => worker.reply(status::OK, &regs)?,
                Some(Err(e)) => worker.reply_text(status::ENGINE_ERROR, &e)?,
            },
            op::POINT | op::SET_POINT | op::GET_POINT => {
                let Some(board) = board.as_mut() else {
                    worker.reply_empty(status::NOT_INITIALIZED)?;
                    continue;
                };
                match point(board, opcode, &command) {
                    Ok(reply) => worker.reply(status::OK, &reply)?,
                    Err(e) => worker.reply_text(status::BAD_REQUEST, &e)?,
                }
            }
            op::SHUTDOWN => {
                drop(board.take());
                worker.reply_empty(status::OK)?;
                worker.mark_exited();
                return Ok(());
            }
            // Debug operations are reserved (design note, section 7); any
            // other opcode is unknown. Neither ends the worker.
            _ => worker.reply_empty(status::UNSUPPORTED)?,
        }
    }
}
