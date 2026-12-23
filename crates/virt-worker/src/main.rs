// SPDX-License-Identifier: Apache-2.0
//! virt-worker: an ARM64 guest on the host's hypervisor.
//!
//! `virt-worker boot --kernel Image [--init FILE | --initrd FILE] [--ram-mib N]
//!  [--bootargs TEXT] [--seconds N] [--cpu auto|virtualize|emulate]`
//! runs a Linux guest, its console on stdout and stdin, in guest time.
//!
//! `virt-worker --shm NAME --session HEX ...` serves the simulator.

use std::process::ExitCode;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let run = match args.first().map(String::as_str) {
        Some("boot") => boot(&args[1..]),
        Some("--shm") => serve(args),
        _ => Err(
            "usage: virt-worker boot --kernel Image [--init FILE] | virt-worker --shm NAME ..."
                .into(),
        ),
    };
    match run {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("virt-worker: {e}");
            ExitCode::from(2)
        }
    }
}

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
fn serve(args: Vec<String>) -> Result<(), String> {
    use sim_ipc_proto::endpoint::WorkerArgs;
    use sim_ipc_proto::IpcError;
    let args = WorkerArgs::parse(args.into_iter()).map_err(|e| e.to_string())?;
    if let Err(e) = sim_ipc_proto::lifetime::exit_when_stdin_closes(args.wake) {
        eprintln!("virt-worker: no stdin watcher ({e})");
    }
    match virt_worker::serve::serve(&args) {
        Ok(()) | Err(IpcError::HostGone) => Ok(()),
        Err(e) => Err(e.to_string()),
    }
}

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
fn boot(args: &[String]) -> Result<(), String> {
    use cpu_backend::{select, Choice, Guest, Selected};
    use std::io::{Read, Write};
    use virt_worker::machine::{Machine, Stop};
    use virt_worker::{linux, Native};

    let (mut kernel, mut initrd, mut init) = (None, None, None);
    let (mut ram_mib, mut seconds, mut choice) = (256usize, u64::MAX, Choice::Auto);
    let mut bootargs = String::from("console=ttyAMA0 rdinit=/init");
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        let mut value = || rest.next().ok_or(format!("{arg} needs a value"));
        let read = |path: &String| std::fs::read(path).map_err(|e| format!("{path}: {e}"));
        match arg.as_str() {
            "--kernel" => kernel = Some(read(value()?)?),
            "--initrd" => initrd = Some(read(value()?)?),
            "--init" => init = Some(read(value()?)?),
            "--ram-mib" => ram_mib = value()?.parse().map_err(|e| format!("--ram-mib: {e}"))?,
            "--seconds" => seconds = value()?.parse().map_err(|e| format!("--seconds: {e}"))?,
            "--bootargs" => bootargs = value()?.clone(),
            "--cpu" => choice = value()?.parse()?,
            _ => return Err(format!("unknown option {arg}")),
        }
    }
    match select(choice, Guest::Aarch64, virt_worker::host())? {
        Selected::Emulation => return Err("virt-worker does not emulate".into()),
        Selected::Hvf | Selected::Kvm => {}
    }
    let kernel = kernel.ok_or("--kernel Image required")?;
    let initrd = initrd.or_else(|| init.map(|init: Vec<u8>| linux::initramfs(&init, &[])));
    let mut machine = Machine::new(Native::new()?, ram_mib << 20)?;
    linux::load(&mut machine, &kernel, initrd.as_deref(), &bootargs)?;

    let (send, input) = std::sync::mpsc::channel::<u8>();
    std::thread::spawn(move || {
        for byte in std::io::stdin().lock().bytes() {
            if byte.map_or(true, |b| send.send(b).is_err()) {
                break;
            }
        }
    });
    let slice = machine.hz() / 100;
    let end = seconds.saturating_mul(machine.hz());
    let mut out = std::io::stdout().lock();
    loop {
        if machine.uart.listening() {
            machine.uart.rx.extend(input.try_iter());
        }
        let stop = machine.run_for(slice)?;
        let bytes: Vec<u8> = machine.uart.tx.drain(..).map(|(_, b)| b).collect();
        out.write_all(&bytes)
            .and_then(|()| out.flush())
            .map_err(|e| e.to_string())?;
        if matches!(stop, Stop::PowerOff | Stop::Reset) || machine.now() >= end {
            eprintln!(
                "virt-worker: {stop:?} at {:.3} s of guest time",
                machine.now() as f64 / machine.hz() as f64
            );
            return Ok(());
        }
        // An idle guest's time jumps: keep it at most real time here, where
        // a person types into it.
        if stop == Stop::Idle {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }
}

#[cfg(not(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
)))]
fn serve(args: Vec<String>) -> Result<(), String> {
    boot(&args)
}

#[cfg(not(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
)))]
fn boot(_: &[String]) -> Result<(), String> {
    use cpu_backend::{select, Choice, Guest};
    Err(
        select(Choice::Virtualize, Guest::Aarch64, virt_worker::host())
            .err()
            .unwrap_or_default(),
    )
}
