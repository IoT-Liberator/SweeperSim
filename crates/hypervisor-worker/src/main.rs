// SPDX-License-Identifier: Apache-2.0
//! sweepersim-hypervisor-worker: an ARM64 guest on the host's hypervisor.
//!
//! `sweepersim-hypervisor-worker boot --kernel Image [--init FILE | --initrd FILE] [--ram-mib N]
//!  [--bootargs TEXT] [--seconds N] [--cpu auto|virtualize|emulate]`
//! runs a Linux guest, its console on stdout and stdin, in guest time.
//!
//! `sweepersim-hypervisor-worker --shm NAME --session HEX ...` serves the simulator.

use std::process::ExitCode;
use sweepersim_error::Error;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let run = match args.first().map(String::as_str) {
        Some("boot") => boot(&args[1..]),
        Some("--shm") => serve(args),
        _ => Err(Error::refused(
            "usage: sweepersim-hypervisor-worker boot --kernel Image [--init FILE] | sweepersim-hypervisor-worker --shm NAME ...",
        )),
    };
    match run {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("sweepersim-hypervisor-worker: {e}");
            ExitCode::from(2)
        }
    }
}

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
fn serve(args: Vec<String>) -> Result<(), Error> {
    use sweepersim_worker_link::endpoint::WorkerArgs;
    use sweepersim_worker_link::IpcError;
    let args = WorkerArgs::parse(args.into_iter())
        .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
    if let Err(e) = sweepersim_worker_link::lifetime::exit_when_stdin_closes(args.wake) {
        eprintln!("sweepersim-hypervisor-worker: no stdin watcher ({e})");
    }
    match sweepersim_hypervisor_worker::serve::serve(&args) {
        Ok(()) | Err(IpcError::HostGone) => Ok(()),
        Err(e) => Err(e.into()),
    }
}

#[cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]
fn boot(args: &[String]) -> Result<(), Error> {
    use std::io::{Read, Write};
    use sweepersim_cpu::{select, Choice, Guest, Selected};
    use sweepersim_error::Context;
    use sweepersim_hypervisor_worker::machine::{Machine, Stop};
    use sweepersim_hypervisor_worker::{linux, Native};

    let (mut kernel, mut initrd, mut init) = (None, None, None);
    let (mut ram_mib, mut seconds, mut choice) = (256usize, u64::MAX, Choice::Auto);
    let mut bootargs = String::from("console=ttyAMA0 rdinit=/init");
    let mut rest = args.iter();
    while let Some(arg) = rest.next() {
        let mut value = || {
            rest.next()
                .ok_or_else(|| Error::refused(format!("{arg} needs a value")))
        };
        let read = |path: &String| std::fs::read(path).context(path);
        match arg.as_str() {
            "--kernel" => kernel = Some(read(value()?)?),
            "--initrd" => initrd = Some(read(value()?)?),
            "--init" => init = Some(read(value()?)?),
            "--ram-mib" => ram_mib = value()?.parse().context("--ram-mib")?,
            "--seconds" => seconds = value()?.parse().context("--seconds")?,
            "--bootargs" => bootargs = value()?.clone(),
            "--cpu" => choice = value()?.parse()?,
            _ => return Err(Error::refused(format!("unknown option {arg}"))),
        }
    }
    match select(choice, Guest::Aarch64, sweepersim_hypervisor_worker::host())? {
        Selected::Emulation => {
            return Err(Error::fault(
                "sweepersim-hypervisor-worker does not emulate",
            ))
        }
        Selected::Hvf | Selected::Kvm => {}
    }
    let kernel = kernel.ok_or_else(|| Error::fault("--kernel Image required"))?;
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
            .map_err(|e| Error::fault(e.to_string()).caused_by(e))?;
        if matches!(stop, Stop::PowerOff | Stop::Reset) || machine.now() >= end {
            eprintln!(
                "sweepersim-hypervisor-worker: {stop:?} at {:.3} s of guest time",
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
fn serve(args: Vec<String>) -> Result<(), Error> {
    boot(&args)
}

#[cfg(not(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
)))]
fn boot(_: &[String]) -> Result<(), Error> {
    use sweepersim_cpu::{select, Choice, Guest};
    Err(select(
        Choice::Virtualize,
        Guest::Aarch64,
        sweepersim_hypervisor_worker::host(),
    )
    .err()
    .unwrap_or_else(|| Error::unsupported("")))
}
