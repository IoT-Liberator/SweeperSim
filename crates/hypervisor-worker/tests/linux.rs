// SPDX-License-Identifier: MIT OR Apache-2.0
//! An AArch64 Linux guest with `examples/linux-k10plus/init` as PID 1. Ignored:
//! it creates a VM and needs two files of yours.
//!
//! `VIRT_LINUX_IMAGE` is an uncompressed kernel `Image`, `VIRT_LINUX_INIT` the
//! program `examples/linux-k10plus/build-init.sh` prints.

#![cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]

use std::time::{Duration, Instant};
use sweepersim_hypervisor_worker::linux;
use sweepersim_hypervisor_worker::machine::{Machine, Stop};
use sweepersim_hypervisor_worker::Native;

fn file(variable: &str) -> Vec<u8> {
    let path = std::env::var(variable).unwrap_or_else(|_| panic!("set {variable}"));
    std::fs::read(&path).unwrap_or_else(|e| panic!("{path}: {e}"))
}

struct Run {
    machine: Machine<Native>,
    console: String,
    began: Instant,
}

impl Run {
    fn boot(cpus: usize) -> Self {
        let init = file("VIRT_LINUX_INIT");
        let mut machine = Machine::new(
            Native::new().expect("a VM (run through sign-run.sh)"),
            256 << 20,
        )
        .unwrap();
        machine.set_cpus(cpus).unwrap();
        linux::load(
            &mut machine,
            &file("VIRT_LINUX_IMAGE"),
            Some(&linux::initramfs(&init, &[])),
            "console=ttyAMA0 rdinit=/init",
        )
        .unwrap();
        Self {
            machine,
            console: String::new(),
            began: Instant::now(),
        }
    }

    fn seconds(&self) -> f64 {
        self.machine.now() as f64 / self.machine.hz() as f64
    }

    fn slice(&mut self) -> Stop {
        let stop = self
            .machine
            .run_for(self.machine.hz() / 100)
            .unwrap_or_else(|e| panic!("{e}\n{}", self.console));
        let bytes: Vec<u8> = self.machine.uart.tx.drain(..).map(|(_, b)| b).collect();
        self.console.push_str(&String::from_utf8_lossy(&bytes));
        stop
    }

    /// Run until the console shows `text` after `from`; the rest of its line.
    fn until(&mut self, from: usize, text: &str) -> String {
        loop {
            if let Some(at) = self.console[from..].find(text) {
                let rest = &self.console[from + at + text.len()..];
                if let Some(end) = rest.find('\n') {
                    return rest[..end].trim().to_owned();
                }
            }
            let stop = self.slice();
            assert!(
                matches!(stop, Stop::Deadline | Stop::Idle)
                    && self.seconds() < 120.0
                    && self.began.elapsed().as_secs() < 600,
                "no {text:?} ({stop:?}, guest {:.1} s):\n{}",
                self.seconds(),
                self.console
            );
        }
    }

    fn command(&mut self, line: &str, answer: &str) -> String {
        let from = self.console.len();
        self.machine.uart.rx.extend(line.bytes().chain(*b"\n"));
        self.until(from, answer)
    }
}

#[test]
#[ignore = "creates a VM and needs VIRT_LINUX_IMAGE and VIRT_LINUX_INIT"]
fn linux_boots_answers_sleeps_in_guest_time_and_powers_off() {
    boot_to_power_off(1);
}

#[test]
#[ignore = "creates a VM and needs VIRT_LINUX_IMAGE and VIRT_LINUX_INIT"]
fn linux_on_four_cpus_does_the_same() {
    let console = boot_to_power_off(4);
    assert!(console.contains("Brought up 1 node, 4 CPUs"), "{console}");
}

fn boot_to_power_off(cpus: usize) -> String {
    let mut run = Run::boot(cpus);
    let ready = run.until(0, "init: ready, ");
    println!(
        "ready: {ready}; guest {:.3} s, host {:.3} s",
        run.seconds(),
        run.began.elapsed().as_secs_f64()
    );

    let parse = |text: &str| text.parse::<f64>().unwrap_or_else(|_| panic!("{text:?}"));
    let before = parse(&run.command("uptime", "init: uptime "));
    std::thread::sleep(Duration::from_millis(1500));
    let after = parse(&run.command("uptime", "init: uptime "));
    println!("uptime across a 1.5 s pause: {before} -> {after}");
    assert!(after - before < 0.5, "the pause leaked into the guest");

    let (guest, host) = (run.seconds(), Instant::now());
    let slept = run.command("sleep 5", "init: slept from ");
    let (guest, host) = (run.seconds() - guest, host.elapsed().as_secs_f64());
    println!("sleep 5: {slept}; {guest:.3} s of guest time in {host:.3} s of host time");
    assert!((5.0..6.0).contains(&guest), "{guest}");

    run.machine.uart.rx.extend(*b"poweroff\n");
    loop {
        match run.slice() {
            Stop::PowerOff => break,
            _ => assert!(run.seconds() < 120.0, "no power off:\n{}", run.console),
        }
    }
    println!("powered off; {:?}", run.machine.stats);
    println!("trapped system registers {}", {
        #[cfg(target_os = "macos")]
        {
            run.machine.cpu.trapped_sys
        }
        #[cfg(target_os = "linux")]
        {
            0
        }
    });
    if let Ok(path) = std::env::var("VIRT_LINUX_CONSOLE") {
        std::fs::write(path, &run.console).unwrap();
    }
    run.console
}
