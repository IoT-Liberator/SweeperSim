// SPDX-License-Identifier: Apache-2.0
//! `sweepersim-hypervisor-worker` as the simulator drives a worker: its own process, RAM in
//! shared memory, quanta, UART events. Ignored by default: it creates a VM.

#![cfg(any(
    all(target_os = "macos", target_arch = "aarch64"),
    all(target_os = "linux", target_arch = "aarch64")
))]

mod common;

use std::path::PathBuf;
use std::time::Duration;
use sweepersim_worker_link::endpoint::{Host, SpawnOptions};
use sweepersim_worker_link::layout::Profile;
use sweepersim_worker_link::proto::{op, status, stop, InitRequest, QuantumReply, QuantumRequest};
use sweepersim_worker_link::ring::{GUEST_POWER, UART_TX};
use sweepersim_worker_link::Event;

/// The worker, signed with the entitlement where the host asks for one.
fn program() -> PathBuf {
    let built = PathBuf::from(env!("CARGO_BIN_EXE_sweepersim-hypervisor-worker"));
    if !cfg!(target_os = "macos") {
        return built;
    }
    let signed = built.with_file_name(format!(
        "sweepersim-hypervisor-worker-signed-{}",
        std::process::id()
    ));
    std::fs::copy(&built, &signed).unwrap();
    let entitlements = concat!(env!("CARGO_MANIFEST_DIR"), "/entitlements.plist");
    let ran = std::process::Command::new("codesign")
        .args(["--force", "--sign", "-", "--entitlements", entitlements])
        .arg(&signed)
        .status()
        .unwrap();
    assert!(ran.success());
    signed
}

/// One millisecond of protocol time.
const MS: u64 = 24_000;

fn quantum(host: &mut Host, step: u64, events: &mut Vec<Event>) -> QuantumReply {
    let request = QuantumRequest {
        step,
        ..Default::default()
    };
    let reply = host.call(op::RUN_QUANTUM, &request).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    let reply: QuantumReply = reply.get();
    host.collect_tx(reply.status.tx_overflow, |e| events.push(e))
        .unwrap();
    assert_eq!(reply.fault(), None);
    reply
}

#[test]
#[ignore = "creates a VM"]
fn quanta_uart_pause_and_power_off() {
    let program = program();
    let mut options = SpawnOptions::new(program.clone(), Profile::a64_virt(4 << 20));
    options.ready_timeout = Duration::from_secs(60);
    let mut host = Host::spawn(&options).unwrap();
    let image = common::image();
    host.ram_mut()[..image.len()].copy_from_slice(image);
    // Mode 5 in X0: echo.
    let init = InitRequest {
        pc: 0x4000_0000,
        r2: 5,
        ..Default::default()
    };
    host.set_generation(1);
    let reply = host.call(op::INIT, &init).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());

    let mut events = Vec::new();
    let first = quantum(&mut host, 2 * MS, &mut events);
    assert_eq!(first.stop, stop::BUDGET);
    assert!(
        first.status.ticks >= 2 * MS && first.status.ticks < 40 * MS,
        "{}",
        first.status.ticks
    );

    // Nothing asked, nothing runs.
    std::thread::sleep(Duration::from_millis(300));
    let second = quantum(&mut host, MS, &mut events);
    let grew = second.status.ticks - first.status.ticks;
    assert!(
        grew >= MS && grew < 40 * MS,
        "guest time across a 300 ms pause: {grew} ticks"
    );

    for byte in *b"ok\nq" {
        host.rx().push(Event::uart_rx(0, byte)).unwrap();
    }
    let last = quantum(&mut host, 20 * MS, &mut events);
    assert_eq!(last.stop, stop::REQUESTED);
    let text: Vec<u8> = events
        .iter()
        .filter(|e| e.kind == UART_TX)
        .map(|e| e.value as u8)
        .collect();
    assert_eq!(String::from_utf8_lossy(&text), "ready\nok\n");
    assert_eq!(events.iter().filter(|e| e.kind == GUEST_POWER).count(), 1);

    host.send_empty(op::SHUTDOWN).unwrap();
    host.wait_reply().unwrap();
    drop(host);
    if program
        .file_name()
        .is_some_and(|n| n.to_string_lossy().contains("signed"))
    {
        let _ = std::fs::remove_file(program);
    }
}
