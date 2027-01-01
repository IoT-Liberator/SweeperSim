// SPDX-License-Identifier: MIT OR Apache-2.0
//! The RK3308 machine as the simulator drives it: its own process, a kernel, a
//! device tree and a flash file, pins, serial bytes and the parts' points.
//! Ignored by default: it creates a VM.

#![cfg(all(target_os = "macos", target_arch = "aarch64"))]

mod spawn;

use std::time::Duration;
use sweepersim_hypervisor_worker::fdt;
use sweepersim_worker_link::endpoint::{Host, SpawnOptions};
use sweepersim_worker_link::layout::Profile;
use sweepersim_worker_link::proto::{
    op, status, stop, BoardText, Payload, PointValue, QuantumReply, QuantumRequest, Text, Value,
};
use sweepersim_worker_link::ring::UART_TX;
use sweepersim_worker_link::Event;

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    ".globl _rk3308_serve_guest_start",
    "_rk3308_serve_guest_start:",
    include_str!("rk3308_serve_guest.S"),
    ".globl _rk3308_serve_guest_end",
    "_rk3308_serve_guest_end:",
);

unsafe extern "C" {
    static rk3308_serve_guest_start: u8;
    static rk3308_serve_guest_end: u8;
}

fn guest() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(rk3308_serve_guest_start);
        let end = std::ptr::addr_of!(rk3308_serve_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

/// One millisecond of protocol time.
const MS: u64 = 24_000;
const RAM: u64 = 16 << 20;
const UART2: u8 = 2;

struct Files(std::path::PathBuf);

impl Files {
    fn new() -> Self {
        let dir = std::env::temp_dir().join(format!("rk3308-serve-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("Image"), guest()).unwrap();
        std::fs::write(dir.join("tree.dtb"), fdt::build(RAM, 1, "", None)).unwrap();
        Self(dir)
    }

    fn board(&self, parts: &str) -> String {
        let dir = self.0.display();
        format!("kernel {dir}/Image\ntree {dir}/tree.dtb\ncpus 2\n{parts}")
    }
}

impl Drop for Files {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

const PARTS: &str = "\
floor reflective SARADC_IN3 emitter=GPIO2_B4 dark=0.2
scanner camsense_x2 UART1 supply=GPIO1_A2
";

fn init(host: &mut Host, generation: u32, board: &str) -> (u32, String) {
    host.set_generation(generation);
    let mut request = BoardText::default();
    request.set(board);
    let reply = host.call(op::INIT, &request).unwrap();
    (reply.status, reply.text())
}

fn point(host: &mut Host, name: &str) -> u32 {
    let mut text = Text::zeroed();
    text.set(name);
    let reply = host.call(op::POINT, &text).unwrap();
    assert_eq!(reply.status, status::OK, "{name}: {}", reply.text());
    reply.get::<PointValue>().point
}

fn set(host: &mut Host, name: &str, value: Value) {
    let at = point(host, name);
    let reply = host
        .call(op::SET_POINT, &PointValue::new(at, &value))
        .unwrap();
    assert_eq!(reply.status, status::OK, "{name}: {}", reply.text());
}

fn get(host: &mut Host, name: &str) -> Value {
    let at = point(host, name);
    let reply = host
        .call(op::GET_POINT, &PointValue::new(at, &Value::Open))
        .unwrap();
    assert_eq!(reply.status, status::OK, "{name}: {}", reply.text());
    reply.get::<PointValue>().value().unwrap()
}

/// Run in slices until `bytes` have left UART2 or the guest ends.
fn until(host: &mut Host, out: &mut Vec<u8>, bytes: usize) -> u32 {
    for _ in 0..2000 {
        let request = QuantumRequest {
            step: MS,
            ..Default::default()
        };
        let reply = host.call(op::RUN_QUANTUM, &request).unwrap();
        assert_eq!(reply.status, status::OK, "{}", reply.text());
        let reply: QuantumReply = reply.get();
        assert_eq!(reply.fault(), None);
        let mut events: Vec<Event> = Vec::new();
        host.collect_tx(reply.status.tx_overflow, |e| events.push(e))
            .unwrap();
        out.extend(
            events
                .iter()
                .filter(|e| e.kind == UART_TX && e.port == UART2)
                .map(|e| e.value as u8),
        );
        if out.len() >= bytes || reply.stop == stop::REQUESTED {
            return reply.stop;
        }
    }
    panic!("only {out:?} of {bytes} bytes");
}

#[test]
#[ignore = "creates a VM"]
fn a_host_boots_the_board_and_reaches_its_pins_serial_ports_and_parts() {
    let files = Files::new();
    let program = spawn::worker();
    let mut options = SpawnOptions::new(program.path.clone(), Profile::rk3308(RAM));
    options.ready_timeout = Duration::from_secs(60);
    let mut host = Host::spawn(&options).unwrap();

    let (refused, why) = init(&mut host, 1, &files.board("x flux_capacitor UART1\n"));
    assert_eq!(refused, status::ENGINE_ERROR);
    assert!(why.contains("flux_capacitor"), "{why}");
    let (ok, why) = init(&mut host, 2, &files.board(PARTS));
    assert_eq!(ok, status::OK, "{why}");

    let mut text = Text::zeroed();
    text.set("GPIO9_A0");
    let reply = host.call(op::POINT, &text).unwrap();
    assert_eq!(reply.status, status::BAD_REQUEST);

    let mut out = Vec::new();
    until(&mut host, &mut out, 2);
    assert_eq!(out, [b'>', 0x20]);
    assert_eq!(get(&mut host, "UART2"), Value::Level(false), "it polls");
    assert_eq!(get(&mut host, "GPIO0_A5"), Value::Open);
    assert_eq!(get(&mut host, "PWM5"), Value::Open);
    set(&mut host, "SARADC_IN0", Value::Share(0.5));
    set(&mut host, "floor.reflection", Value::Numbers(vec![1.4]));
    set(&mut host, "GPIO0_A2", Value::Level(true));
    set(
        &mut host,
        "scanner.ranges",
        Value::Numbers(vec![1000.0; 400]),
    );
    host.rx().push(Event::uart_rx(UART2, b'g')).unwrap();
    // The host's two voltages, the pad, and the scanner's packet head.
    until(&mut host, &mut out, 7);
    // Half of full scale; the floor sensor's emitter is dark: 0.2 V of 1.8.
    assert_eq!(out[2..], [128, 28, 1, 0x55, 0xaa]);
    assert_eq!(get(&mut host, "GPIO0_A5"), Value::Level(true));
    assert_eq!(get(&mut host, "PWM5"), Value::Share(0.25));
    assert_eq!(get(&mut host, "GPIO1_A2"), Value::Level(true));

    host.rx().push(Event::uart_rx(UART2, b'k')).unwrap();
    assert_eq!(until(&mut host, &mut out, usize::MAX), stop::REQUESTED);
    assert_eq!(out.last(), Some(&b'k'));

    host.send_empty(op::SHUTDOWN).unwrap();
    host.wait_reply().unwrap();
}
