// SPDX-License-Identifier: MIT OR Apache-2.0
//! Pin changes whose moments the host knows, as a program sees them: a bare
//! guest (`rk3308_edges_guest.S`) stamps each with its own counter.
//! Ignored by default: it creates a VM.

#![cfg(all(target_os = "macos", target_arch = "aarch64"))]

mod spawn;

use std::time::Duration;
use sweepersim_hypervisor_worker::fdt;
use sweepersim_worker_link::endpoint::{Host, SpawnOptions};
use sweepersim_worker_link::layout::Profile;
use sweepersim_worker_link::proto::{
    op, status, BoardText, PointValue, QuantumReply, QuantumRequest, ShortValue, Value,
};
use sweepersim_worker_link::ring::UART_TX;
use sweepersim_worker_link::Event;

std::arch::global_asm!(
    ".text",
    ".p2align 11",
    ".globl _rk3308_edges_guest_start",
    "_rk3308_edges_guest_start:",
    include_str!("rk3308_edges_guest.S"),
    ".globl _rk3308_edges_guest_end",
    "_rk3308_edges_guest_end:",
);

unsafe extern "C" {
    static rk3308_edges_guest_start: u8;
    static rk3308_edges_guest_end: u8;
}

fn guest() -> &'static [u8] {
    // SAFETY: two labels around one block of the text section.
    unsafe {
        let start = std::ptr::addr_of!(rk3308_edges_guest_start);
        let end = std::ptr::addr_of!(rk3308_edges_guest_end);
        std::slice::from_raw_parts(start, end as usize - start as usize)
    }
}

/// A tick of the protocol is one of the guest's counter on this host.
const MS: u64 = 24_000;
const RAM: u64 = 16 << 20;
/// `GPIO0_A2` and `GPIO0_A3`.
const PADS: [u32; 2] = [2, 3];

/// What the board does: at a tick, a pad goes to a level.
fn edges(from: u64) -> Vec<(u64, usize, bool)> {
    let mut list = Vec::new();
    let mut at = from + MS;
    for n in 0..200u64 {
        // From 10 us apart to 1 ms, and every fifth time both pads at once.
        at += 240 + n * 7919 % MS;
        let pad = (n % 3 % 2) as usize;
        let high = n % 4 < 2;
        list.push((at, pad, high));
        if n % 5 == 4 {
            list.push((at, 1 - pad, !high));
        }
    }
    list
}

/// What a program that looks all the time sees of `edges`, from both pads low:
/// the changes of one moment are one.
fn seen(edges: &[(u64, usize, bool)]) -> Vec<(u64, u8)> {
    let mut levels = 0u8;
    let mut list = Vec::new();
    for moment in edges.chunk_by(|a, b| a.0 == b.0) {
        let before = levels;
        for &(_, pad, high) in moment {
            levels = levels & !(4 << pad) | u8::from(high) << (2 + pad);
        }
        if levels != before {
            list.push((moment[0].0, levels));
        }
    }
    list
}

struct Run {
    host: Host,
    /// The guest's counter after the latest quantum.
    now: u64,
    out: Vec<u8>,
}

impl Run {
    fn quantum(&mut self, to: u64, sets: &[(u32, bool)]) {
        let mut request = QuantumRequest {
            step: to - self.now,
            ..Default::default()
        };
        request.set_count = sets.len() as u32;
        for (slot, &(point, high)) in request.sets.iter_mut().zip(sets) {
            *slot = ShortValue::new(point, &Value::Level(high));
        }
        let reply = self.host.call(op::RUN_QUANTUM, &request).unwrap();
        assert_eq!(reply.status, status::OK, "{}", reply.text());
        let reply: QuantumReply = reply.get();
        assert_eq!(reply.fault(), None);
        self.now = reply.status.ticks;
        let out = &mut self.out;
        self.host
            .collect_tx(reply.status.tx_overflow, |e| {
                if e.kind == UART_TX {
                    out.push(e.value as u8);
                }
            })
            .unwrap();
    }

    /// The changes the guest reported, with its counter's value at each.
    fn reports(&self) -> Vec<(u8, u64)> {
        self.out[1..]
            .chunks_exact(9)
            .map(|r| (r[0], u64::from_le_bytes(r[1..].try_into().unwrap())))
            .collect()
    }
}

/// A guest that runs and waits for its pads, both low.
fn boot(program: &spawn::Program, dir: &std::path::Path) -> Run {
    let mut options = SpawnOptions::new(program.path.clone(), Profile::rk3308(RAM));
    options.ready_timeout = Duration::from_secs(60);
    let mut host = Host::spawn(&options).unwrap();
    host.set_generation(1);
    let mut board = BoardText::default();
    let dir = dir.display();
    board.set(&format!(
        "kernel {dir}/Image\ntree {dir}/tree.dtb\ncpus 1\n"
    ));
    let reply = host.call(op::INIT, &board).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    for pad in PADS {
        let reply = host
            .call(op::SET_POINT, &PointValue::new(pad, &Value::Level(false)))
            .unwrap();
        assert_eq!(reply.status, status::OK, "{}", reply.text());
    }
    let mut run = Run {
        host,
        now: 0,
        out: Vec::new(),
    };
    run.quantum(MS, &[]);
    assert_eq!(run.out, b">");
    run
}

/// Each report at or after its moment, and no later than a host's wake.
fn check(what: &str, reports: &[(u8, u64)], expected: &[(u64, u8)]) {
    let levels: Vec<u8> = reports.iter().map(|r| r.0).collect();
    let wanted: Vec<u8> = expected.iter().map(|e| e.1).collect();
    assert_eq!(levels, wanted, "{what}");
    let mut late: Vec<u64> = reports
        .iter()
        .zip(expected)
        .map(|(&(_, stamp), &(at, _))| {
            assert!(stamp >= at, "{what}: {stamp} before {at}");
            stamp - at
        })
        .collect();
    late.sort_unstable();
    let (median, last) = (late[late.len() / 2], late[late.len() - 1]);
    println!(
        "{what}: {} changes, late in ticks: median {median}, most {last}",
        late.len()
    );
    assert!(median < MS / 20, "{what}: median {median}");
}

#[test]
#[ignore = "creates a VM"]
fn a_change_handed_over_ahead_is_seen_at_its_moment() {
    let dir = std::env::temp_dir().join(format!("rk3308-edges-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("Image"), guest()).unwrap();
    std::fs::write(dir.join("tree.dtb"), fdt::build(RAM, 1, "", None)).unwrap();
    let program = spawn::worker();

    // A quantum that ends at each moment, the change set with the next one.
    let mut stepped = boot(&program, &dir);
    let list = edges(stepped.now);
    let end = list.last().unwrap().0 + MS;
    let mut set: Vec<(u32, bool)> = Vec::new();
    let mut n = 0;
    while n < list.len() {
        let at = list[n].0;
        stepped.quantum(at, &set);
        set = list[n..]
            .iter()
            .take_while(|e| e.0 == at)
            .map(|&(_, pad, high)| (PADS[pad], high))
            .collect();
        n += set.len();
    }
    stepped.quantum(stepped.now + 1, &set);
    stepped.quantum(end, &[]);
    check("stepped", &stepped.reports(), &seen(&list));

    // All handed over at once, in one quantum.
    let mut ahead = boot(&program, &dir);
    let list = edges(ahead.now);
    for &(at, pad, high) in &list {
        let event = Event::pin(at, PADS[pad], &Value::Level(high));
        ahead.host.rx().push(event).unwrap();
    }
    ahead.quantum(list.last().unwrap().0 + MS, &[]);
    check("ahead", &ahead.reports(), &seen(&list));
    let _ = std::fs::remove_dir_all(&dir);
}
