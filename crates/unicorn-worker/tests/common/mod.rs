// SPDX-License-Identifier: GPL-2.0-only
//! The real worker with real Unicorn: what its tests share. Each test file
//! uses a part of it.
#![allow(dead_code)]

use std::path::PathBuf;
use sweepersim_worker_link::endpoint::SpawnOptions;
use sweepersim_worker_link::proto::{
    op, status, BoardStatus, BoardText, DrainReply, QuantumReply, QuantumRequest,
};
use sweepersim_worker_link::{Event, Host, Profile};

pub const RAM: u32 = 0x4000_0000;

pub fn unicorn_dir() -> PathBuf {
    PathBuf::from(
        std::env::var_os("SWEEPERSIM_UNICORN_DIR")
            .expect("set SWEEPERSIM_UNICORN_DIR to the patched Unicorn and shims"),
    )
}

pub fn spawn(capacity: u32) -> Host {
    let dir = unicorn_dir();
    let mut opts = SpawnOptions::new(
        env!("CARGO_BIN_EXE_sweepersim-unicorn-worker").into(),
        Profile::allwinner_r16(),
    );
    opts.required_caps = sweepersim_worker_link::proto::caps::BOARD;
    opts.tx_capacity = capacity;
    opts.rx_capacity = capacity;
    opts.args = vec![
        "--unicorn-library".into(),
        dir.join(if cfg!(windows) {
            "unicorn.dll"
        } else {
            "libunicorn.2.dylib"
        })
        .into(),
        "--shim-dir".into(),
        dir.into(),
    ];
    Host::spawn(&opts).expect("worker starts")
}

pub fn load(host: &mut Host, words: &[u32]) {
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    host.ram_mut()[..bytes.len()].copy_from_slice(&bytes);
}

pub fn init(host: &mut Host, generation: u32) -> BoardStatus {
    init_with_budget(host, generation, 0)
}

pub fn init_with_budget(host: &mut Host, generation: u32, slice_budget: u64) -> BoardStatus {
    init_with_board(host, generation, slice_budget, "")
}

pub fn init_with_board(
    host: &mut Host,
    generation: u32,
    slice_budget: u64,
    board: &str,
) -> BoardStatus {
    host.set_generation(generation);
    let budget = format!("budget {slice_budget}\n");
    let reply = host
        .call(op::INIT, &board_text(0, &format!("{budget}{board}")))
        .unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    reply.get()
}

/// Enter at the start of RAM in supervisor mode with `r2`, then `rest`.
pub fn board_text(r2: u32, rest: &str) -> BoardText {
    let mut text = BoardText::default();
    assert!(text.set(&format!("entry {RAM:#x} 0 {r2:#x} 0x1d3\n{rest}")));
    text
}

/// One quantum, then everything the guest sent, draining the worker's
/// overflow as the host does.
pub fn quantum(host: &mut Host) -> (QuantumReply, Vec<Event>, usize) {
    let request = QuantumRequest {
        step: 12_000,
        wake_limit: u64::MAX,
        ..QuantumRequest::default()
    };
    let reply = host.call(op::RUN_QUANTUM, &request).unwrap();
    assert_eq!(reply.status, status::OK, "{}", reply.text());
    let reply: QuantumReply = reply.get();
    let (mut sent, mut drains) = (Vec::new(), 0);
    let mut waiting = reply.status.tx_overflow;
    loop {
        host.tx().drain(|event| sent.push(event)).unwrap();
        if waiting == 0 {
            break;
        }
        drains += 1;
        waiting = host
            .call_empty(op::DRAIN)
            .unwrap()
            .get::<DrainReply>()
            .waiting;
    }
    (reply, sent, drains)
}

pub const fn movw(rd: u32, value: u32) -> u32 {
    0xe300_0000 | (value & 0xf000) << 4 | rd << 12 | value & 0xfff
}
pub const fn movt(rd: u32, value: u32) -> u32 {
    0xe340_0000 | (value & 0xf000) << 4 | rd << 12 | value & 0xfff
}
