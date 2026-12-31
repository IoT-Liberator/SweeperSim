// SPDX-License-Identifier: MIT OR Apache-2.0
//! A worker with no emulator, for the two-process tests of this crate.
//!
//! `ipc-test-worker --shm NAME --session HEX --wake KIND [--refuse]` answers
//! the test opcodes below. `ipc-test-worker --as-host WORKER` is a host that
//! starts a worker, prints its pid and waits to be killed.

use std::collections::VecDeque;
use std::io::Write;
use std::time::Duration;
use sweepersim_error::Error;
use sweepersim_worker_link::endpoint::{SpawnOptions, WakeKind, WorkerArgs};
use sweepersim_worker_link::proto::{op, status, DrainReply};
use sweepersim_worker_link::shm::Mapping;
use sweepersim_worker_link::wake::Channel;
use sweepersim_worker_link::{Envelope, Event, Host, IpcError, Profile, PushError, Region, Worker};

#[path = "../../tests/test_protocol/mod.rs"]
mod test_protocol;
use test_protocol::*;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("--as-host") {
        return as_host(&args[1], &args[2..]);
    }
    let args = match WorkerArgs::parse(args) {
        Ok(args) => args,
        Err(e) => {
            eprintln!("ipc-test-worker: {e}");
            std::process::exit(2);
        }
    };
    if !args.rest.iter().any(|a| a == "--no-watcher") {
        sweepersim_worker_link::lifetime::exit_when_stdin_closes(args.wake).expect("stdin watcher");
    }
    if args.rest.iter().any(|a| a == "--stall") {
        // Never attach, never read stdin: only a kill ends this one.
        loop {
            std::thread::sleep(Duration::from_secs(60));
        }
    }
    let raw = Mapping::open(&std::ffi::CString::new(args.shm.clone()).unwrap())
        .ok()
        .and_then(|map| {
            // SAFETY: `map` is returned beside the region, so it stays mapped while the region is used.
            unsafe { Region::open(map.as_ptr(), map.len()) }
                .ok()
                .map(|region| (map, region))
        });
    let refuse = args.rest.iter().any(|a| a == "--refuse");
    let mut worker = match Worker::attach(&args, 1, |profile| {
        if refuse || profile.id != TEST_PROFILE {
            Err(Error::fault("not a test profile"))
        } else {
            Ok(())
        }
    }) {
        Ok(worker) => worker,
        Err(e) => {
            eprintln!("ipc-test-worker: {e}");
            std::process::exit(2);
        }
    };
    worker.set_generation(1);
    // Look for the first command late, as a descheduled worker would.
    if let Some(ms) = args
        .rest
        .iter()
        .position(|a| a == "--sleep-after-attach-ms")
        .and_then(|i| args.rest.get(i + 1))
    {
        std::thread::sleep(Duration::from_millis(ms.parse().unwrap_or(0)));
    }
    let ignore_shutdown = args.rest.iter().any(|a| a == "--ignore-shutdown");
    let mut state = State {
        overflow: VecDeque::new(),
        count: 0,
        sum: 0,
        raw,
        lie: false,
        ignore_shutdown,
    };
    loop {
        let command = match worker.next() {
            Ok(command) => *command,
            Err(IpcError::HostGone) => std::process::exit(0),
            Err(e) => {
                eprintln!("ipc-test-worker: {e}");
                std::process::exit(3);
            }
        };
        if let Err(e) = handle(&mut worker, &mut state, &command) {
            eprintln!("ipc-test-worker: {e}");
            std::process::exit(3);
        }
    }
}

struct State {
    overflow: VecDeque<Event>,
    // Running totals over every CONSUME.
    count: u64,
    sum: u64,
    /// A second view of the segment, for commands that break the protocol
    /// on purpose. Mapped before attach, while the name still exists.
    raw: Option<(Mapping, Region)>,
    /// Answer DRAIN without moving anything (LIE_ABOUT_BACKLOG).
    lie: bool,
    /// Never answer SHUTDOWN (`--ignore-shutdown`).
    ignore_shutdown: bool,
}

/// Move waiting events into the ring, as the real worker's `flush` does.
fn flush(worker: &mut Worker, overflow: &mut VecDeque<Event>) -> Result<(), Error> {
    while let Some(&event) = overflow.front() {
        match worker.tx().push(event) {
            Ok(()) => {
                overflow.pop_front();
            }
            Err(PushError::Full(_)) => break,
            Err(error) => return Err(Error::damaged(error.to_string())),
        }
    }
    Ok(())
}

fn handle(worker: &mut Worker, state: &mut State, command: &Envelope) -> Result<(), IpcError> {
    // As in the real worker, SHUTDOWN is accepted from any generation.
    if command.generation != worker.generation() && command.opcode != op::SHUTDOWN {
        return worker.reply_empty(status::STALE_GENERATION);
    }
    match command.opcode {
        ECHO => {
            let words: Words = command.get();
            worker.reply(
                status::OK,
                &Words {
                    a: words.a + 1,
                    b: words.b,
                },
            )
        }
        PRODUCE => {
            let words: Words = command.get();
            state
                .overflow
                .extend((0..words.a).map(|n| Event::uart_tx(words.b + n, (n % 5) as u8, n as u8)));
            match flush(worker, &mut state.overflow) {
                Ok(()) => worker.reply(
                    status::OK,
                    &DrainReply {
                        waiting: state.overflow.len() as u64,
                    },
                ),
                Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string()),
            }
        }
        op::DRAIN if state.lie => worker.reply(
            status::OK,
            &DrainReply {
                waiting: state.overflow.len() as u64,
            },
        ),
        op::DRAIN => match flush(worker, &mut state.overflow) {
            Ok(()) => worker.reply(
                status::OK,
                &DrainReply {
                    waiting: state.overflow.len() as u64,
                },
            ),
            Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string()),
        },
        LIE_ABOUT_BACKLOG => {
            state.lie = true;
            worker.reply_empty(status::OK)
        }
        CORRUPT_TAIL => {
            // Play a host whose consumer published one event more than was
            // ever produced into the worker-to-host ring.
            let (map, region) = state.raw.as_ref().expect("raw view");
            let base = region.layout().tx_ring.offset as usize;
            // The mapping's own pointer: a `&Header` does not reach the ring.
            let header = map.as_ptr();
            // SAFETY: both counters are aligned atomics of the ring, inside `map`.
            unsafe {
                let head = header
                    .add(base + sweepersim_worker_link::ring::HEAD_OFFSET)
                    .cast::<std::sync::atomic::AtomicU64>();
                let tail = header
                    .add(base + sweepersim_worker_link::ring::TAIL_OFFSET)
                    .cast::<std::sync::atomic::AtomicU64>();
                let produced = (*head).load(std::sync::atomic::Ordering::Acquire);
                (*tail).store(produced + 1, std::sync::atomic::Ordering::Release);
            }
            worker.reply_empty(status::OK)
        }
        CONSUME => {
            let (count, sum) = (&mut state.count, &mut state.sum);
            let drained = worker.rx().drain(|event| {
                *count += 1;
                *sum = sum.wrapping_mul(31).wrapping_add(u64::from(event.value));
            });
            match drained {
                Ok(_) => worker.reply(
                    status::OK,
                    &Words {
                        a: state.count,
                        b: state.sum,
                    },
                ),
                Err(e) => worker.reply_text(status::BAD_REQUEST, &e.to_string()),
            }
        }
        DECIDE => {
            worker.decide(command.get::<Words>().a as u32);
            std::thread::sleep(Duration::from_millis(5));
            worker.reply_empty(status::OK)
        }
        RAM_PATTERN => {
            let words: Words = command.get();
            let (ram, len) = worker.ram();
            // SAFETY: a command is being handled, so the RAM is the worker's, and no other
            // reference to it exists here.
            let ram = unsafe { std::slice::from_raw_parts_mut(ram, len) };
            // Report the host's byte at a, then write b there.
            let before = ram[words.a as usize];
            ram[words.a as usize] = words.b as u8;
            worker.reply(
                status::OK,
                &Words {
                    a: before.into(),
                    b: len as u64,
                },
            )
        }
        HANG => loop {
            std::thread::sleep(Duration::from_secs(60));
        },
        BUSY => {
            // Inside a long engine call: never parks, never reads stdin.
            let end = std::time::Instant::now() + Duration::from_secs(60);
            while std::time::Instant::now() < end {
                std::hint::spin_loop();
            }
            worker.reply_empty(status::OK)
        }
        DOUBLE_REPLY => {
            worker.reply(status::OK, &Words { a: 1, b: 0 })?;
            // The endpoint must refuse this one and leave the reply alone.
            match worker.reply(status::OK, &Words { a: 2, b: 0 }) {
                Err(IpcError::Protocol(_)) => Ok(()),
                other => Err(IpcError::Protocol(format!(
                    "a second reply was accepted: {other:?}"
                ))),
            }
        }
        BOGUS_REPLY => {
            // Publish completion of this command with a reply for another
            // opcode, by hand, as a broken worker could.
            let (_, region) = state.raw.as_ref().expect("raw view");
            let mut env = Envelope::new(0x0bad);
            env.seq = command.seq;
            env.generation = command.generation;
            // SAFETY: the slot is in the mapping; the host reads it after the store below.
            unsafe { env.write_shared(region.reply()) };
            region
                .mailbox()
                .reply_seq
                .store(command.seq, std::sync::atomic::Ordering::Release);
            region.mailbox().host_bell.bump(&Channel::Address);
            // Then keep "working", as a command still running would.
            loop {
                std::thread::sleep(Duration::from_secs(60));
            }
        }
        op::SHUTDOWN if state.ignore_shutdown => loop {
            // Never answers; the stdin watcher ends it when the host closes.
            std::thread::sleep(Duration::from_secs(60));
        },
        op::SHUTDOWN => {
            worker.reply_empty(status::OK)?;
            worker.mark_exited();
            std::process::exit(0);
        }
        _ => worker.reply_empty(status::UNSUPPORTED),
    }
}

fn as_host(worker: &str, extra: &[String]) {
    let mut opts = SpawnOptions::new(worker.into(), test_profile());
    opts.wake = WakeKind::Pipe;
    opts.args = extra
        .iter()
        .filter(|a| *a != "--busy")
        .map(Into::into)
        .collect();
    let mut host = Host::spawn(&opts).expect("spawn");
    host.set_generation(1);
    if extra.iter().any(|a| a == "--busy") {
        host.send_empty(BUSY).expect("send BUSY");
    }
    println!("{}", host.worker_pid());
    std::io::stdout().flush().unwrap();
    loop {
        std::thread::sleep(Duration::from_secs(60));
    }
}

pub fn test_profile() -> Profile {
    let mut name = [0u8; 32];
    name[..4].copy_from_slice(b"test");
    Profile {
        id: TEST_PROFILE,
        _reserved: 0,
        name,
        ram_base: 0,
        ram_size: 1 << 20,
        mmio_base: 0,
        mmio_size: 0,
    }
}
