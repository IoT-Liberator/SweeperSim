// SPDX-License-Identifier: MIT OR Apache-2.0
//! Host and worker in two real processes: the worker is `ipc-test-worker`.

use std::time::{Duration, Instant};
use sweepersim_worker_link::endpoint::{SpawnOptions, WakeKind};
use sweepersim_worker_link::proto::{op, path, status, DrainReply};
use sweepersim_worker_link::{Event, Host, IpcError, Profile};

mod test_protocol;
use test_protocol::*;

fn profile() -> Profile {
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

fn options(wake: WakeKind) -> SpawnOptions {
    let mut opts = SpawnOptions::new(env!("CARGO_BIN_EXE_ipc-test-worker").into(), profile());
    opts.wake = wake;
    opts.required_caps = 1;
    opts
}

fn spawn(wake: WakeKind) -> Host {
    let mut host = Host::spawn(&options(wake)).expect("worker starts");
    host.set_generation(1);
    host
}

#[cfg(windows)]
fn alive(pid: u32) -> bool {
    use windows_sys::Win32::{Foundation::*, System::Threading::*};
    // SAFETY: the handle is checked for null, used and closed here.
    unsafe {
        let handle = OpenProcess(PROCESS_SYNCHRONIZE, 0, pid);
        if handle.is_null() {
            return false;
        }
        let running = WaitForSingleObject(handle, 0) == WAIT_TIMEOUT;
        CloseHandle(handle);
        running
    }
}

#[cfg(windows)]
fn signal(pid: u32, sig: i32) {
    use windows_sys::Win32::{Foundation::CloseHandle, System::Threading::*};
    assert_eq!(sig, 9);
    // SAFETY: the handle is asserted non-null, used and closed here.
    unsafe {
        let handle = OpenProcess(PROCESS_TERMINATE, 0, pid);
        assert!(!handle.is_null());
        let killed = TerminateProcess(handle, 9);
        CloseHandle(handle);
        assert_ne!(killed, 0);
    }
}

#[cfg(unix)]
fn alive(pid: u32) -> bool {
    unsafe extern "C" {
        fn kill(pid: i32, sig: i32) -> i32;
    }
    // SAFETY: signal 0 only asks whether the process exists.
    unsafe { kill(pid as i32, 0) == 0 }
}

#[cfg(unix)]
fn signal(pid: u32, sig: i32) {
    unsafe extern "C" {
        fn kill(pid: i32, sig: i32) -> i32;
    }
    // SAFETY: `kill` touches no memory of ours; the test names its own worker.
    assert_eq!(unsafe { kill(pid as i32, sig) }, 0);
}

fn percentile(sorted: &[Duration], p: f64) -> Duration {
    sorted[((sorted.len() - 1) as f64 * p) as usize]
}

/// Round trips through both processes, as a quantum boundary does them.
fn round_trips(wake: WakeKind, count: usize, pace: Option<Duration>) -> Vec<Duration> {
    let mut host = spawn(wake);
    let mut times = Vec::with_capacity(count);
    let start = Instant::now();
    for n in 0..count as u64 {
        if let Some(pace) = pace {
            let due = start + pace * n as u32;
            if let Some(wait) = due.checked_duration_since(Instant::now()) {
                std::thread::sleep(wait);
            }
        }
        let began = Instant::now();
        let reply = host.call(ECHO, &Words { a: n, b: 7 }).unwrap();
        times.push(began.elapsed());
        assert_eq!(reply.status, status::OK);
        let words: Words = reply.get();
        assert_eq!((words.a, words.b), (n + 1, 7));
    }
    host.shutdown().unwrap();
    times.sort();
    times
}

#[test]
fn round_trips_are_answered_in_order_over_both_channels() {
    for wake in [WakeKind::Pipe, WakeKind::Address] {
        for (label, pace) in [
            ("back to back", None),
            ("paced 500 us", Some(Duration::from_micros(500))),
        ] {
            let count = if pace.is_some() { 4_000 } else { 20_000 };
            let times = round_trips(wake, count, pace);
            let mean = times.iter().sum::<Duration>() / times.len() as u32;
            eprintln!(
                "ROUND_TRIP wake={} {label}: n={count} p50={:?} p90={:?} p99={:?} max={:?} mean={mean:?}",
                wake.as_str(),
                percentile(&times, 0.50),
                percentile(&times, 0.90),
                percentile(&times, 0.99),
                times[times.len() - 1],
            );
        }
    }
}

#[test]
fn a_full_ring_loses_and_duplicates_nothing_in_either_direction() {
    for wake in [WakeKind::Pipe, WakeKind::Address] {
        let mut opts = options(wake);
        opts.tx_capacity = 64;
        opts.rx_capacity = 64;
        let mut host = Host::spawn(&opts).unwrap();
        host.set_generation(1);

        // Worker to host: 10,000 events through 64 slots.
        let reply = host
            .call(
                PRODUCE,
                &Words {
                    a: 10_000,
                    b: 1_000,
                },
            )
            .unwrap();
        let mut waiting = reply.get::<DrainReply>().waiting;
        assert_eq!(waiting, 10_000 - 64, "the worker kept what did not fit");
        let mut received = Vec::new();
        loop {
            host.tx().drain(|event| received.push(event)).unwrap();
            if waiting == 0 {
                break;
            }
            waiting = host
                .call_empty(op::DRAIN)
                .unwrap()
                .get::<DrainReply>()
                .waiting;
        }
        assert_eq!(received.len(), 10_000);
        for (n, event) in received.iter().enumerate() {
            assert_eq!(
                *event,
                Event::uart_tx(1_000 + n as u64, (n % 5) as u8, n as u8)
            );
        }

        // Host to worker: what does not fit stays with the host until the
        // worker has taken the previous batch.
        let (mut sent, mut sum, mut batches) = (0u64, 0u64, 0);
        let mut theirs = Words::default();
        while sent < 10_000 {
            while sent < 10_000 && host.rx().push(Event::uart_rx(2, sent as u8)).is_ok() {
                sum = sum.wrapping_mul(31).wrapping_add(sent & 0xff);
                sent += 1;
            }
            theirs = host.call_empty(CONSUME).unwrap().get();
            batches += 1;
        }
        assert_eq!(
            (theirs.a, theirs.b),
            (10_000, sum),
            "count and order checksum"
        );
        assert_eq!(batches, 10_000usize.div_ceil(64));
        host.shutdown().unwrap();
    }
}

#[test]
fn decisions_arrive_before_the_reply_and_ram_is_shared() {
    let mut host = spawn(WakeKind::Pipe);
    host.send(
        DECIDE,
        &Words {
            a: u64::from(path::SLICE),
            b: 0,
        },
    )
    .unwrap();
    let began = Instant::now();
    assert_eq!(host.wait_decision().unwrap(), Some(path::SLICE));
    assert!(
        began.elapsed() < Duration::from_millis(5),
        "the decision does not wait for the reply"
    );
    assert_eq!(host.wait_reply().unwrap().status, status::OK);

    host.ram_mut()[4321] = 0x5a;
    let words: Words = host
        .call(RAM_PATTERN, &Words { a: 4321, b: 0xa5 })
        .unwrap()
        .get();
    assert_eq!((words.a, words.b), (0x5a, 1 << 20));
    assert_eq!(host.ram()[4321], 0xa5);

    // An opcode the worker does not know is answered, not fatal.
    assert_eq!(host.call_empty(0x0103).unwrap().status, status::UNSUPPORTED);
    assert_eq!(
        host.call(ECHO, &Words { a: 1, b: 2 })
            .unwrap()
            .get::<Words>()
            .a,
        2
    );
    // A command of another generation is refused, and the refusal reaches
    // the host as such.
    host.set_generation(2);
    assert_eq!(
        host.call(ECHO, &Words::default()).unwrap().status,
        status::STALE_GENERATION
    );
    host.set_generation(1);
    assert_eq!(
        host.call(ECHO, &Words { a: 5, b: 0 })
            .unwrap()
            .get::<Words>()
            .a,
        6
    );
    assert_eq!(
        host.shutdown().unwrap(),
        std::process::ExitStatus::default().to_string()
    );
}

#[test]
fn a_first_command_posted_before_the_worker_looks_is_answered() {
    let mut opts = options(WakeKind::Pipe);
    opts.args
        .extend(["--sleep-after-attach-ms".into(), "300".into()]);
    let mut host = Host::spawn(&opts).unwrap();
    host.set_generation(1);
    // Posted while the worker still sleeps after READY.
    let reply = host.call(ECHO, &Words { a: 41, b: 1 }).unwrap();
    assert_eq!(reply.get::<Words>().a, 42);
    host.shutdown().unwrap();
}

#[test]
fn a_second_reply_to_one_command_is_refused_by_the_worker() {
    let mut host = spawn(WakeKind::Pipe);
    let pid = host.worker_pid();
    assert_eq!(host.call_empty(DOUBLE_REPLY).unwrap().get::<Words>().a, 1);
    // The worker went on (it exits 3 if its endpoint accepted the second
    // reply), and the next command gets its own, untouched reply.
    let reply = host
        .call(ECHO, &Words { a: 9, b: 3 })
        .unwrap()
        .get::<Words>();
    assert_eq!((reply.a, reply.b), (10, 3));
    assert!(alive(pid));
    host.shutdown().unwrap();
}

#[test]
fn a_mismatched_reply_poisons_the_host_until_the_worker_is_gone() {
    let mut host = spawn(WakeKind::Address);
    let pid = host.worker_pid();
    host.send_empty(BOGUS_REPLY).unwrap();
    assert!(matches!(host.wait_reply(), Err(IpcError::Protocol(_))));
    // The worker was still "running" its command: it is ended and reaped
    // before anything goes back to the host, and nothing more is sent.
    assert!(!alive(pid), "worker {pid} survived a protocol violation");
    assert!(!host.busy());
    match host.call(ECHO, &Words::default()) {
        Err(IpcError::WorkerExited(why)) => assert!(why.contains("protocol violation"), "{why}"),
        other => panic!("{:?}", other.map(|_| ())),
    }
}

fn small_rings(wake: WakeKind) -> Host {
    let mut opts = options(wake);
    opts.tx_capacity = 64;
    opts.rx_capacity = 64;
    let mut host = Host::spawn(&opts).unwrap();
    host.set_generation(1);
    host
}

#[test]
fn collecting_through_a_full_ring_takes_every_event_once() {
    let mut host = small_rings(WakeKind::Pipe);
    let waiting = host
        .call(PRODUCE, &Words { a: 1000, b: 0 })
        .unwrap()
        .get::<DrainReply>()
        .waiting;
    let mut seen = Vec::new();
    let drains = host
        .collect_tx(waiting, |event| seen.push(event.tick))
        .unwrap();
    assert_eq!(seen, (0..1000).collect::<Vec<u64>>());
    assert_eq!(drains, (1000 - 64u64).div_ceil(64));
    host.shutdown().unwrap();
}

#[test]
fn a_corrupt_tail_is_reported_not_taken_for_a_full_ring() {
    let mut host = small_rings(WakeKind::Pipe);
    let waiting = host
        .call(PRODUCE, &Words { a: 100, b: 0 })
        .unwrap()
        .get::<DrainReply>()
        .waiting;
    assert_eq!(waiting, 36);
    host.tx().drain(|_| {}).unwrap();
    assert_eq!(host.call_empty(CORRUPT_TAIL).unwrap().status, status::OK);
    // A corrupt tail must fail DRAIN even when the worker still has queued events.
    let reply = host.call_empty(op::DRAIN).unwrap();
    assert_eq!(reply.status, status::BAD_REQUEST);
    assert!(reply.text().contains("inconsistent"), "{}", reply.text());
    match host.collect_tx(36, |_| {}) {
        Err(IpcError::Protocol(why)) => assert!(why.contains("inconsistent"), "{why}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn a_drain_that_does_not_shrink_the_backlog_stops_the_host() {
    let mut host = small_rings(WakeKind::Pipe);
    let waiting = host
        .call(PRODUCE, &Words { a: 100, b: 0 })
        .unwrap()
        .get::<DrainReply>()
        .waiting;
    assert_eq!(
        host.call_empty(LIE_ABOUT_BACKLOG).unwrap().status,
        status::OK
    );
    match host.collect_tx(waiting, |_| {}) {
        Err(IpcError::Protocol(why)) => assert!(why.contains("left 36 of the 36"), "{why}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn after_the_sequence_wraps_an_old_decision_does_not_match_a_new_command() {
    let mut host = spawn(WakeKind::Pipe);
    let first = host
        .send(
            DECIDE,
            &Words {
                a: u64::from(path::SLICE),
                b: 0,
            },
        )
        .unwrap();
    assert_eq!(first, 1);
    assert_eq!(host.wait_decision().unwrap(), Some(path::SLICE));
    host.wait_reply().unwrap();
    // 2^32 - 2 commands later, none of them deciding anything.
    host.set_last_sequence(u32::MAX - 1);
    host.call(ECHO, &Words::default()).unwrap();
    // The sequence wraps to 1 again: the command that carries it decides
    // nothing, and the decision published under 1 long ago must not count.
    assert_eq!(host.send(ECHO, &Words::default()).unwrap(), 1);
    assert_eq!(host.wait_decision().unwrap(), None);
    host.wait_reply().unwrap();
    host.shutdown().unwrap();
}

#[test]
fn a_worker_that_refuses_says_why() {
    let mut opts = options(WakeKind::Pipe);
    opts.args.push("--refuse".into());
    match Host::spawn(&opts) {
        Err(IpcError::Refused(why)) => assert!(why.contains("not a test profile"), "{why}"),
        Err(other) => panic!("{other}"),
        Ok(_) => panic!("the worker accepted"),
    }
}

#[test]
fn a_worker_that_never_attaches_times_out_and_is_ended() {
    let mut opts = options(WakeKind::Pipe);
    opts.args.push("--stall".into());
    opts.ready_timeout = Duration::from_millis(200);
    let began = Instant::now();
    assert!(matches!(Host::spawn(&opts), Err(IpcError::Timeout(_))));
    // Not answering SHUTDOWN, not reading stdin: killed after two seconds.
    assert!(
        began.elapsed() < Duration::from_secs(4),
        "{:?}",
        began.elapsed()
    );
}

#[test]
fn a_stalled_worker_is_reported_once_and_not_killed() {
    #[derive(Clone, Default)]
    struct Sink(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);
    impl std::io::Write for Sink {
        fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(bytes);
            Ok(bytes.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let mut opts = options(WakeKind::Pipe);
    opts.stall_report = Duration::from_millis(150);
    let mut host = Host::spawn(&opts).unwrap();
    host.set_generation(1);
    let sink = Sink::default();
    host.set_stall_sink(Box::new(sink.clone()));
    let pid = host.worker_pid();
    host.send_empty(HANG).unwrap();
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(700));
        // Still there after four stall periods: the host never kills it.
        assert!(alive(pid));
        signal(pid, 9);
    });
    assert!(matches!(host.wait_reply(), Err(IpcError::WorkerExited(_))));
    let text = String::from_utf8(sink.0.lock().unwrap().clone()).unwrap();
    assert_eq!(text.lines().count(), 1, "{text}");
    assert!(
        text.starts_with(&format!(
            "emulator worker pid {pid} has not answered opcode 0x7006 (seq "
        )),
        "{text}"
    );
}

#[test]
fn a_hung_worker_is_ended_when_the_host_is_told_to_give_it_up() {
    let mut opts = options(WakeKind::Pipe);
    let give_up = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    opts.give_up = give_up.clone();
    let mut host = Host::spawn(&opts).unwrap();
    host.set_generation(1);
    let pid = host.worker_pid();
    host.send_empty(HANG).unwrap();
    std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(200));
        give_up.store(true, std::sync::atomic::Ordering::Relaxed);
    });
    let begun = std::time::Instant::now();
    assert!(matches!(host.wait_reply(), Err(IpcError::WorkerExited(_))));
    assert!(
        begun.elapsed() < Duration::from_secs(10),
        "{:?}",
        begun.elapsed()
    );
    assert!(!alive(pid));
}

#[test]
fn a_long_spin_does_not_hide_the_start_up_deadline() {
    let mut opts = options(WakeKind::Pipe);
    opts.args.push("--stall".into());
    opts.spin = Duration::from_secs(60);
    opts.ready_timeout = Duration::from_millis(200);
    let began = Instant::now();
    assert!(matches!(Host::spawn(&opts), Err(IpcError::Timeout(_))));
    assert!(
        began.elapsed() < Duration::from_secs(4),
        "{:?}",
        began.elapsed()
    );
}

#[test]
fn a_long_spin_does_not_hide_the_shutdown_deadline() {
    let mut opts = options(WakeKind::Pipe);
    opts.args.push("--ignore-shutdown".into());
    opts.spin = Duration::from_secs(60);
    let host = Host::spawn(&opts).unwrap();
    let pid = host.worker_pid();
    let began = Instant::now();
    // SHUTDOWN is never answered: after its second the host closes stdin.
    assert!(matches!(host.shutdown(), Err(IpcError::Timeout(_))));
    assert!(
        began.elapsed() < Duration::from_secs(4),
        "{:?}",
        began.elapsed()
    );
    assert!(!alive(pid));
}

#[test]
fn a_killed_worker_is_reported_within_milliseconds() {
    for wake in [WakeKind::Pipe, WakeKind::Address] {
        let mut host = spawn(wake);
        let pid = host.worker_pid();
        host.send_empty(HANG).unwrap();
        let kill = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(100));
            let at = Instant::now();
            signal(pid, 9);
            at
        });
        match host.wait_reply() {
            Err(IpcError::WorkerExited(status)) => {
                #[cfg(unix)]
                assert!(status.contains("signal: 9"), "{status}");
                #[cfg(windows)]
                assert!(
                    status.ends_with(": 9") || status.ends_with("0x9"),
                    "{status}"
                );
            }
            other => panic!("{:?}", other.map(|_| ())),
        }
        let noticed = kill.join().unwrap().elapsed();
        eprintln!(
            "WORKER_KILLED wake={} noticed_after={noticed:?}",
            wake.as_str()
        );
        assert!(noticed < Duration::from_secs(1), "{noticed:?}");
        assert!(matches!(
            host.call_empty(op::DRAIN),
            Err(IpcError::WorkerExited(_))
        ));
    }
}

#[test]
fn dropping_the_host_ends_the_worker() {
    for wake in [WakeKind::Pipe, WakeKind::Address] {
        let host = spawn(wake);
        let pid = host.worker_pid();
        drop(host);
        assert!(!alive(pid), "worker {pid} survived its host");
    }
}

/// Start `ipc-test-worker --as-host` (a host in its own process), return it
/// and its worker's pid.
fn host_process(extra: &[&str]) -> (std::process::Child, u32) {
    let program = env!("CARGO_BIN_EXE_ipc-test-worker");
    let mut host = std::process::Command::new(program)
        .args(["--as-host", program])
        .args(extra)
        .stdout(std::process::Stdio::piped())
        .spawn()
        .unwrap();
    let mut line = String::new();
    std::io::BufRead::read_line(
        &mut std::io::BufReader::new(host.stdout.take().unwrap()),
        &mut line,
    )
    .unwrap();
    (host, line.trim().parse().unwrap())
}

fn gone_within(pid: u32, limit: Duration) -> Option<Duration> {
    let began = Instant::now();
    while alive(pid) {
        if began.elapsed() > limit {
            return None;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    Some(began.elapsed())
}

#[test]
fn a_host_killed_while_its_worker_is_busy_leaves_no_worker_behind() {
    let (mut host, worker) = host_process(&["--busy"]);
    // Let the worker get well into its busy command.
    std::thread::sleep(Duration::from_millis(200));
    assert!(alive(worker));
    host.kill().unwrap();
    host.wait().unwrap();
    let gone = gone_within(worker, Duration::from_secs(2));
    eprintln!("HOST_KILLED_WORKER_BUSY worker_gone_after={gone:?}");
    assert!(gone.is_some(), "busy worker {worker} outlived its host");
}

#[test]
fn without_its_watcher_a_busy_worker_would_outlive_its_host() {
    // The control for the test above: the failure it guards against.
    let (mut host, worker) = host_process(&["--busy", "--no-watcher"]);
    std::thread::sleep(Duration::from_millis(200));
    host.kill().unwrap();
    host.wait().unwrap();
    assert!(gone_within(worker, Duration::from_millis(1500)).is_none());
    signal(worker, 9);
}

#[test]
fn a_killed_host_leaves_no_worker_behind() {
    let (mut host, worker) = host_process(&[]);
    assert!(alive(worker));
    host.kill().unwrap();
    host.wait().unwrap();
    // The worker is not our child: it is reparented and reaped by the system.
    let gone = gone_within(worker, Duration::from_secs(2));
    eprintln!("HOST_KILLED worker_gone_after={gone:?}");
    assert!(gone.is_some(), "worker {worker} outlived its host");
}

#[test]
fn ram_is_not_lent_for_writing_while_its_words_are_held() {
    let mut host = spawn(WakeKind::Pipe);
    let words = host.ram_words();
    let lent = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| host.ram_mut()[0] = 1));
    assert!(lent.is_err(), "a writer and a reader on another thread");
    // A reset loads the guest anew while its words are read.
    assert!(host.load(3, &[1, 2, 3, 4, 5, 6, 7, 8, 9, 10]));
    let first: Vec<u8> = words[..2]
        .iter()
        .flat_map(|w| w.load(std::sync::atomic::Ordering::Relaxed).to_ne_bytes())
        .collect();
    assert_eq!(first[3..13], [1, 2, 3, 4, 5, 6, 7, 8, 9, 10]);
    assert_eq!((first[2], first[13]), (0, 0));
    assert!(!host.load(words.len() * 8 - 1, &[0, 0]));
    drop(words);
    host.ram_mut()[0] = 1;
}
