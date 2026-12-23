// SPDX-License-Identifier: Apache-2.0
//! `raw-sync-check` (parent) starts `raw-sync-check child OS_ID` and runs
//! ping-pong over two raw_sync auto-reset events in a shared_memory segment:
//! back to back, then paced at 2,000 per second. It then measures what a
//! waiting parent sees when the child is killed.

use raw_sync::events::{Event, EventInit, EventState};
use raw_sync::Timeout;
use shared_memory::ShmemConf;
use std::time::{Duration, Instant};

fn events(base: *mut u8, create: bool) -> (Box<dyn raw_sync::events::EventImpl>, Box<dyn raw_sync::events::EventImpl>) {
    unsafe {
        if create {
            let (ping, used) = Event::new(base, true).expect("Event::new ping");
            let (pong, _) = Event::new(base.add(used.next_multiple_of(64)), true).expect("Event::new pong");
            (ping, pong)
        } else {
            let (ping, used) = Event::from_existing(base).expect("from_existing ping");
            let (pong, _) = Event::from_existing(base.add(used.next_multiple_of(64))).expect("from_existing pong");
            (ping, pong)
        }
    }
}

fn child(id: &str) {
    let shm = ShmemConf::new().os_id(id).open().expect("open shared memory");
    let (ping, pong) = events(shm.as_ptr(), false);
    eprintln!("CHILD attached to {id}");
    loop {
        ping.wait(Timeout::Infinite).expect("child wait");
        pong.set(EventState::Signaled).expect("child set");
    }
}

fn stats(label: &str, mut times: Vec<Duration>) {
    times.sort();
    let at = |p: f64| times[((times.len() - 1) as f64 * p) as usize];
    println!(
        "RAW_SYNC {label}: n={} p50={:?} p90={:?} p99={:?} max={:?}",
        times.len(),
        at(0.5),
        at(0.9),
        at(0.99),
        times[times.len() - 1]
    );
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("child") {
        return child(&args[2]);
    }
    let shm = ShmemConf::new().size(4096).create().expect("create shared memory");
    println!("RAW_SYNC os_id={} ({} bytes)", shm.get_os_id(), shm.get_os_id().len());
    let (ping, pong) = events(shm.as_ptr(), true);
    let mut child = std::process::Command::new(&args[0]).args(["child", shm.get_os_id()]).spawn().unwrap();

    // Timeout semantics with nobody signalling.
    let began = Instant::now();
    let timed = pong.wait(Timeout::Val(Duration::from_millis(50)));
    println!("RAW_SYNC timeout 50ms -> {:?} after {:?}", timed.map_err(|e| e.to_string()), began.elapsed());

    for (label, count, pace) in [("back to back", 20_000u32, None), ("paced 500us", 4_000, Some(Duration::from_micros(500)))] {
        let mut times = Vec::with_capacity(count as usize);
        let start = Instant::now();
        for n in 0..count {
            if let Some(pace) = pace {
                if let Some(wait) = (start + pace * n).checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
            }
            let t = Instant::now();
            ping.set(EventState::Signaled).unwrap();
            pong.wait(Timeout::Val(Duration::from_secs(5))).expect("reply within 5 s");
            times.push(t.elapsed());
        }
        stats(label, times);
    }

    // Kill the child while the parent waits: what does the parent see?
    let killer = {
        let pid = child.id();
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(100));
            std::process::Command::new("kill").args(["-9", &pid.to_string()]).status().unwrap();
        })
    };
    let began = Instant::now();
    let mut outcomes = Vec::new();
    for _ in 0..5 {
        outcomes.push(pong.wait(Timeout::Val(Duration::from_millis(100))).map_err(|e| e.to_string()));
    }
    killer.join().unwrap();
    println!("RAW_SYNC peer killed at 100ms; five 100ms waits -> {outcomes:?} in {:?}", began.elapsed());
    println!("RAW_SYNC child status {:?}", child.wait().unwrap());
}
