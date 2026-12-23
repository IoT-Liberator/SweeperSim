// SPDX-License-Identifier: Apache-2.0
//! PID 1 of the virtualised ARM64 guest: enough to see that the kernel, the
//! console in both directions, the clock and power-off work. It must not exit.

use std::ffi::{c_char, c_int, c_ulong, c_void};
use std::io::BufRead;
use std::time::Duration;

unsafe extern "C" {
    fn mount(source: *const c_char, target: *const c_char, kind: *const c_char, flags: c_ulong, data: *const c_void) -> c_int;
    fn reboot(command: c_int) -> c_int;
    fn sync();
}

const POWER_OFF: c_int = 0x4321_fedc;

fn uptime() -> String {
    std::fs::read_to_string("/proc/uptime")
        .ok()
        .and_then(|text| text.split_whitespace().next().map(str::to_owned))
        .unwrap_or_else(|| "?".into())
}

fn main() {
    for (kind, target) in [(c"proc", c"/proc"), (c"sysfs", c"/sys"), (c"devtmpfs", c"/dev")] {
        let _ = std::fs::create_dir_all(target.to_str().unwrap_or("/"));
        unsafe { mount(kind.as_ptr(), target.as_ptr(), kind.as_ptr(), 0, std::ptr::null()) };
    }
    let release = std::fs::read_to_string("/proc/sys/kernel/osrelease").unwrap_or_default();
    println!("init: ready, Linux {} at {}", release.trim(), uptime());
    for line in std::io::stdin().lock().lines() {
        let Ok(line) = line else { break };
        let mut words = line.split_whitespace();
        match words.next() {
            Some("uptime") => println!("init: uptime {}", uptime()),
            Some("sleep") => {
                let seconds = words.next().and_then(|w| w.parse().ok()).unwrap_or(1);
                let before = uptime();
                std::thread::sleep(Duration::from_secs(seconds));
                println!("init: slept from {before} to {}", uptime());
            }
            Some("poweroff") => unsafe {
                sync();
                reboot(POWER_OFF);
            },
            _ => println!("init: uptime | sleep N | poweroff"),
        }
    }
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}
