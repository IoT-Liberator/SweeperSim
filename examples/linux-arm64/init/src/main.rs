// SPDX-License-Identifier: Apache-2.0
//! PID 1 of the virtualised ARM64 guest: enough to see that the kernel, the
//! console in both directions, the clock and power-off work, and to drive
//! devices through their files. It must not exit.

use std::ffi::{c_char, c_int, c_long, c_ulong, c_void};
use std::fs::File;
use std::io::{BufRead, Read, Write};
use std::os::fd::AsRawFd;
use std::time::Duration;

unsafe extern "C" {
    fn mount(source: *const c_char, target: *const c_char, kind: *const c_char, flags: c_ulong, data: *const c_void) -> c_int;
    fn reboot(command: c_int) -> c_int;
    fn sync();
    fn syscall(number: c_long, ...) -> c_long;
    fn ioctl(fd: c_int, request: c_int, ...) -> c_int;
}

const POWER_OFF: c_int = 0x4321_fedc;
const SYS_FINIT_MODULE: c_long = 273;
const I2C_SLAVE: c_int = 0x0703;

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
            _ => {
                let words: Vec<&str> = line.split_whitespace().collect();
                match file_command(&words) {
                    Ok(answer) => println!("init: = {answer}"),
                    Err(e) => println!("init: = error: {e}"),
                }
            }
        }
    }
    loop {
        std::thread::sleep(Duration::from_secs(3600));
    }
}

/// What a command on a file answers.
fn file_command(words: &[&str]) -> std::io::Result<String> {
    let joined = |bytes: &[u8]| {
        let text = String::from_utf8_lossy(bytes);
        text.split_whitespace().collect::<Vec<_>>().join(" ")
    };
    match *words {
        ["load", path] => {
            let module = File::open(path)?;
            let failed = unsafe { syscall(SYS_FINIT_MODULE, module.as_raw_fd(), c"".as_ptr(), 0) };
            if failed != 0 {
                return Err(std::io::Error::last_os_error());
            }
            Ok("loaded".into())
        }
        ["cat", path] => Ok(joined(&std::fs::read(path)?)),
        ["put", path, value] => std::fs::write(path, value).map(|()| "written".into()),
        ["ls", path] => {
            let mut names = std::fs::read_dir(path)?
                .map(|e| Ok(e?.file_name().to_string_lossy().into_owned()))
                .collect::<std::io::Result<Vec<_>>>()?;
            names.sort();
            Ok(names.join(" "))
        }
        // One register of one device, through an i2c-dev node.
        ["i2c", path, address, register] => {
            let number = |text: &str| u8::from_str_radix(text, 16).map_err(std::io::Error::other);
            let mut bus = File::options().read(true).write(true).open(path)?;
            let address = c_ulong::from(number(address)?);
            if unsafe { ioctl(bus.as_raw_fd(), I2C_SLAVE, address) } != 0 {
                return Err(std::io::Error::last_os_error());
            }
            bus.write_all(&[number(register)?])?;
            let mut value = [0];
            bus.read_exact(&mut value)?;
            Ok(format!("{:#04x}", value[0]))
        }
        // Text written to and then as many bytes read from a device node.
        ["exchange", path, text] => {
            let mut node = File::options().read(true).write(true).open(path)?;
            node.write_all(text.as_bytes())?;
            let mut answer = vec![0; text.len()];
            node.read_exact(&mut answer)?;
            Ok(answer.iter().map(|b| format!("{b:02x}")).collect())
        }
        _ => Ok("uptime | sleep N | load | cat | put | ls | i2c | exchange | poweroff".into()),
    }
}
