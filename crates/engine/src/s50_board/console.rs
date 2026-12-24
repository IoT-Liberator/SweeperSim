// SPDX-License-Identifier: Apache-2.0
//! Which lines of the guest and MCU consoles are shown.

use super::*;

/// Text of one serial line: colour sequences removed, control bytes replaced.
pub(super) fn printable(raw: &[u8]) -> String {
    let mut text = String::with_capacity(raw.len());
    let mut i = 0;
    while i < raw.len() {
        if raw[i] == 0x1b && raw.get(i + 1) == Some(&b'[') {
            let mut end = i + 2;
            while raw.get(end).is_some_and(|b| b.is_ascii_digit() || *b == b';') {
                end += 1;
            }
            if raw.get(end) == Some(&b'm') {
                i = end + 1;
                continue;
            }
        }
        match raw[i] {
            b'\r' => {}
            b'\t' => text.push('\t'),
            byte @ 0x20..=0x7e => text.push(byte as char),
            _ => text.push('\u{fffd}'),
        }
        i += 1;
    }
    text
}

pub(super) fn follows(line: &str, first: &str, second: &str) -> bool {
    line.find(first).is_some_and(|at| line[at + first.len()..].contains(second))
}

/// Console lines that mark boot and service progress. They are repeated
/// without the `UART0` prefix so that checks can match them exactly.
pub(super) fn milestone_line(line: &str) -> bool {
    const PREFIXES: &[&str] = &[
        "S5_TEST", "LDS_", "MCU_READY", "MCU_END", "MCU_VERSION_OK", "MCU_TX", "APP_STATUS",
        "APP_DONE", "Oops",
    ];
    const WORDS: &[&str] = &[
        "Linux version", "Machine:", "CPU: ARMv7", "AXP22-MFD", "ttyS1 start up",
        "ttyS2 start up", "BusyBox", "/dev/uart_", "init watchdoge", "start logging",
        "Got MCU Init", "RoboController start", "Check mcu mode", "SlamStatus_LoadMap",
        "Controller initialization", "plugin manager init fail", "Unhandled fault",
        "Kernel panic", "Button", "button", "start_clean", "StartClean", "ManualClean",
        "manual_clean", "CleanMode", "clean_mode",
    ];
    PREFIXES.iter().any(|prefix| line.starts_with(prefix))
        || WORDS.iter().any(|word| line.contains(word))
        || line.contains("ModeChange")
        || line.as_bytes().windows(11).any(|w| w.starts_with(b"mode") && w.ends_with(b"change"))
        || follows(line, "chassis.so ", "load succ")
        || follows(line, "rovision.sh", "not found")
}

/// The MCU's console, put together line by line.
#[derive(Default)]
pub(crate) struct McuLines(Vec<u8>);

impl McuLines {
    /// The line that `byte` completes, if it is one to show.
    pub(crate) fn push(&mut self, byte: u8) -> Option<String> {
        if byte != b'\n' {
            self.0.push(byte);
            if self.0.len() < 4096 {
                return None;
            }
        }
        let text = String::from_utf8_lossy(&self.0).trim().to_owned();
        self.0.clear();
        (!text.is_empty() && safe_mcu(&text)).then_some(text)
    }
}

/// MCU console lines that are safe to show: status words only, nothing that
/// could carry keys, identifiers or raw addresses.
pub(super) fn safe_mcu(line: &str) -> bool {
    const SAFE: &[&str] = &[
        "boot", "start", "ready", "version", "hardware", "status", "mode", "init", "reset", "ok",
        "error", "warn", "heap", "stack", "freq", "clock", "build", "firm", "app", "mcu", "uart",
        "irq", "tick", "idle", "health", "core", "sys", "run", "load", "done", "check", "detect",
        "sensor", "lidar", "motor", "charge", "power", "volt", "temp", "rcv", "tx", "rx", "queue",
        "watchdog",
    ];
    const UNSAFE: &[&str] = &[
        "key", "token", "secret", "password", "credential", "mac", "uuid", "serial", "id=",
        "ssid", "wifi", "cloud", "cert", "sign", "hash", "crc=", "addr=",
    ];
    let lower = line.to_ascii_lowercase();
    let address = lower
        .as_bytes()
        .windows(8)
        .any(|w| w.starts_with(b"0x") && w[2..].iter().all(u8::is_ascii_hexdigit));
    !address
        && !UNSAFE.iter().any(|word| lower.contains(word))
        && SAFE.iter().any(|word| lower.contains(word))
}

pub(super) const MILESTONES: [&str; 9] = [
    "Linux version 3.4.39",
    "Machine: sun8i",
    "APP_STATUS rr_loader",
    "APP_STATUS rrlogd",
    "APP_STATUS RoboController",
    "APP_STATUS AppProxy",
    "Got MCU Init event",
    "RoboController started",
    "APP_DONE",
];

pub(super) fn python_bool(value: bool) -> &'static str {
    if value {
        "True"
    } else {
        "False"
    }
}

/// `SWEEPERSIM_MAP_DUMP=DIR` writes the application's shared maps to DIR every
/// `SWEEPERSIM_MAP_EVERY` (default 30) virtual seconds. For checking the map
/// channel; the run itself does not depend on it.
/// `SWEEPERSIM_KLOG_GREP=TEXT` prints, once the AP clock reaches `SWEEPERSIM_KLOG_AT`
/// seconds (default 2), every line of guest RAM that contains TEXT as a
/// `KLOG` line: a way to read kernel messages the console's log level hides,
/// such as the delay-loop calibration, from the kernel's log buffer. Format
/// strings (lines with `%`) and lines with control bytes are left out.
/// Reads RAM only, between quanta; the run does not depend on it.
pub(super) struct KlogGrep {
    pub(super) pattern: Vec<u8>,
    pub(super) at: u64,
}

impl KlogGrep {
    pub(super) fn from_env() -> Option<Self> {
        let pattern = std::env::var("SWEEPERSIM_KLOG_GREP").ok().filter(|p| !p.is_empty())?.into_bytes();
        let seconds = std::env::var("SWEEPERSIM_KLOG_AT").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(2.0);
        Some(Self { pattern, at: (seconds.max(0.0) * HZ as f64) as u64 })
    }

    pub(super) fn lines(&self, ram: &[u8]) -> Vec<String> {
        let mut found: Vec<String> = Vec::new();
        let mut from = 0;
        while let Some(hit) = ram[from..].windows(self.pattern.len()).position(|w| w == self.pattern.as_slice()) {
            let at = from + hit;
            let start = ram[..at].iter().rposition(|&b| b == b'\n' || b == 0).map_or(0, |i| i + 1);
            let end = ram[at..].iter().position(|&b| b == b'\n' || b == 0).map_or(ram.len(), |i| at + i);
            let line = &ram[start..end];
            if !line.contains(&b'%') && line.iter().all(|&b| (0x20..0x7f).contains(&b)) {
                let text = String::from_utf8_lossy(line).into_owned();
                if !found.contains(&text) {
                    found.push(text);
                }
            }
            from = end.max(at + 1);
        }
        found
    }
}
