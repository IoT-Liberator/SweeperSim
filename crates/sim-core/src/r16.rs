//! In-process Allwinner R16 (sun8i) board running the OEM Linux image.
//!
//! The architected 24 MHz counter is the only source of virtual time. Wall
//! time can delay a commit, never advance it, so a run is reproducible on any
//! host. The order of the steps in one scheduling slice is the order the OEM
//! image was validated against: changing it changes what the guest sees.
//!
//! The AP and the MCU can be coupled in two ways. Serial: the AP executes a
//! slice, then waits while the MCU runs the same interval with the bytes the
//! AP just wrote. Only one of them ever works, and this is the timeline of
//! the reference run. Parallel: the MCU runs the interval on its own thread
//! while the AP executes the slice, and the two exchange bytes only at the
//! slice boundary, so AP bytes reach the MCU one slice (0.5 ms) later. What
//! is exchanged depends on virtual time alone, never on which thread
//! finished first, so a parallel run is as reproducible as a serial one.
//!
//! The AP's CPU and its peripherals (GIC, timer, UARTs, ARISC and TWI) run in the
//! `unicorn-worker` process, one quantum per request (`r16_worker`). Guest
//! RAM is shared memory, read here with no copy. Everything else, and every
//! decision this loop makes, is here; see `docs/internal/worker-design.md`.

mod compass;
mod processor;
use processor::Processor;

use super::r16_maps::{GuestMaps, Miss, PageCache, NAMES};
use super::lidar::Table;
use super::r16_peer::{ApInputs, Frame, Peer, RaySample};
use super::r16_worker::{Soc, WorkerConfig};
use super::slam_record::{self, Epochs, Recorder};
use sim_ipc_proto::proto::{path, InitRequest, QuantumReply, QuantumRequest, NOTIFY_DECISION, TRACE_POWER_BUS, TRACE_QMC_READ};
use sim_ipc_proto::ring::{ARISC_OVERFLOW, ARISC_SERVICE, DLDO_MV, GUEST_POWER, MCU_IDLE, QMC_READ, TWI_ACK, UART_TX};
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

const HZ: u64 = 24_000_000;
/// AP time committed per scheduling slice, and the code budget that goes with
/// it at `--ap-speed 1` (the scale of `ApSpeed`, not its default).
const QUANTUM: u64 = 12_000;
const SLICE_BYTES: i64 = 400_000;
/// The default AP speed, in thousandths: N = 4. The vendor's SLAM really runs
/// in the emulation, and at N = 1 it is starved: in a 900 s cleaning run the
/// believed position was metres off within a minute of driving and the
/// firmware gave up, while at N = 4 it stayed within about 0.2 m for the whole
/// run. Measured 2026-12-21, one run per value (figures in
/// docs/internal/worker-design.md, section 13). The real R16 has four
/// Cortex-A7 cores at 1.2 GHz; the AP is still 99-100 % busy at N = 4 in
/// navigation, so 4 is "enough not to lose the map", not a measured demand.
/// `--ap-speed 1` is the original timebase and reproduces the runs made
/// before the default changed.
const DEFAULT_AP_SPEED_MILLI: u32 = 4000;

/// How fast the emulated AP executes in virtual time (`--ap-speed N`): a
/// slice of 0.5 ms of AP time buys `SLICE_BYTES × N` bytes of guest code.
/// Exact in integers: N is a positive number of thousandths, at most 64, so
/// the budget is `400 × (1000 N)` bytes. Everything that turns executed code
/// into AP time (the `busy` of `CORE` and `MAP`) divides by the same budget,
/// so busy stays virtual seconds of AP time whatever N is. The default is
/// `DEFAULT_AP_SPEED_MILLI` (N = 4); N = 1 is the original model. The real
/// R16 has four Cortex-A7 cores at 1.2 GHz, the emulated one about 200 million
/// instructions per virtual second at N = 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ApSpeed {
    milli: u32,
}

impl Default for ApSpeed {
    fn default() -> Self {
        Self { milli: DEFAULT_AP_SPEED_MILLI }
    }
}

impl ApSpeed {
    const MAX_MILLI: u32 = 64_000;

    /// `4`, `1.5`, `0.25`, `2.125`: digits, then at most three decimals.
    pub fn parse(text: &str) -> Result<Self, String> {
        let bad = || format!("--ap-speed {text}: expected a number in (0, 64] with at most three decimals");
        let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
        let (whole, fraction) = match text.trim().split_once('.') {
            Some((whole, fraction)) if digits(fraction) && fraction.len() <= 3 => (whole, fraction),
            Some(_) => return Err(bad()),
            None => (text.trim(), ""),
        };
        if !digits(whole) {
            return Err(bad());
        }
        let whole: u32 = whole.parse().map_err(|_| bad())?;
        let fraction: u32 = format!("{fraction:0<3}").parse().map_err(|_| bad())?;
        let milli = whole.checked_mul(1000).and_then(|m| m.checked_add(fraction)).ok_or_else(bad)?;
        if milli == 0 || milli > Self::MAX_MILLI {
            return Err(bad());
        }
        Ok(Self { milli })
    }

    /// Code budget of one slice, in bytes.
    pub fn slice_bytes(self) -> i64 {
        SLICE_BYTES / 1000 * i64::from(self.milli)
    }

    /// Whether this is the default speed (N = 4), not N = 1.
    pub fn is_default(self) -> bool {
        self.milli == DEFAULT_AP_SPEED_MILLI
    }
}

impl std::fmt::Display for ApSpeed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (whole, fraction) = (self.milli / 1000, self.milli % 1000);
        if fraction == 0 {
            write!(f, "{whole}")
        } else {
            write!(f, "{}", format!("{whole}.{fraction:03}").trim_end_matches('0'))
        }
    }
}
/// The MCU is stepped every 2 ms of AP time unless AP bytes are waiting.
const PEER_QUANTUM: u64 = 48_000;
/// Wall-clock pacing settles in batches of at least 20 ms of AP time.
const PACE_QUANTUM: u64 = 480_000;
/// MCU ticks (72 MHz) the board firmware runs before the AP opens the link.
const MCU_BOOT: u64 = 180_000_000;
const CLEAN_AT: u64 = 120 * HZ;
const SCAN_PERIOD: u64 = 960_000;
const POSE_PERIOD: u64 = 4_800_000;
/// Turntable speed the ray source in `lidar` sweeps at.
const LDS_NOMINAL_RPM: f64 = 300.0;
// The motor constants are estimates, not measurements of the S50 part. They
// are chosen so that the kernel's regulator, which may hold PH0 high for 40 %
// to 99 % of the period, finds 300 rpm inside that range.
/// Share of the period PH0 must be high before the table turns at all.
const LDS_STALL_DRIVE: f64 = 0.25;
/// Steady speed per unit of drive above the stall share: 300 rpm at 70 %.
const LDS_RPM_PER_DRIVE: f64 = LDS_NOMINAL_RPM / (0.70 - LDS_STALL_DRIVE);
/// Time constant of the table and its belt, in seconds.
const LDS_SPIN_SECONDS: f64 = 0.8;
/// Below this speed the scanner sends nothing.
const LDS_DATA_RPM: f64 = 60.0;
/// Within this share of the nominal speed every slot of the sweep is sent.
const LDS_LOCK: f64 = 0.02;
const RAM: u32 = 0x4000_0000;
const RAM_SIZE: usize = 512 << 20;
/// Kernel virtual address of the first RAM byte.
const LOWMEM: u32 = 0xc000_0000;
const WFI: [u8; 4] = [0x03, 0xf0, 0x20, 0xe3];
const KEY_MS: u32 = 250;

pub(super) struct Config {
    pub robot: crate::robot::BoardRobot,
    pub nodes: crate::nodes::Selection,
    /// Directory holding Image, diag.Image, params, fex.bin, flat.cpio and app/start.
    pub root: PathBuf,
    /// Raw ARM Image linked for this board, used as supplied.
    pub kernel: Option<PathBuf>,
    pub firmware: PathBuf,
    /// The complete lidar command, including optional scene members.
    pub scene: String,
    /// Headless override. The app supplies the field in the command.
    pub magnetic_field_ut: Option<crate::scene::MagneticField>,
    pub unicorn_lib: PathBuf,
    pub shim_dir: PathBuf,
    /// The `unicorn-worker` executable; found next to this one when `None`.
    pub worker: Option<PathBuf>,
    /// Absolute virtual duration. `None` runs until `quit`.
    pub seconds: Option<f64>,
    /// Press Start/Clean at 120 s and check the service milestones at the end.
    pub auto_clean: bool,
    /// Never let committed AP time run ahead of the wall clock.
    pub realtime: bool,
    /// Run the MCU beside the AP instead of in turns with it.
    pub parallel: bool,
    /// Send the MCU's UART, SPI and GPIO events out from its first tick.
    pub trace: bool,
    /// Write the duty applied to each physics span, with the pose after it,
    /// to stderr (`--trace-duty`).
    pub trace_duty: bool,
    /// Guest code per slice (`--ap-speed`); the default is N = 4.
    pub ap_speed: ApSpeed,
    /// Start the robot's Linux with the phone app's "Map saving" setting on
    /// (`--map-saving`). Off leaves the boot exactly as it was.
    pub map_saving: bool,
}

fn say(out: &mut dyn Write, text: impl Into<String>) -> Result<(), String> {
    // One write per line: the observer may be a callback into another runtime.
    let mut line = text.into();
    line.push('\n');
    out.write_all(line.as_bytes()).map_err(|e| e.to_string())
}

fn asset(root: &Path, name: &str) -> Result<Vec<u8>, String> {
    std::fs::read(root.join(name)).map_err(|e| format!("cannot read {name}: {e}"))
}

// The old host's own two-instruction diagnostic stub. Never write it into
// guest memory. The diagnostic copy must have it and the boot image must not.
const PROBE: usize = 0xc076_c614 - 0xc000_8000;
const DIAGNOSTIC_STUB: [u8; 8] = 0xe12f_ff1e_e3e0_0012u64.to_le_bytes();

fn check_stock_image(image: &[u8], diagnostic: &[u8]) -> Result<(), String> {
    let end = PROBE + DIAGNOSTIC_STUB.len();
    if image.len() < end || diagnostic.len() != image.len()
        || diagnostic[PROBE..end] != DIAGNOSTIC_STUB
        || image[..PROBE] != diagnostic[..PROBE] || image[end..] != diagnostic[end..]
    {
        return Err("kernel Image does not match the offline sun8i diagnostic build".into());
    }
    if image[PROBE..end] == DIAGNOSTIC_STUB {
        return Err("kernel Image contains the ARISC diagnostic stub; supply the original Image".into());
    }
    Ok(())
}

/// Digest of the exact byte buffer handed to the emulator, including the
/// probe slot. Use the platform SHA-256 implementation on each host.
fn image_sha256(image: &[u8]) -> Result<String, String> {
    let len = u32::try_from(image.len()).map_err(|_| "image too large")?;
    let mut digest = [0u8; 32];
    #[cfg(target_os = "macos")]
    {
        extern "C" {
            fn CC_SHA256(data: *const std::ffi::c_void, len: u32, digest: *mut u8) -> *mut u8;
        }
        // SAFETY: input and 32-byte output stay live for the call.
        if unsafe { CC_SHA256(image.as_ptr().cast(), len, digest.as_mut_ptr()) }.is_null() {
            return Err("SHA-256 unavailable".into());
        }
    }
    #[cfg(target_os = "linux")]
    {
        #[link(name = "crypto")]
        extern "C" {
            fn SHA256(data: *const u8, len: usize, digest: *mut u8) -> *mut u8;
        }
        // SAFETY: OpenSSL reads the borrowed slice and writes a 32-byte digest.
        if unsafe { SHA256(image.as_ptr(), len as usize, digest.as_mut_ptr()) }.is_null() {
            return Err("SHA-256 unavailable".into());
        }
    }
    #[cfg(windows)]
    {
        use windows_sys::Win32::Security::Cryptography::{BCryptHash, BCRYPT_SHA256_ALG_HANDLE};
        // Windows 10+ CNG pseudo-handle, unkeyed digest, no allocation.
        let status = unsafe {
            BCryptHash(BCRYPT_SHA256_ALG_HANDLE, std::ptr::null(), 0, image.as_ptr(), len,
                       digest.as_mut_ptr(), digest.len() as u32)
        };
        if status < 0 {
            return Err(format!("BCryptHash SHA-256 failed ({status:#x})"));
        }
    }
    Ok(digest.iter().map(|b| format!("{b:02x}")).collect())
}

fn input_banner(out: &mut dyn Write, digest: &str, custom: bool, world: compass::WorldField) -> Result<(), String> {
    let source = if custom { "option" } else { "default" };
    say(out, format!("Raw Image sha256={digest} source={source} · FEX · ATAGS · initramfs"))?;
    say(out, world.banner())
}

fn kernel(config: &Config) -> Result<Vec<u8>, String> {
    let image = match &config.kernel {
        Some(path) => std::fs::read(path).map_err(|e| format!("cannot read the Linux image: {e}"))?,
        None => {
            let image = asset(&config.root, "Image")?;
            check_stock_image(&image, &asset(&config.root, "diag.Image")?)?;
            image
        }
    };
    if image.len() < 4 || image.len() > 0x0300_0000 - 0x8000 {
        return Err("invalid ARM Image length".into());
    }
    Ok(image)
}

/// Flattened device tree magic, as the first four bytes of the blob.
const DTB_MAGIC: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];

/// Write where the initramfs ended up into a device tree blob: the existing
/// `linux,initrd-start` and `linux,initrd-end` properties, one or two cells
/// each, are overwritten. Only the runner knows the length once `/init` has
/// been replaced.
fn set_initrd_range(dtb: &mut [u8], start: u32, len: u32) -> Result<(), String> {
    const BEGIN_NODE: u32 = 1;
    const END_NODE: u32 = 2;
    const PROP: u32 = 3;
    const NOP: u32 = 4;
    let bad = || "invalid device tree".to_string();
    let word = |d: &[u8], at: usize| -> Result<u32, String> {
        let bytes = d.get(at..at + 4).ok_or_else(bad)?;
        Ok(u32::from_be_bytes(bytes.try_into().expect("four bytes")))
    };
    let mut at = word(dtb, 8)? as usize;
    let strings = word(dtb, 12)? as usize;
    let mut written = 0;
    loop {
        let token = word(dtb, at)?;
        at += 4;
        match token {
            BEGIN_NODE => {
                let name = dtb.get(at..).ok_or_else(bad)?;
                let end = name.iter().position(|&b| b == 0).ok_or_else(bad)?;
                at += (end + 4) & !3;
            }
            END_NODE | NOP => {}
            PROP => {
                let size = word(dtb, at)? as usize;
                let offset = strings + word(dtb, at + 4)? as usize;
                let data = at + 8;
                let name = dtb.get(offset..).ok_or_else(bad)?;
                let end = name.iter().position(|&b| b == 0).ok_or_else(bad)?;
                let value = match &name[..end] {
                    b"linux,initrd-start" => Some(start),
                    b"linux,initrd-end" => Some(start.checked_add(len).ok_or_else(bad)?),
                    _ => None,
                };
                if let Some(value) = value {
                    let target = dtb.get_mut(data..data + size).ok_or_else(bad)?;
                    match size {
                        4 => target.copy_from_slice(&value.to_be_bytes()),
                        8 => target.copy_from_slice(&u64::from(value).to_be_bytes()),
                        _ => return Err(bad()),
                    }
                    written += 1;
                }
                at = data + ((size + 3) & !3);
            }
            _ => break,
        }
    }
    if written != 2 {
        return Err("the device tree needs linux,initrd-start and linux,initrd-end in /chosen (any value)".into());
    }
    Ok(())
}

/// Replace `/init` in an uncompressed newc archive, leaving every other
/// member where it was.
fn initramfs(archive: &[u8], script: &[u8]) -> Result<Vec<u8>, String> {
    if script.is_empty() || script.len() > u32::MAX as usize {
        return Err("invalid init script length".into());
    }
    let field = |at: usize| -> Result<usize, String> {
        archive
            .get(at..at + 8)
            .and_then(|digits| std::str::from_utf8(digits).ok())
            .and_then(|digits| usize::from_str_radix(digits, 16).ok())
            .ok_or_else(|| "invalid newc header".to_string())
    };
    let mut offset = 0usize;
    while archive.get(offset..offset + 6) == Some(b"070701".as_slice()) {
        let names = offset + 110;
        let name_end = names + field(offset + 94)?;
        let name = name_end
            .checked_sub(1)
            .and_then(|end| archive.get(names..end))
            .ok_or("truncated newc name")?;
        let data = (name_end + 3) & !3;
        let end = (data + field(offset + 54)? + 3) & !3;
        if name == b"init" || name == b"./init" {
            let rest = archive.get(end..).ok_or("truncated newc member")?;
            let mut result = Vec::with_capacity(data + script.len() + 3 + rest.len());
            result.extend_from_slice(&archive[..data]);
            result[offset + 54..offset + 62]
                .copy_from_slice(format!("{:08x}", script.len()).as_bytes());
            result.extend_from_slice(script);
            result.resize((result.len() + 3) & !3, 0);
            result.extend_from_slice(rest);
            return Ok(result);
        }
        if name == b"TRAILER!!!" {
            break;
        }
        offset = end;
    }
    Err("missing /init in the local newc archive".into())
}

/// The boot script's line that makes the emulated data partition, and what
/// "Map saving" adds after it: the one-digit setting file the vendor's own
/// application writes when the phone app turns the setting on. The vendor
/// services read it when they start, so it has to be there before them.
const DATA_MOUNT: &str = "mount -t tmpfs tmpfs /mnt/data";
const MAP_SAVING_SEED: &str = "mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\n";

/// The boot script with "Map saving" placed on the fresh data partition.
fn seed_map_saving(script: &[u8]) -> Result<Vec<u8>, String> {
    let text = String::from_utf8_lossy(script);
    let mut at = 0;
    for line in text.split_inclusive('\n') {
        at += line.len();
        if line.trim() == DATA_MOUNT && line.ends_with('\n') {
            let mut seeded = script[..at].to_vec();
            seeded.extend_from_slice(MAP_SAVING_SEED.as_bytes());
            seeded.extend_from_slice(&script[at..]);
            return Ok(seeded);
        }
    }
    Err(format!("Map saving: the boot script app/start has no line \"{DATA_MOUNT}\""))
}

/// Text of one serial line: colour sequences removed, control bytes replaced.
fn printable(raw: &[u8]) -> String {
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

fn follows(line: &str, first: &str, second: &str) -> bool {
    line.find(first).is_some_and(|at| line[at + first.len()..].contains(second))
}

/// Console lines that mark boot and service progress. They are repeated
/// without the `UART0` prefix so that checks can match them exactly.
fn milestone_line(line: &str) -> bool {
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

/// MCU console lines that are safe to show: status words only, nothing that
/// could carry keys, identifiers or raw addresses.
fn safe_mcu(line: &str) -> bool {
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

/// The AP side of ttyS2: what has crossed the link and how far the two
/// clocks have been committed.
#[derive(Default)]
struct Link {
    /// MCU bytes waiting for room in the UART2 receive FIFO.
    queue: VecDeque<(u64, u8)>,
    /// Processor nodes may poll DR more often than one character takes.
    /// Keep the register trace intact, but serialize arrival at the AP.
    /// None preserves the original emulator-to-emulator schedule.
    wire: Option<u64>,
    /// Partial MCU USART1 line.
    console: Vec<u8>,
    /// AP tick the MCU has been stepped to. `None` until the link opens.
    last: Option<u64>,
    ap_epoch: u64,
    mcu_epoch: u64,
    mcu_ticks: u64,
    sync_gap_us: f64,
    sync_peak_us: f64,
    tx: u64,
    rx: u64,
    replies: u64,
    reports: u64,
    startup: u64,
    resets: u64,
    inactive: u64,
    booting: bool,
    led_tick: u64,
}

impl Link {
    fn next_byte(&mut self) -> Option<u8> {
        if self.queue.front()?.0 > self.mcu_ticks { return None; }
        self.queue.pop_front().map(|(_, byte)| byte)
    }

    /// Elapsed AP time against acknowledged MCU time, excluding the MCU's
    /// own boot before the link opened.
    fn sample_sync(&mut self, now: u64) -> f64 {
        if self.last.is_some() {
            let ap = i128::from(now - self.ap_epoch) * 3;
            let mcu = i128::from(self.mcu_ticks) - i128::from(self.mcu_epoch);
            self.sync_gap_us = (ap - mcu).abs() as f64 / 72.0;
            self.sync_peak_us = self.sync_peak_us.max(self.sync_gap_us);
        }
        self.sync_gap_us
    }

    /// Bookkeeping common to every MCU reply.
    fn note(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        self.mcu_ticks = frame.ticks;
        self.inactive = frame.rx_inactive;
        for (tick, source) in &frame.resets {
            self.resets += 1;
            self.booting = true;
            say(out, format!(
                "MCU_RESET {source} t_mcu={:.6}s count={}",
                *tick as f64 / 72e6,
                self.resets
            ))?;
        }
        if self.booting && frame.ready {
            self.booting = false;
            say(out, format!(
                "MCU_READY_AFTER_RESET t_mcu={:.6}s UART2_RX_inactive={}",
                frame.ticks as f64 / 72e6,
                self.inactive
            ))?;
        }
        Ok(())
    }

    fn relay(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        for event in frame.events.iter().filter(|event| event[1] == 1) {
            let byte = event[2] as u8;
            if byte != b'\n' {
                self.console.push(byte);
                if self.console.len() < 4096 {
                    continue;
                }
            }
            let text = String::from_utf8_lossy(&self.console).trim().to_owned();
            self.console.clear();
            if !text.is_empty() && safe_mcu(&text) {
                say(out, format!("STM32 {text}"))?;
            }
        }
        Ok(())
    }

    /// Show the MCU console and queue its UART2 bytes for the AP.
    fn receive(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        self.relay(frame, out)?;
        for event in frame.events.iter().filter(|event| event[1] == 2) {
            let due = if let Some(free) = &mut self.wire {
                *free = (*free).max(event[0]) + crate::CHAR_TICKS;
                *free
            } else { 0 };
            self.queue.push_back((due, event[2] as u8));
            self.rx += 1;
        }
        Ok(())
    }
}

/// One LDS frame: four bearings of the slot the first ray falls in, stamped
/// with the turntable speed in 1/64 rpm.
fn encode_lds(four: &[RaySample], rpm: f64) -> [u8; 22] {
    let slot = (four[0].bin / 4 % 90) as usize;
    let mut frame = [0u8; 22];
    frame[0] = 250;
    frame[1] = 160 + slot as u8;
    let speed = (rpm * 64.0).round().clamp(0.0, 65535.0) as u16;
    frame[2..4].copy_from_slice(&speed.to_le_bytes());
    for i in 0..4 {
        let bearing = (slot * 4 + i) as u64;
        let sample = four.iter().rev().find(|ray| ray.bin == bearing);
        let mm = sample.map_or(0.0, |ray| (ray.distance * 1000.0).round_ties_even());
        let (distance, strength) = if sample.is_some_and(|ray| ray.blocked) {
            // S50 cover: nominal invalid code 32, no warning and no strength.
            // The low bits never enter the world or SIL as a 32 mm target.
            (0x8000 | 32, 0)
        } else if mm > 0.0 && mm < 16384.0 {
            (mm as u16, 120u16)
        } else {
            (0x8000, 0)
        };
        let at = 4 + i * 4;
        frame[at..at + 2].copy_from_slice(&distance.to_le_bytes());
        frame[at + 2..at + 4].copy_from_slice(&strength.to_le_bytes());
    }
    let sum = frame[..20].chunks_exact(2).fold(0u32, |sum, word| {
        2 * sum + u32::from(u16::from_le_bytes([word[0], word[1]]))
    });
    let check = (((sum & 32767) + (sum >> 15)) & 32767) as u16;
    frame[20..].copy_from_slice(&check.to_le_bytes());
    frame
}

/// MCU time between two batches of traced events: 20 ms at 72 MHz.
const TAP_PERIOD: u64 = 1_440_000;
const TAP_BATCH: usize = 512;

/// What the MCU does on its pins, for an observer: every byte on USART1 and
/// USART2, every SPI2 exchange, the IMU's data-ready line, the two wheel
/// encoders and the panel keys and bumper switches, as `[tick, channel, a, b]`
/// with the channel numbers of the MCU bench:
/// 1 USART1 TX byte, 2 USART2 TX byte, 3 USART2 RX byte, 4 SPI2 (MOSI, MISO),
/// 5 IMU data-ready level, 6 left encoder PE9 level, 7 right encoder PE11
/// level, 8 panel keys (mask: bit 0 Start/Clean, bit 1 Dock/Home, bit 2 Spot,
/// set while pressed), 9 bumper switches (mask: bit 0 left PD8, bit 1 right
/// PD10, set while pressed). Nothing is sent unless asked for, and the run does not depend on it.
#[derive(Default)]
struct Tap {
    on: bool,
    held: Vec<[u64; 4]>,
    flushed: u64,
}

impl Tap {
    /// Keeps the frame's events and words a batch once enough have gathered.
    fn take(&mut self, frame: &Frame) -> Option<String> {
        if !self.on {
            return None;
        }
        self.held.extend_from_slice(&frame.events);
        let due = frame.ticks.saturating_sub(self.flushed) >= TAP_PERIOD;
        if self.held.len() >= TAP_BATCH || due {
            return self.flush(frame.ticks);
        }
        None
    }

    fn flush(&mut self, now: u64) -> Option<String> {
        self.flushed = self.flushed.max(now);
        if self.held.is_empty() {
            return None;
        }
        let mut line = String::with_capacity(13 + self.held.len() * 22);
        line.push_str("MCU_EVENTS [");
        for (i, [tick, channel, a, b]) in self.held.drain(..).enumerate() {
            if i > 0 {
                line.push(',');
            }
            write!(line, "[{tick},{channel},{a},{b}]").unwrap();
        }
        line.push(']');
        Some(line)
    }
}

/// These run records are independent of tracing and of MCU link startup.
/// A terminal request uses the board's normal stop path so the in-flight
/// MCU interval is collected and we never issue another AP quantum.
fn board_notice(out: &mut dyn Write, event: &sim_ipc_proto::Event) -> Result<Option<String>, String> {
    let (tick, port, value) = (event.tick, event.port, event.value);
    let time = format!("ap_tick={tick} t_abs={:.9}s", tick as f64 / HZ as f64);
    match event.kind {
        ARISC_SERVICE => say(out, format!("ARISC_SERVICE {time} opcode={port:#04x} status={value}"))?,
        ARISC_OVERFLOW => say(out, format!("ARISC_OVERFLOW {time} queue={port} dropped={value:#x}"))?,
        GUEST_POWER => {
            let (source, action) = match (port, value) {
                (0x31, _) => ("AXP", "reset"),
                (0x32, _) => ("AXP", "power-off"),
                (0x19, _) => ("ARISC", "fake-power-off"),
                (0x58, 0) => ("ARISC", "power-off"),
                (0x58, 1) => ("ARISC", "IR-wait"),
                (0x58, 2) => ("ARISC", "reset"),
                _ => ("unknown", "power-transition"),
            };
            say(out, format!(
                "GUEST_POWER {time} source={source} command={port:#04x} value={value:#x} action={action} stopping"
            ))?;
            return Ok(Some(format!("guest requested {action} via {source} at AP tick {tick}")));
        }
        _ => {}
    }
    Ok(None)
}

/// AP time between two batches of traced Linux events: 20 ms at 24 MHz.
const LINUX_TAP_PERIOD: u64 = 480_000;
/// Most Linux events kept while the link to the MCU is not open yet.
const LINUX_TAP_HOLD: usize = 1 << 21;

/// The Linux side's peripheral events, for an observer, in the shape of the
/// MCU's events: `LINUX_EVENTS [[tick,channel,a,b],...]`, with `tick` in the
/// MCU's 72 MHz clock (the MCU events' own, see [`LinuxTap::lines`]) and the
/// channel numbers continuing those of [`Tap`]:
/// 10 UART0 TX byte, the console as the guest wrote it (`a` the byte, `b` 0);
/// 11 UART0 RX byte, what the observer's `uart0` command queued for the guest
/// (`a` the byte, `b` 0);
/// 12 scanner UART, the scanner's bytes handed to the guest's UART1 in one
/// burst: consecutive 0.5 ms slices of AP time, at most 255 bytes (`a` the
/// burst's first byte, `b` its byte count).
/// 13 TWI1 IRQ acknowledged (`a` status, `b` data register).
/// 14 DLDO output transition (`a` supply number, `b` millivolts or 0 for off).
/// Asked for with `trace on`, like the MCU's; nothing is recorded or printed
/// otherwise, and the run does not depend on it.
#[derive(Default)]
struct LinuxTap {
    on: bool,
    /// `[AP tick, channel, a, b]`, in the order they happened.
    held: Vec<[u64; 4]>,
    /// The open scanner burst: AP tick of its first byte, first byte, count,
    /// AP tick at which the slice of its last byte ends.
    burst: Option<(u64, u8, u64, u64)>,
    /// Newest MCU tick sent per channel, so that a channel never goes back.
    sent: [u64; 5],
    flushed: u64,
}

impl LinuxTap {
    fn peripheral(&mut self, event: &sim_ipc_proto::Event) {
        if self.on {
            let channel = match event.kind {
                TWI_ACK => 13,
                DLDO_MV => 14,
                _ => return,
            };
            self.hold([event.tick, channel, event.port.into(), event.value.into()]);
        }
    }

    fn hold(&mut self, event: [u64; 4]) {
        if self.held.len() < LINUX_TAP_HOLD {
            self.held.push(event);
        }
    }

    /// A UART0 byte: `rx` for what the guest received, else what it wrote.
    fn uart0(&mut self, rx: bool, ap: u64, byte: u8) {
        if self.on {
            self.hold([ap, 10 + u64::from(rx), u64::from(byte), 0]);
        }
    }

    /// A scanner byte handed to the guest in the slice of AP time that
    /// starts at `start` and lasts `step`.
    fn scanner(&mut self, start: u64, step: u64, byte: u8) {
        if !self.on {
            return;
        }
        if let Some((_, _, count, end)) = &mut self.burst {
            if *count < 255 && (*end == start || *end == start + step) {
                *count += 1;
                *end = start + step;
                return;
            }
        }
        self.close();
        self.burst = Some((start, byte, 1, start + step));
    }

    fn close(&mut self) {
        if let Some((at, first, count, _)) = self.burst.take() {
            self.hold([at, 12, u64::from(first), count]);
        }
    }

    /// The lines to send, at most [`TAP_BATCH`] events each. `clock` is the
    /// link's `(AP tick, MCU tick)` pair of one instant, once the link is
    /// open: until then nothing can be put on the MCU's clock and everything
    /// waits. An AP instant is the MCU's `mcu + 3 (ap - ap_epoch)`; what
    /// happened before the MCU existed (Linux boots first) comes out as tick
    /// 0. `now` is the AP time; an open burst waits until a whole slice has
    /// passed without a byte, unless `force`. Without `force`, nothing is
    /// sent before a batch or the period is due.
    fn lines(&mut self, clock: Option<(u64, u64)>, now: u64, force: bool) -> Vec<String> {
        let Some((ap_epoch, mcu_epoch)) = clock.filter(|_| self.on) else { return Vec::new() };
        if self.burst.is_some_and(|(.., end)| force || now > end + 2 * QUANTUM) {
            self.close();
        }
        if !force && self.held.len() < TAP_BATCH && now.saturating_sub(self.flushed) < LINUX_TAP_PERIOD {
            return Vec::new();
        }
        self.flushed = self.flushed.max(now);
        let mut lines = Vec::new();
        let held = std::mem::take(&mut self.held);
        for chunk in held.chunks(TAP_BATCH) {
            let mut line = String::with_capacity(14 + chunk.len() * 22);
            line.push_str("LINUX_EVENTS [");
            for (i, &[ap, channel, a, b]) in chunk.iter().enumerate() {
                let mcu = i128::from(mcu_epoch) + 3 * (i128::from(ap) - i128::from(ap_epoch));
                let slot = &mut self.sent[channel as usize - 10];
                *slot = (*slot).max(mcu.max(0) as u64);
                if i > 0 {
                    line.push(',');
                }
                write!(line, "[{},{channel},{a},{b}]", *slot).unwrap();
            }
            line.push(']');
            lines.push(line);
        }
        lines
    }
}

/// A scheduled change to the world.
struct Fault {
    /// None once applied: what remains is the end of its duration.
    id: Option<u64>,
    /// AP ticks.
    at: u64,
    spec: crate::session::FaultSpec,
}

impl Fault {
    fn parse(words: &[&str]) -> Option<Self> {
        use crate::session::{FaultSpec, FaultTarget, FaultValue, VirtualDuration};
        let [id, at, duration, kind, target, active, values @ ..] = words else { return None };
        let optional = |w: &str| if w == "-" { Some(None) } else { w.parse::<u64>().ok().map(Some) };
        let mut parameters = vec![("active".to_string(), FaultValue::Boolean(*active == "on"))];
        for value in values {
            let (name, number) = value.split_once('=')?;
            parameters.push((name.into(), FaultValue::Number(number.parse().ok()?)));
        }
        let spec = FaultSpec {
            kind: (*kind).into(),
            target: FaultTarget::ModelPart((*target).into()),
            parameters,
            duration: optional(duration)?.map(VirtualDuration),
        };
        crate::disturb::Disturbance::from_spec(&spec, false).ok()?;
        Some(Self { id: Some(id.parse().ok()?), at: optional(at)?.map_or(0, |ns| (u128::from(ns) * 3 / 125) as u64), spec })
    }
}

/// The scanner's turntable. Linux drives its motor through PWM0 on PH0 and
/// regulates it from the speed stamped into every frame, so the stamp has to
/// follow the drive or the regulator never settles.
pub(crate) struct Spindle {
    pub(crate) rpm: f64,
    /// PH0 carried the PWM signal at the last update.
    pub(crate) driven: bool,
    drive: f64,
    /// Frame slots (4 degrees) turned since the last frame went out.
    turned: f64,
    at: u64,
}

impl Spindle {
    pub(crate) fn new() -> Self {
        Self { rpm: 0.0, driven: false, drive: 0.0, turned: 0.0, at: 0 }
    }

    /// Moves the table to `now`. The drive seen at the last update held until
    /// now; `drive`, the share of the period PH0 is high, holds from here on.
    pub(crate) fn advance(&mut self, now: u64, drive: Option<f64>) {
        let elapsed = now.saturating_sub(self.at) as f64 / HZ as f64;
        let goal = (self.drive - LDS_STALL_DRIVE).max(0.0) * LDS_RPM_PER_DRIVE;
        self.rpm = goal + (self.rpm - goal) * (-elapsed / LDS_SPIN_SECONDS).exp();
        if goal == 0.0 && self.rpm < 1.0 {
            self.rpm = 0.0;
        }
        self.at = now;
        self.driven = drive.is_some();
        self.drive = drive.unwrap_or(0.0);
    }

    fn scanning(&self) -> bool {
        self.rpm >= LDS_DATA_RPM
    }

    /// One slot of the reference sweep went by. True when the table reached
    /// its next frame in that time; a slower table sends fewer frames. Only
    /// for a ray source that always sweeps at the nominal rate, that is, one
    /// that was never given the table (see `Scene::tabled`).
    fn frame_due(&mut self) -> bool {
        let share = self.rpm / LDS_NOMINAL_RPM;
        if (share - 1.0).abs() <= LDS_LOCK {
            self.turned = 0.0;
            return true;
        }
        self.turned += share;
        if self.turned < 1.0 {
            return false;
        }
        // The ray source cannot supply more than its own sweep.
        self.turned = (self.turned - 1.0).min(1.0);
        true
    }
}

/// The scanner as the AP and the observer see it.
struct Scene {
    spindle: Spindle,
    /// The sweep reached a slot boundary since the table came up to speed.
    aligned: bool,
    /// The ray source was given the table (`table`): its rays already arrive
    /// at the table's speed, so every complete slot is a frame and
    /// `Spindle::frame_due` must not thin them a second time.
    tabled: bool,
    /// The log has the scanner's state; the first line says that it stands.
    told: bool,
    next_speed: u64,
    /// Rays not yet grouped into a frame.
    rays: Vec<RaySample>,
    /// Encoded frames waiting for room in the UART1 receive FIFO.
    frames: VecDeque<u8>,
    /// Newest ray per bearing since the last observer update.
    scan: BTreeMap<u64, RaySample>,
    next_scan: u64,
    next_pose: u64,
    pose_rays: u64,
    sent: u64,
    skipped: u64,
    /// Keep the MCU ticks of the rays of every frame sent (slam recording).
    keep_ticks: bool,
    sent_ticks: Vec<[u64; 4]>,
}

impl Scene {
    fn new() -> Self {
        Self {
            spindle: Spindle::new(),
            aligned: false,
            tabled: false,
            told: false,
            next_speed: 0,
            rays: Vec::new(),
            frames: VecDeque::new(),
            scan: BTreeMap::new(),
            next_scan: SCAN_PERIOD,
            next_pose: POSE_PERIOD,
            pose_rays: 0,
            sent: 0,
            skipped: 0,
            keep_ticks: false,
            sent_ticks: Vec::new(),
        }
    }

    /// The turntable as of the last `spin`, as handed to the ray source.
    fn table(&mut self) -> Table {
        self.tabled = true;
        Table { driven: self.spindle.driven, rpm: self.spindle.rpm }
    }

    /// Moves the turntable to `now` and words what changed, for the log.
    fn spin(&mut self, now: u64, drive: Option<f64>) -> Vec<String> {
        let (driven, scanning) = (self.spindle.driven, self.spindle.scanning());
        self.spindle.advance(now, drive);
        let at = now as f64 / HZ as f64;
        let rpm = self.spindle.rpm;
        let mut lines = Vec::new();
        if !self.told {
            self.told = true;
            if !self.spindle.scanning() {
                lines.push(format!("LDS_DATA off t={at:.3} rpm={rpm:.1}"));
            }
        }
        if self.spindle.driven != driven {
            lines.push(if driven {
                format!("LDS_MOTOR off t={at:.3} rpm={rpm:.1}")
            } else {
                format!("LDS_MOTOR on t={at:.3} drive={:.3}", self.spindle.drive)
            });
        }
        if self.spindle.scanning() != scanning {
            let state = if scanning { "off" } else { "on" };
            lines.push(format!("LDS_DATA {state} t={at:.3} rpm={rpm:.1}"));
            self.next_speed = now;
        }
        if self.spindle.scanning() && now >= self.next_speed {
            self.next_speed = (now / HZ + 1) * HZ;
            lines.push(format!(
                "LDS_SPEED t={at:.3} rpm={rpm:.2} drive={:.4} sent={} skipped={}",
                self.spindle.drive, self.sent, self.skipped
            ));
        }
        lines
    }

    fn ingest(&mut self, rays: &[RaySample], receiving: bool) {
        if !self.spindle.scanning() {
            // The laser sweeps nothing: no frames, and no rays for the observer.
            self.rays.clear();
            self.aligned = false;
            return;
        }
        for &ray in rays {
            self.pose_rays += 1;
            // A sweep that comes up mid-slot starts its frames at the next slot.
            self.aligned |= ray.bin % 4 == 0;
            if self.aligned {
                self.rays.push(ray);
            }
            if ray.bin < 360 {
                let newest = self.scan.entry(ray.bin).or_insert(ray);
                if ray.tick >= newest.tick {
                    *newest = ray;
                }
            }
        }
        let rpm = self.spindle.rpm;
        let mut groups = self.rays.chunks_exact(4);
        for four in &mut groups {
            if (self.tabled || self.spindle.frame_due()) && receiving {
                self.frames.extend(encode_lds(four, rpm));
                if self.keep_ticks {
                    self.sent_ticks.push(std::array::from_fn(|i| four[i].tick));
                }
                self.sent += 1;
            } else {
                self.skipped += 1;
            }
        }
        let rest = groups.remainder().to_vec();
        self.rays = rest;
    }

    /// Observer rays in acquisition order, including across the wrap.
    fn take_scan(&mut self) -> String {
        let mut rays: Vec<&RaySample> = self.scan.values().collect();
        rays.sort_by_key(|ray| ray.tick);
        let mut text = String::from("SCAN_RAYS [");
        for (i, ray) in rays.iter().enumerate() {
            if i != 0 {
                text.push(',');
            }
            let _ = write!(
                text,
                "[{},{},{:.8},{:.8},{:.8},{:.8},{}]",
                ray.tick, ray.bin, ray.origin[0], ray.origin[1], ray.end[0], ray.end[1],
                ray.distance
            );
        }
        text.push(']');
        self.scan.clear();
        text
    }
}

const MILESTONES: [&str; 9] = [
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

fn hex_bytes(words: &[&str]) -> Option<Vec<u8>> {
    let digits: String = words.concat();
    if digits.is_empty() || digits.len() % 2 != 0 || !digits.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    (0..digits.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&digits[i..i + 2], 16).ok())
        .collect()
}

fn python_bool(value: bool) -> &'static str {
    if value {
        "True"
    } else {
        "False"
    }
}

/// `S50_MAP_DUMP=DIR` writes the application's shared maps to DIR every
/// `S50_MAP_EVERY` (default 30) virtual seconds. For checking the map
/// channel; the run itself does not depend on it.
/// `S50_KLOG_GREP=TEXT` prints, once the AP clock reaches `S50_KLOG_AT`
/// seconds (default 2), every line of guest RAM that contains TEXT as a
/// `KLOG` line: a way to read kernel messages the console's log level hides,
/// such as the delay-loop calibration, from the kernel's log buffer. Format
/// strings (lines with `%`) and lines with control bytes are left out.
/// Reads RAM only, between quanta; the run does not depend on it.
struct KlogGrep {
    pattern: Vec<u8>,
    at: u64,
}

impl KlogGrep {
    fn from_env() -> Option<Self> {
        let pattern = std::env::var("S50_KLOG_GREP").ok().filter(|p| !p.is_empty())?.into_bytes();
        let seconds = std::env::var("S50_KLOG_AT").ok().and_then(|s| s.parse::<f64>().ok()).unwrap_or(2.0);
        Some(Self { pattern, at: (seconds.max(0.0) * HZ as f64) as u64 })
    }

    fn lines(&self, ram: &[u8]) -> Vec<String> {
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

struct MapDump {
    dir: PathBuf,
    every: u64,
    next: u64,
}

impl MapDump {
    fn from_env() -> Option<Self> {
        let dir = PathBuf::from(std::env::var_os("S50_MAP_DUMP")?);
        let seconds = std::env::var("S50_MAP_EVERY").ok().and_then(|s| s.parse::<f64>().ok());
        let every = (seconds.filter(|s| *s >= 0.001).unwrap_or(30.0) * HZ as f64) as u64;
        Some(Self { dir, every, next: every })
    }
}

/// What a run prints beyond the lines of the reference runs. Kept apart from
/// [`Config`], which the session host fills field by field. All of it is off
/// unless asked for, so a run that asks for nothing prints what it always did.
#[derive(Clone, Debug, Default, PartialEq)]
pub(super) struct Publish {
    /// Print the robot's own map every this many virtual seconds
    /// (`--robot-map SECONDS`; the `robot-map` command changes it later).
    pub robot_map: Option<f64>,
    /// Write the slam-record file at this path (`--record-slam`), with the
    /// base name of the scene file for its header.
    pub record_slam: Option<(PathBuf, String)>,
    /// Print `SENSE` lines with the board's sensor view.
    pub board_view: bool,
    /// The pack's state of charge at time zero.
    pub battery_soc: Option<f64>,
}

/// `SECONDS` (0.1 to 3600) or `off`, for `--robot-map` and `robot-map`.
pub(super) fn robot_map_period(text: &str) -> Result<Option<f64>, String> {
    if text == "off" {
        return Ok(None);
    }
    match text.parse::<f64>() {
        Ok(seconds) if (0.1..=3600.0).contains(&seconds) => Ok(Some(seconds)),
        _ => Err("robot-map SECONDS (0.1 to 3600) or off".into()),
    }
}

/// Side of the OEM application's square occupancy grid, in cells of 50 mm.
const GRID: usize = 1024;
/// Offset of the path in `SharedMapInfo`; four bytes per point.
const INFO_PATH: usize = 0x1c;
/// The room segmentation in `SharedMapInfo`: a validity byte, and a plane of
/// one byte per cell, laid out like the grid, the room number in its low five
/// bits (0: no room).
const ROOMS_VALID: usize = 0x31da0;
const ROOMS_PLANE: usize = 0x31db0;

/// The robot's own map on the run's output: the OEM application's grid and
/// the pose and path it believes in, read with [`Board::guest_map_or_miss`],
/// which runs no guest instruction. Every line is timed by the virtual clock
/// alone, so two runs print the same lines. Per period:
///
/// `ROBOT_MAP_STATUS t=<s> state=<ok|empty|none|unreadable>[ file=<name>
/// reason=<word>]`, only when it differs from the last one printed. `ok`:
/// the map is read and has known cells; `empty`: read, no known cell yet;
/// `none`: the application has not made the file yet; `unreadable`: the
/// file could not be read now, `reason` being the reader's word (`kernel`,
/// `ambiguous`, `busy`, `swapped`, `corrupt`), or `size` for a file of the
/// wrong length. In a `none` or `unreadable` period nothing else is printed.
/// After `empty` a reader drops its grid, after `none` everything; after
/// `unreadable` it keeps what it has.
///
/// `ROBOT_MAP_GRID t=<s> x=<x0> y=<y0> w=<w> h=<h> cell_mm=50 size=1024
/// walls=<n> free=<n> rle=<base64>`, when the grid differs from the last one
/// printed: the smallest box of the 1024 x 1024 grid that holds every known
/// cell, row by row from row y0 up, each row from column x0. Cell (i, j)
/// covers x_mm in [(i - 512) * 50, (i - 511) * 50) and y_mm likewise, the
/// frame of the pose and the path. `rle` is standard base64 (padded) of one
/// byte per run of equal cells: the class in the top two bits (0 unknown,
/// 1 wall, 2 free, 3 any other value), the length minus one in the low six.
/// A run is 1 to 64 cells, a longer one takes several bytes, and runs go on
/// across rows. `walls` and `free` count those cells, as a check.
///
/// `ROBOT_MAP_ROOMS t=<s> x=<x0> y=<y0> w=<w> h=<h> cell_mm=50 size=1024
/// rooms=<n> cells=<n> rle=<base64>`, only while the application marks its
/// room segmentation valid, and when it differs from the last one printed.
/// The box holds every floor cell with a room number, in the grid's frame.
/// `rle` is standard base64 of two bytes per run of equal cells, row by row:
/// the room number (1 to 31, 0 none) and the length minus one. Cells the grid
/// holds unknown or wall carry 0. `rooms` counts the different numbers and
/// `cells` the cells that have one, as a check. When a segmentation that was
/// printed stops being valid: `ROBOT_MAP_ROOMS t=<s> rooms=0`. A run without
/// rooms prints none of these.
///
/// `ROBOT_MAP_POSE t=<s> valid=<0|1> x_mm=<i> y_mm=<i> yaw=<rad> path=<n>`:
/// the pose the application believes, in its map frame, and the number of
/// points in its path.
///
/// `ROBOT_MAP_PATH t=<s> from=<a> to=<b> pts=<x,y;x,y;...>`, when the path
/// changed: its points a..b, in millimetres. If the points before a are the
/// ones printed so far, a is how many there were; otherwise a is 0 and the
/// points replace all earlier ones (so also when the path got shorter). A
/// nonzero a that is not the reader's own count means a line was missed.
struct RobotMap {
    every: u64,
    next: u64,
    /// The words of the last status printed.
    status: String,
    /// The box and runs of the last grid printed.
    grid: String,
    /// The path points printed so far, as the file holds them.
    path: Vec<u8>,
    /// The words of the rooms last printed; empty while there are none.
    rooms: String,
}

/// Host time spent publishing the robot's map. Diagnostic only.
#[derive(Default)]
struct PublishCost {
    count: u64,
    total: Duration,
    peak: Duration,
}

impl RobotMap {
    fn new(seconds: f64, now: u64) -> Self {
        let every = ((seconds * HZ as f64) as u64).max(1);
        let next = (now / every + 1) * every;
        Self { every, next, status: String::new(), grid: String::new(), path: Vec::new(), rooms: String::new() }
    }

    /// The lines of one period. `read` is the grid and the pose file, or the
    /// name of the file that could not be read and the reader's word.
    fn lines(&mut self, at: f64, read: Result<(Vec<u8>, Vec<u8>), (&str, &str)>) -> Vec<String> {
        let mut lines = Vec::new();
        let mut status = |words: String, lines: &mut Vec<String>| {
            if words != self.status {
                lines.push(format!("ROBOT_MAP_STATUS t={at:.3} {words}"));
                self.status = words;
            }
        };
        let (grid, info) = match read {
            Ok((grid, info)) if grid.len() == GRID * GRID && info.len() >= INFO_PATH => (grid, info),
            Ok((grid, _)) => {
                let name = if grid.len() != GRID * GRID { "GridMap" } else { "SharedMapInfo" };
                status(format!("state=unreadable file={name} reason=size"), &mut lines);
                return lines;
            }
            Err((name, "absent")) => {
                status(format!("state=none file={name}"), &mut lines);
                self.grid.clear();
                self.path.clear();
                self.rooms.clear();
                return lines;
            }
            Err((name, word)) => {
                status(format!("state=unreadable file={name} reason={word}"), &mut lines);
                return lines;
            }
        };
        match encode_grid(&grid) {
            Some(cells) => {
                status("state=ok".into(), &mut lines);
                if cells != self.grid {
                    lines.push(format!("ROBOT_MAP_GRID t={at:.3} {cells}"));
                    self.grid = cells;
                }
            }
            None => {
                status("state=empty".into(), &mut lines);
                self.grid.clear();
                // A reader drops its rooms with the grid.
                self.rooms.clear();
            }
        }
        let segmented = info.get(ROOMS_VALID).is_some_and(|&valid| valid != 0);
        let rooms = info
            .get(ROOMS_PLANE..ROOMS_PLANE + GRID * GRID)
            .filter(|_| segmented)
            .and_then(|plane| encode_rooms(&grid, plane));
        match rooms {
            Some(words) if words != self.rooms => {
                lines.push(format!("ROBOT_MAP_ROOMS t={at:.3} {words}"));
                self.rooms = words;
            }
            None if !self.rooms.is_empty() => {
                lines.push(format!("ROBOT_MAP_ROOMS t={at:.3} rooms=0"));
                self.rooms.clear();
            }
            _ => {}
        }
        let half = |at: usize| i16::from_le_bytes([info[at], info[at + 1]]);
        let yaw = f32::from_le_bytes([info[8], info[9], info[10], info[11]]);
        let count = u32::from_le_bytes([info[0x18], info[0x19], info[0x1a], info[0x1b]]) as usize;
        let count = count.min((info.len() - INFO_PATH) / 4);
        lines.push(format!(
            "ROBOT_MAP_POSE t={at:.3} valid={} x_mm={} y_mm={} yaw={:.4} path={count}",
            u8::from(info[0] != 0),
            half(4),
            half(6),
            f64::from(yaw),
        ));
        let path = &info[INFO_PATH..INFO_PATH + 4 * count];
        if path != self.path.as_slice() {
            let from = if path.starts_with(&self.path) { self.path.len() / 4 } else { 0 };
            let mut line = format!("ROBOT_MAP_PATH t={at:.3} from={from} to={count} pts=");
            for (i, point) in path[4 * from..].chunks_exact(4).enumerate() {
                let x = i16::from_le_bytes([point[0], point[1]]);
                let y = i16::from_le_bytes([point[2], point[3]]);
                let _ = write!(line, "{}{x},{y}", if i == 0 { "" } else { ";" });
            }
            lines.push(line);
            self.path = path.to_vec();
        }
        lines
    }
}

/// The box of known cells of `grid` and its runs, as `ROBOT_MAP_GRID` words
/// them, or `None` while no cell is known.
fn encode_grid(grid: &[u8]) -> Option<String> {
    let (mut x0, mut x1, mut y0, mut y1) = (GRID, 0, GRID, 0);
    for (y, row) in grid.chunks_exact(GRID).enumerate() {
        if let (Some(first), Some(last)) = (row.iter().position(|&c| c != 0), row.iter().rposition(|&c| c != 0)) {
            (x0, x1, y0, y1) = (x0.min(first), x1.max(last), y0.min(y), y);
        }
    }
    if x0 == GRID {
        return None;
    }
    let (mut walls, mut free) = (0usize, 0usize);
    let mut runs = Vec::new();
    let mut run: Option<(u8, u8)> = None;
    for y in y0..=y1 {
        for &cell in &grid[y * GRID + x0..=y * GRID + x1] {
            let class = match cell {
                0 => 0u8,
                1 => 1,
                255 => 2,
                _ => 3,
            };
            walls += usize::from(class == 1);
            free += usize::from(class == 2);
            run = match run {
                Some((same, length)) if same == class && length < 64 => Some((same, length + 1)),
                _ => {
                    if let Some((kind, length)) = run {
                        runs.push(kind << 6 | (length - 1));
                    }
                    Some((class, 1))
                }
            };
        }
    }
    if let Some((kind, length)) = run {
        runs.push(kind << 6 | (length - 1));
    }
    Some(format!(
        "x={x0} y={y0} w={} h={} cell_mm=50 size={GRID} walls={walls} free={free} rle={}",
        x1 - x0 + 1,
        y1 - y0 + 1,
        base64(&runs)
    ))
}

/// The floor cells of `grid` that `plane` gives a room, as `ROBOT_MAP_ROOMS`
/// words them, or `None` while no floor cell has one.
fn encode_rooms(grid: &[u8], plane: &[u8]) -> Option<String> {
    let room = |i: usize| if grid[i] > 1 { plane[i] & 31 } else { 0 };
    let (mut x0, mut x1, mut y0, mut y1) = (GRID, 0, GRID, 0);
    let (mut seen, mut cells) = (0u32, 0usize);
    for i in 0..grid.len() {
        let id = room(i);
        if id != 0 {
            let (x, y) = (i % GRID, i / GRID);
            (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y);
            seen |= 1 << id;
            cells += 1;
        }
    }
    if cells == 0 {
        return None;
    }
    let mut runs = Vec::new();
    let mut run: Option<(u8, usize)> = None;
    for y in y0..=y1 {
        for x in x0..=x1 {
            let id = room(y * GRID + x);
            run = match run {
                Some((same, length)) if same == id && length < 256 => Some((same, length + 1)),
                _ => {
                    if let Some((id, length)) = run {
                        runs.extend([id, (length - 1) as u8]);
                    }
                    Some((id, 1))
                }
            };
        }
    }
    if let Some((id, length)) = run {
        runs.extend([id, (length - 1) as u8]);
    }
    Some(format!(
        "x={x0} y={y0} w={} h={} cell_mm=50 size={GRID} rooms={} cells={cells} rle={}",
        x1 - x0 + 1,
        y1 - y0 + 1,
        seen.count_ones(),
        base64(&runs)
    ))
}

/// Standard base64 with padding.
fn base64(bytes: &[u8]) -> String {
    const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut text = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let byte = |i: usize| u32::from(chunk.get(i).copied().unwrap_or(0));
        let n = byte(0) << 16 | byte(1) << 8 | byte(2);
        for i in 0..4 {
            text.push(if i <= chunk.len() { DIGITS[(n >> (18 - 6 * i)) as usize & 63] as char } else { '=' });
        }
    }
    text
}

/// The LDS wire format of this board addresses 360 samples per turn (90
/// slots of four, see `encode_lds`). A scanner with another count would fold
/// onto the same slots, so the board refuses such a model before it starts.
/// A model without a scanner has the reference 360 bins and passes.
fn check_scanner(sensor: &crate::lidar::Sensor, model: &str) -> Result<(), String> {
    if sensor.bins == 360 {
        return Ok(());
    }
    Err(format!(
        "the R16 board's LDS wire format addresses 360 samples per turn; model {model} has {}",
        sensor.bins
    ))
}

type Slam = Recorder<std::io::BufWriter<std::fs::File>>;

struct Board {
    image_sha256: String,
    /// The AP: CPU, timer and SoC peripherals in the worker process.
    soc: Processor,
    /// Code budget of a slice (`--ap-speed`); converts executed code to AP time.
    slice_bytes: i64,
    /// AP counter, as committed by this loop and returned by the worker.
    ticks: u64,
    /// Every byte the guest transmitted on UART2 and the MCU has not seen yet.
    ap_link: ApInputs,
    /// UART0 bytes the guest transmitted in the last quantum.
    console_out: VecDeque<u8>,
    /// Where the guest kernel keeps the application's shared maps.
    page_cache: PageCache,
    /// The guest helper's table, if the image runs `/mapx`.
    maps: Option<GuestMaps>,
    map_dump: Option<MapDump>,
    klog: Option<KlogGrep>,
    robot_map: Option<RobotMap>,
    robot_map_cost: PublishCost,
    /// Changes scheduled in AP ticks.
    faults: Vec<Fault>,
    /// Pause at the first slice at or after this AP tick.
    pause_at: Option<u64>,
    /// The board view's values as last printed.
    sensed: BTreeMap<&'static str, f64>,
    peer: Peer,
    link: Link,
    scene: Scene,
    compass: compass::Compass,
    trace_qmc: bool,
    auto_clean: bool,
    realtime: bool,
    target: Option<u64>,
    seconds: Option<f64>,
    /// Last 512 bytes the guest wrote to UART0.
    tail: VecDeque<u8>,
    /// Current UART0 line for the observer's console.
    echo: Vec<u8>,
    /// UART0 bytes the milestone scan has not seen yet.
    lines: Vec<u8>,
    milestones: u16,
    services: bool,
    /// Outcome of the automatic Start/Clean press, once it has happened.
    clean: Option<bool>,
    clean_error: Option<String>,
    stop: Option<String>,
    quit: bool,
    paused: Option<Instant>,
    tap: Tap,
    linux_tap: LinuxTap,
    slam: Option<Slam>,
    start: Instant,
    pace_ticks: u64,
    pace_wall: Instant,
    sleep_gap_peak_us: f64,
    parallel: bool,
    /// The MCU is running an interval whose reply has not been collected.
    flying: bool,
    /// Intervals started beside an AP slice, and how many carried AP bytes.
    launched: u64,
    fed: u64,
    /// Intervals the AP waited for after it had skipped idle time.
    caught_up: u64,
    /// Host time the AP thread spent waiting for the MCU, and the host time
    /// the MCU worked. Diagnostic only.
    waited: Duration,
    mcu_host: Duration,
}

impl Board {
    fn open(config: &Config, mut recorder: Option<crate::telemetry::Recorder>) -> Result<Self, String> {
        check_scanner(&config.robot.scanner(), &config.robot.name)?;
        let target = match config.seconds {
            Some(s) if !s.is_finite() || s < 0.0 || s > 1e9 => {
                return Err("invalid virtual duration".into());
            }
            Some(s) => Some((s * HZ as f64) as u64),
            None => None,
        };
        let world = compass::WorldField::resolve(&config.scene, config.magnetic_field_ut)?;
        let trace_qmc = recorder.as_ref().is_some_and(|r| r.extended());
        let (soc, compass, image_sha256) = if let Some(path) = config.nodes.ap.as_deref() {
            if config.auto_clean { return Err("a local AP has no OEM service schedule".into()); }
            let mut init = InitRequest::default();
            let compass = compass::Compass::new(&config.robot.model, &mut init, world)?;
            if let Some(recorder) = &mut recorder { recorder.qmc_sources(&init); }
            (Processor::local(path, &init)?, compass, String::new())
        } else {
            Self::open_linux(config, &mut recorder, world, trace_qmc)?
        };
        let peer = Peer::open_processor(&config.firmware, &config.nodes, config.robot.clone(),
            &config.scene, config.trace_duty, recorder)?;
        Self::with_processors(config, soc, peer, compass, image_sha256, target, trace_qmc)
    }

    fn open_linux(
        config: &Config, recorder: &mut Option<crate::telemetry::Recorder>,
        world: compass::WorldField, trace_qmc: bool,
    ) -> Result<(Processor, compass::Compass, String), String> {
        let image = kernel(config)?;
        let image_sha256 = image_sha256(&image)?;
        let mut params = asset(&config.root, "params")?;
        if !(52..0x7f00).contains(&params.len()) {
            return Err("invalid boot parameter block".into());
        }
        let fex = asset(&config.root, "fex.bin")?;
        if fex.len() > 0x0800_0000 - 0x0300_0000 {
            return Err("invalid FEX length".into());
        }
        let mut script = asset(&config.root, "app/start")?;
        if config.map_saving {
            script = seed_map_saving(&script)?;
        }
        let initrd = initramfs(&asset(&config.root, "flat.cpio")?, &script)?;
        if initrd.len() > RAM_SIZE - 0x0800_0000 {
            return Err("initramfs does not fit in RAM".into());
        }
        if params.starts_with(&DTB_MAGIC) {
            set_initrd_range(&mut params, RAM + 0x0800_0000, initrd.len() as u32)?;
        } else {
            params[48..52].copy_from_slice(&(initrd.len() as u32).to_le_bytes());
        }

        // Guest RAM is the worker's shared memory: load it directly.
        let program = super::r16_worker::locate(config.worker.as_deref())?;
        let mut soc = Soc::start(&WorkerConfig {
            trace_qmc,
            program,
            unicorn_lib: config.unicorn_lib.clone(),
            shim_dir: config.shim_dir.clone(),
            sid_file: config.root.join("sid16.bin").is_file().then(|| config.root.join("sid16.bin")),
        })?;
        soc.load_ram(0x8000, &image)?;
        soc.load_ram(0x100, &params)?;
        soc.load_ram(0x0300_0000, &fex)?;
        soc.load_ram(0x0800_0000, &initrd)?;
        let mut init = InitRequest {
            kernel_offset: 0x8000,
            kernel_len: image.len() as u64,
            cpsr: 0x1d3,
            r1: 0x1029,
            r2: RAM + 0x100,
            pc: RAM + 0x8000,
            slice_budget: config.ap_speed.slice_bytes() as u64,
            ..InitRequest::default()
        };
        let compass = compass::Compass::new(&config.robot.model, &mut init, world)?;
        if let Some(recorder) = recorder {
            recorder.qmc_sources(&init);
        }
        soc.init(&init)?;
        Ok((Processor::Linux(Box::new(soc)), compass, image_sha256))
    }

    fn with_processors(
        config: &Config, soc: Processor, peer: Peer, compass: compass::Compass,
        image_sha256: String, target: Option<u64>, trace_qmc: bool,
    ) -> Result<Self, String> {
        let now = Instant::now();
        Ok(Self {
            image_sha256,
            ticks: soc.status().ticks,
            slice_bytes: config.ap_speed.slice_bytes(),
            soc,
            ap_link: ApInputs::default(),
            console_out: VecDeque::new(),
            page_cache: PageCache::default(),
            maps: None,
            map_dump: if config.nodes.ap.is_none() { MapDump::from_env() } else { None },
            klog: if config.nodes.ap.is_none() { KlogGrep::from_env() } else { None },
            robot_map: None,
            robot_map_cost: PublishCost::default(),
            faults: Vec::new(),
            pause_at: None,
            sensed: BTreeMap::new(),
            peer,
            link: Link {
                wire: (config.nodes.ap.is_some() || config.nodes.mcu.is_some()).then_some(0),
                ..Link::default()
            },
            scene: Scene::new(),
            compass,
            trace_qmc,
            auto_clean: config.auto_clean,
            realtime: config.realtime,
            target,
            seconds: config.seconds,
            tail: VecDeque::with_capacity(512),
            echo: Vec::new(),
            lines: Vec::new(),
            milestones: 0,
            services: false,
            clean: None,
            clean_error: None,
            stop: None,
            quit: false,
            paused: None,
            tap: Tap { on: config.trace, ..Tap::default() },
            linux_tap: LinuxTap::default(),
            slam: None,
            start: now,
            pace_ticks: 0,
            pace_wall: now,
            sleep_gap_peak_us: 0.0,
            parallel: config.parallel,
            flying: false,
            launched: 0,
            fed: 0,
            caught_up: 0,
            waited: Duration::ZERO,
            mcu_host: Duration::ZERO,
        })
    }

    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn seconds_now(&self) -> f64 {
        self.ticks() as f64 / HZ as f64
    }

    /// The OEM application's shared map `name` (`GridMap`, `SharedMapInfo`,
    /// ...) as it is in guest RAM now, found through the guest kernel's page
    /// cache or, failing that, through the table of the guest helper if the
    /// image runs one. `None` before the application has made the file. Only
    /// called between engine runs; reads RAM only.
    fn guest_map(&mut self, name: &str) -> Option<Vec<u8>> {
        self.guest_map_or_miss(name).ok()
    }

    /// [`Self::guest_map`], or why the page cache had no copy when the
    /// helper's table had none either.
    fn guest_map_or_miss(&mut self, name: &str) -> Result<Vec<u8>, Miss> {
        let ram = self.soc.ram();
        let miss = match self.page_cache.read(ram, name) {
            Ok(bytes) => return Ok(bytes),
            Err(miss) => miss,
        };
        GuestMaps::refresh(&mut self.maps, ram).and_then(|maps| maps.read(ram, name)).ok_or(miss)
    }

    /// Prints the robot's map when a period of [`RobotMap`] has ended.
    fn publish_robot_map(&mut self, out: &mut dyn Write) -> Result<(), String> {
        if matches!(self.soc, Processor::Local(_)) { return Ok(()); }
        let now = self.ticks();
        let Some(map) = self.robot_map.as_mut().filter(|map| now >= map.next) else {
            return Ok(());
        };
        map.next = (now / map.every + 1) * map.every;
        let started = Instant::now();
        let read = match self.guest_map_or_miss("GridMap") {
            Err(miss) => Err(("GridMap", miss.word())),
            Ok(grid) => match self.guest_map_or_miss("SharedMapInfo") {
                Err(miss) => Err(("SharedMapInfo", miss.word())),
                Ok(info) => Ok((grid, info)),
            },
        };
        let Some(map) = self.robot_map.as_mut() else { return Ok(()) };
        for line in map.lines(now as f64 / HZ as f64, read) {
            say(out, line)?;
        }
        let cost = &mut self.robot_map_cost;
        let spent = started.elapsed();
        cost.count += 1;
        cost.total += spent;
        cost.peak = cost.peak.max(spent);
        Ok(())
    }

    /// Writes every map to the dump directory and words, per map, its size,
    /// inode, FNV-1a hash and where the pages were found. With the helper in
    /// the image, the walk's frames are checked against its table.
    fn dump_maps(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        let Some(dump) = self.map_dump.as_mut().filter(|dump| now >= dump.next) else {
            return Ok(());
        };
        dump.next = (now / dump.every + 1) * dump.every;
        let dir = dump.dir.clone();
        let at = now as f64 / HZ as f64;
        let started = Instant::now();
        let mut line = format!("MAP t={at:.3}");
        for name in NAMES {
            let bytes = self.guest_map(name);
            let ram = self.soc.ram();
            let walked = self.page_cache.walk(ram, name);
            let region = GuestMaps::refresh(&mut self.maps, ram).and_then(|maps| maps.region(name));
            let (inode, source) = match (&walked, region) {
                (Ok(walked), table) => {
                    let check = match table {
                        None => "",
                        Some(r) if (r.bytes, r.inode, &r.frames) == (walked.bytes, walked.inode, &walked.frames) => {
                            "=table"
                        }
                        Some(_) => "!=table",
                    };
                    let resident = walked.resident();
                    (walked.inode, format!("walk{check}:{resident}/{}", walked.frames.len()))
                }
                (Err(miss), Some(r)) => (r.inode, format!("table:walk-{}", miss.word())),
                (Err(miss), None) => (0, format!("walk-{}", miss.word())),
            };
            let Some(bytes) = bytes else {
                let _ = write!(line, " {name}=-:{source}");
                continue;
            };
            // FNV-1a, so that two logs show whether two runs saw the same map.
            let hash = bytes.iter().fold(0xcbf2_9ce4_8422_2325u64, |hash, &byte| {
                (hash ^ u64::from(byte)).wrapping_mul(0x0100_0000_01b3)
            });
            let _ = write!(line, " {name}={}@{inode}:{hash:016x}:{source}", bytes.len());
            let file = dir.join(format!("{name}-{:07.1}.bin", at));
            std::fs::write(&file, &bytes).map_err(|e| format!("{}: {e}", file.display()))?;
        }
        // The guest's own account at this exact virtual instant, as in `CORE`,
        // so that runs with and without the helper can be compared.
        let busy = self.soc.status().executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64;
        let idle = self.soc.status().idle as f64 / HZ as f64;
        let _ = write!(line, " busy={busy:.6} idle={idle:.6} host_us={}", started.elapsed().as_micros());
        say(out, line)
    }

    fn tail_has(&mut self, marker: &[u8]) -> bool {
        self.tail.make_contiguous().windows(marker.len()).any(|window| window == marker)
    }

    fn progress(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let gap = self.link.sample_sync(self.ticks());
        let status = self.soc.status();
        let ipc = &self.soc.stats();
        let line = format!(
            "CORE pc={:08X} virtual={:.3} wall={:.2} irq={} svc={} tx={} mcu={} tlv7={} \
             sync_gap_us={gap:.3} sync_peak_us={:.3} idle={:.3} busy={:.3} \
             ipc_quanta={} ipc_wait={:.3} ipc_worker={:.3} ipc_saturated={}",
            status.pc,
            self.ticks as f64 / HZ as f64,
            self.start.elapsed().as_secs_f64(),
            status.irq,
            status.exceptions[2],
            status.uart_tx[2],
            self.link.rx,
            self.link.reports,
            self.link.sync_peak_us,
            status.idle as f64 / HZ as f64,
            // Virtual seconds the guest CPU would need for the code it ran.
            status.executed as f64 * QUANTUM as f64 / self.slice_bytes as f64 / HZ as f64,
            // Host seconds waiting on the worker, and the worker's own share.
            ipc.quanta,
            ipc.wait.as_secs_f64(),
            ipc.worker.as_secs_f64(),
            ipc.saturated,
        );
        say(out, line)
    }

    /// Move what the guest wrote to UART0 into the observer's console.
    fn drain_uart0(&mut self, drained: bool, out: &mut dyn Write) -> Result<(), String> {
        if drained {
            say(out, "CONTROL_UART0 drained")?;
        }
        while let Some(byte) = self.console_out.pop_front() {
            if self.tail.len() == 512 {
                self.tail.pop_front();
            }
            self.tail.push_back(byte);
            self.lines.push(byte);
            if byte != b'\n' {
                self.echo.push(byte);
                if self.echo.len() < 4096 {
                    continue;
                }
            }
            let text = printable(&self.echo);
            self.echo.clear();
            say(out, format!("UART0 {text}"))?;
        }
        Ok(())
    }

    /// Scan complete console lines for milestones and guest faults.
    fn console(&mut self, out: &mut dyn Write) -> Result<(), String> {
        let mut seen = 0;
        while let Some(length) = self.lines[seen..].iter().position(|&byte| byte == b'\n') {
            let text = printable(&self.lines[seen..seen + length]);
            let line = text.trim();
            seen += length + 1;
            for (i, marker) in MILESTONES.iter().enumerate() {
                if line.contains(marker) {
                    self.milestones |= 1 << i;
                }
            }
            if line.contains("Kernel panic") || line.contains("Oops:") {
                self.stop = Some(line.to_owned());
            }
            if milestone_line(line) {
                say(out, line)?;
            }
            if self.auto_clean && line == "APP_DONE" && !self.services && self.stop.is_none() {
                self.services = true;
                say(out, format!("EXPLORE_SERVICES_OK t_abs={:.3}s", self.seconds_now()))?;
            }
        }
        self.lines.drain(..seen);
        if self.lines.len() > 65_536 {
            // Not a text console any more; keep only what a marker could span.
            let keep = self.lines.len() - 512;
            self.lines.drain(..keep);
        }
        Ok(())
    }

    fn request(&mut self, ticks: u64, rx: ApInputs, out: &mut dyn Write) -> Result<Frame, String> {
        let began = Instant::now();
        let frame = self.peer.step(ticks, rx, self.scene.table())?;
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.link.note(&frame, out)?;
        Ok(frame)
    }

    fn press(&mut self, key: char, out: &mut dyn Write) -> Result<Frame, String> {
        let frame = self.peer.button(key, KEY_MS)?;
        self.link.note(&frame, out)?;
        self.trace(&frame, out)?;
        Ok(frame)
    }

    /// Bring the MCU up to the AP's committed time. Returns the reply that
    /// carries new observations, if the MCU moved.
    fn open_link(&mut self, now: u64, out: &mut dyn Write) -> Result<(), String> {
        // The MCU finishes its own reset before the AP opens the port.
        // What it sends meanwhile reaches nobody.
        let boot = self.request(MCU_BOOT, ApInputs::default(), out)?;
        self.link.relay(&boot, out)?;
        self.trace(&boot, out)?;
        if !boot.ready || boot.events.iter().any(|event| event[1] == 3) {
            return Err("the MCU was not ready when the link opened".into());
        }
        self.link.startup = boot.events.iter().filter(|event| event[1] == 2).count() as u64;
        self.link.last = Some(now);
        self.link.ap_epoch = now;
        self.link.mcu_epoch = boot.ticks;
        Ok(())
    }

    /// Take in what the MCU sent and reported over a finished interval.
    fn trace(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        if let Some(line) = self.tap.take(frame) {
            say(out, line)?;
        }
        self.trace_linux(false, out)
    }

    /// Send the Linux serial events that are due (all of them when `force`).
    fn trace_linux(&mut self, force: bool, out: &mut dyn Write) -> Result<(), String> {
        let clock = self.link.last.map(|_| (self.link.ap_epoch, self.link.mcu_epoch));
        for line in self.linux_tap.lines(clock, self.ticks(), force) {
            say(out, line)?;
        }
        Ok(())
    }

    fn absorb(&mut self, state: &Frame, out: &mut dyn Write) -> Result<(), String> {
        self.link.receive(state, out)?;
        self.trace(state, out)?;
        self.link.replies = state.replies;
        self.link.reports = state.received;
        if self.tap.on {
            if let Some(panel) = state.panel_pct {
                let [a, b, c, d] = panel.map(|v| v.map_or_else(|| "-".into(), |n| format!("{n:.1}")));
                say(out, format!("PANEL_HIGH_PCT PB10={a} PB3={b} PC7={c} PB11={d} tick={}", state.ticks))?;
            }
        }
        if let Some(pct) = state.led_pwm_pct {
            // At most 10 Hz of LED telemetry.
            if state.ticks.saturating_sub(self.link.led_tick) >= 7_200_000 {
                self.link.led_tick = state.ticks;
                say(out, format!("LED_PWM tim2_ch3_pct={pct:.1} tick={}", state.ticks))?;
            }
        }
        Ok(())
    }

    /// Serial coupling.
    fn step_mcu(&mut self, force: bool, out: &mut dyn Write) -> Result<Option<Frame>, String> {
        let now = self.ticks();
        if self.link.last.is_none() {
            self.open_link(now, out)?;
        }
        self.link.sample_sync(now);
        let last = self.link.last.unwrap_or(now);
        let delta = now - last;
        if self.ap_link.is_empty() && !force && delta < PEER_QUANTUM {
            return Ok(None);
        }
        let pending = self.ap_link.take(last);
        let sent = pending.uart as u64;
        let mut moved = None;
        if !pending.is_empty() {
            if delta > 0 {
                moved = Some(self.request(delta * 3, pending, out)?);
            } else {
                let state = self.request(0, pending, out)?;
                if force {
                    self.link.receive(&state, out)?;
                    moved = Some(state);
                }
            }
            self.link.tx += sent;
        }
        if delta == 0 {
            return Ok(moved);
        }
        let state = match moved {
            Some(state) => state,
            None => self.request(delta * 3, ApInputs::default(), out)?,
        };
        self.link.last = Some(now);
        self.link.sample_sync(now);
        self.absorb(&state, out)?;
        Ok(Some(state))
    }

    /// AP time the next slice commits: one quantum, or less to land exactly
    /// on the scheduled key press.
    fn next_step(&self) -> u64 {
        let scheduled = self.auto_clean && self.clean.is_none();
        if scheduled && self.target.is_some() && CLEAN_AT > self.ticks() {
            QUANTUM.min(CLEAN_AT - self.ticks())
        } else {
            QUANTUM
        }
    }

    /// Parallel coupling. Wait for the interval the MCU ran beside the last
    /// AP slice.
    fn collect(&mut self, out: &mut dyn Write) -> Result<(), String> {
        if !self.flying {
            return Ok(());
        }
        self.flying = false;
        let began = Instant::now();
        let frame = self.peer.finish()?;
        self.waited += began.elapsed();
        self.mcu_host += Duration::from_nanos(frame.host_ns);
        self.link.note(&frame, out)?;
        self.absorb(&frame, out)?;
        self.observe(&frame, out)
    }

    /// Parallel coupling. Collect the interval in flight, then decide whether
    /// the AP has to wait for the MCU to cover the time it is still behind.
    ///
    /// After a slice the MCU is behind only by the few microseconds the AP's
    /// own timer accesses added (48 ticks each); that remainder rides with
    /// the next interval. After an idle jump it is behind by the whole jump,
    /// and the AP may not continue without what the MCU sent meanwhile.
    /// `exact` is for a key press, which must land at the AP's time.
    fn settle(&mut self, exact: bool, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        if self.link.last.is_none() {
            self.open_link(now, out)?;
        }
        let landed = self.flying;
        self.collect(out)?;
        self.link.sample_sync(now);
        let last = self.link.last.unwrap_or(now);
        if last > now {
            // A slice that ran beside the MCU left it one step ahead, and the
            // next one closes the gap. A key pressed after a run that ended on
            // such a slice finds it there: there is nothing to settle.
            if last - now <= QUANTUM {
                return Ok(());
            }
            return Err("the MCU was started past the AP clock".into());
        }
        let waiting = !self.ap_link.is_empty();
        // Even a zero-duration interval can carry multiple PA12 edges.
        if self.ap_link.has_edges()
            || (last < now && (exact || now - last >= PEER_QUANTUM || (waiting && !landed)))
        {
            let pending = self.ap_link.take(last);
            self.link.tx += pending.uart as u64;
            let frame = self.request((now - last) * 3, pending, out)?;
            self.link.last = Some(now);
            self.link.sample_sync(now);
            self.caught_up += 1;
            self.absorb(&frame, out)?;
            self.observe(&frame, out)?;
        }
        Ok(())
    }

    /// Parallel coupling. Start the MCU on the interval the AP is about to
    /// execute, from wherever the MCU stands to the least the AP clock will
    /// read after the slice. It takes the bytes the AP wrote in earlier
    /// slices; the ones from this slice follow with the next interval, so
    /// neither side needs anything the other has not finished.
    fn launch(&mut self) -> Result<(), String> {
        let Some(last) = self.link.last else {
            return Ok(());
        };
        let now = self.ticks();
        if self.flying || last > now {
            return Err("the MCU was not settled before the AP slice".into());
        }
        let end = now + self.next_step();
        let pending = self.ap_link.take(last);
        self.link.tx += pending.uart as u64;
        self.launched += 1;
        self.fed += u64::from(pending.uart != 0);
        self.peer.begin((end - last) * 3, pending, self.scene.table())?;
        self.link.last = Some(end);
        self.flying = true;
        Ok(())
    }

    fn observe(&mut self, frame: &Frame, out: &mut dyn Write) -> Result<(), String> {
        let now = self.ticks();
        let drive = self.soc.status().pwm0_high();
        let receiving = self.soc.status().ier[1] & 1 != 0;
        for line in self.scene.spin(now, drive) {
            say(out, line)?;
        }
        self.scene.ingest(&frame.rays, receiving);
        if let (Some([_, _, yaw]), Some([_, roll, pitch])) = (frame.pose, frame.z_roll_pitch) {
            self.compass.observe([roll, pitch, yaw]);
        }
        if let Some(slam) = self.slam.as_mut() {
            for ticks in self.scene.sent_ticks.drain(..) {
                slam.sample_ticks(ticks);
            }
            if let Some(pose) = frame.pose {
                slam.pose(frame.ticks, pose);
            }
        }
        if now >= self.scene.next_scan {
            self.scene.next_scan = (now / SCAN_PERIOD + 1) * SCAN_PERIOD;
            if !self.scene.scan.is_empty() {
                let rays = self.scene.take_scan();
                say(out, rays)?;
            }
        }
        if let Some(sense) = &frame.sense {
            let mut line = format!("SENSE at_ns={}", (u128::from(frame.ticks) * 1000 / 72) as u64);
            let head = line.len();
            for &(name, _, value) in sense {
                if self.sensed.insert(name, value) != Some(value) {
                    line.push_str(&format!(" {name}={value}"));
                }
            }
            if line.len() > head {
                say(out, line)?;
            }
        }
        if now >= self.scene.next_pose {
            if let Some([x, y, yaw]) = frame.pose {
                let rays = std::mem::take(&mut self.scene.pose_rays);
                say(out, format!("POSE x={x:.4} y={y:.4} yaw={yaw:.4} rays={rays}"))?;
            }
            while self.scene.next_pose <= now {
                self.scene.next_pose += POSE_PERIOD;
            }
        }
        Ok(())
    }

    /// The faults whose time has come, at this slice boundary.
    fn apply_faults(&mut self, out: &mut dyn Write) -> Result<(), String> {
        while let Some(index) = self.faults.iter().position(|f| f.at <= self.ticks()) {
            let mut fault = self.faults.remove(index);
            // Before the link opens there is no interval to close, and
            // opening it here would shift the link.
            if self.link.last.is_some() {
                self.advance_peer(true, out)?;
            }
            let ending = fault.id.is_none();
            let d = crate::disturb::Disturbance::from_spec(&fault.spec, ending)?;
            self.peer.disturb(d)?;
            let ns = (u128::from(self.ticks()) * 125 / 3) as u64;
            say(out, format!("{} at_ns={ns}", crate::disturb::record(&fault.spec, ending)))?;
            if let Some(id) = fault.id.take() {
                say(out, format!("CONTROL_FAULT id={id} at_ns={ns}"))?;
                if let Some(duration) = fault.spec.duration {
                    // Nanoseconds to 24 MHz ticks.
                    fault.at = self.ticks() + (duration.0 * 3 / 125).max(1);
                    self.faults.push(fault);
                }
            }
        }
        Ok(())
    }

    fn advance_peer(&mut self, force: bool, out: &mut dyn Write) -> Result<(), String> {
        if self.parallel {
            return self.settle(force, out);
        }
        if let Some(frame) = self.step_mcu(force, out)? {
            self.observe(&frame, out)?;
        }
        Ok(())
    }

    /// The scheduled Start/Clean press of an unattended run.
    fn press_clean(&mut self, out: &mut dyn Write) -> Result<(), String> {
        // Commit the residual AP interval before changing the GPIO.
        self.advance_peer(true, out)?;
        let at = self.seconds_now();
        match self.press('A', out) {
            Ok(frame) => {
                let acked = frame.key_count > 0;
                self.link.receive(&frame, out)?;
                self.observe(&frame, out)?;
                let last = frame.last_key.map_or("None".into(), |key| format!("'{key}'"));
                // Field layout kept from the reference host; run checks hash it.
                say(out, format!(
                    "EXPLORE_BUTTON t_abs={at:.6} acked={} btn_field={{'anyPressed': {}, \
                     'keyCount': {}, 'lastKey': {last}}} btn_error=None",
                    python_bool(acked),
                    python_bool(frame.key_pressed),
                    frame.key_count,
                ))?;
                self.clean = Some(acked);
            }
            Err(error) => {
                say(out, format!(
                    "EXPLORE_BUTTON t_abs={at:.6} acked=False btn_field=None btn_error={error}"
                ))?;
                self.clean = Some(false);
                self.clean_error = Some(error);
            }
        }
        // The key reaching the GPIO does not establish movement; the run
        // check measures that separately.
        if self.clean != Some(true) {
            say(out, "START_UNRESOLVED")?;
        }
        Ok(())
    }

    fn command(&mut self, line: &str, out: &mut dyn Write) -> Result<(), String> {
        let words: Vec<&str> = line.split_ascii_whitespace().collect();
        match words.as_slice() {
            [] => {}
            ["quit"] => self.quit = true,
            ["trace", state @ ("on" | "off")] => {
                self.tap.on = *state == "on";
                if !self.tap.on {
                    if let Some(line) = self.tap.flush(0) {
                        say(out, line)?;
                    }
                    self.trace_linux(true, out)?;
                }
                self.linux_tap.on = self.tap.on;
                say(out, format!("CONTROL_TRACE {state}"))?;
            }
            ["pause"] => {
                self.pause_at = None;
                // A paused observer sees everything up to the pause.
                if let Some(line) = self.tap.flush(0) {
                    say(out, line)?;
                }
                self.trace_linux(true, out)?;
                if self.paused.is_none() {
                    self.paused = Some(Instant::now());
                    say(out, "CONTROL_PAUSE on")?;
                }
            }
            ["resume"] => {
                if let Some(since) = self.paused.take() {
                    // Paused wall time belongs to neither the speed estimate
                    // nor the pacing reference.
                    self.start += since.elapsed();
                    self.pace_wall = Instant::now();
                    self.pace_ticks = self.ticks();
                    say(out, "CONTROL_PAUSE off")?;
                }
            }
            ["key", key @ ("A" | "B" | "C")] => {
                self.advance_peer(true, out)?;
                let frame = self.press(key.as_bytes()[0] as char, out)?;
                self.link.receive(&frame, out)?;
                self.observe(&frame, out)?;
                let ack = frame.key_pressed && frame.last_key == Some(["KeyA", "KeyB", "KeyC"][
                    usize::from(key.as_bytes()[0] - b'A')
                ]);
                say(out, format!("CONTROL_KEY key={key} ack={ack}"))?;
            }
            ["robot-map", value] => match robot_map_period(value) {
                Ok(period) => {
                    let now = self.ticks();
                    self.robot_map = period.map(|seconds| RobotMap::new(seconds, now));
                    match period {
                        Some(seconds) => say(out, format!("CONTROL_ROBOT_MAP every={seconds:.3}"))?,
                        None => say(out, "CONTROL_ROBOT_MAP off")?,
                    }
                }
                Err(error) => say(out, format!("CONTROL_ERROR expected {error}"))?,
            },
            ["fault", words @ ..] => match Fault::parse(words) {
                Some(fault) => self.faults.push(fault),
                None => say(out, "CONTROL_ERROR expected fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N]")?,
            },
            ["pause-at", ns] => match ns.parse::<u64>() {
                Ok(ns) => self.pause_at = Some((u128::from(ns) * 3).div_ceil(125) as u64),
                Err(_) => say(out, "CONTROL_ERROR expected pause-at NS")?,
            },
            ["inspect", query @ ..] => {
                // Only take the reply of an interval already running: a read
                // must not change how the run is sliced.
                if self.parallel {
                    self.collect(out)?;
                }
                match self.peer.inspect(query.join(" "))?.inspected {
                    Some(Ok(answer)) => say(out, format!("CONTROL_INSPECT ok {answer}"))?,
                    Some(Err(why)) => say(out, format!("CONTROL_INSPECT error {why}"))?,
                    None => say(out, "CONTROL_INSPECT error no answer")?,
                }
            }
            ["uart0", data @ ..] => {
                let Some(bytes) = hex_bytes(data) else {
                    return say(out, "CONTROL_ERROR expected uart0 HEXBYTES");
                };
                if self.soc.fifo_len(0) + bytes.len() > 65_536 {
                    return say(out, "CONTROL_ERROR UART0 input queue full");
                }
                let count = bytes.len();
                for byte in bytes {
                    self.soc.queue_rx(0, byte);
                    self.linux_tap.uart0(true, self.ticks, byte);
                }
                say(out, format!("CONTROL_UART0 queued={count}"))?;
            }
            _ => say(
                out,
                "CONTROL_ERROR expected key A/B/C, uart0 HEXBYTES, trace on/off, robot-map SECONDS|off, \
                 pause, resume or quit",
            )?,
        }
        Ok(())
    }

    fn poll_control(
        &mut self,
        out: &mut dyn Write,
        control: &mut dyn FnMut() -> Option<String>,
    ) -> Result<(), String> {
        loop {
            while let Some(line) = control() {
                self.command(&line, out)?;
                if self.quit {
                    return Ok(());
                }
            }
            if self.paused.is_none() {
                return Ok(());
            }
            thread::sleep(Duration::from_millis(10));
        }
    }

    /// Only emulation advances virtual time. Work for the MCU already costs
    /// host time, so a slow interval is turned into at most one pacing batch
    /// of credit.
    fn commit_clock(&mut self, defer_sleep: bool) {
        let ticks = self.ticks();
        let gap = self.link.sample_sync(ticks);
        if !self.realtime || defer_sleep {
            return;
        }
        let delta = ticks - self.pace_ticks;
        if delta < PACE_QUANTUM {
            return;
        }
        let due = self.pace_wall + Duration::from_secs_f64(delta as f64 / HZ as f64);
        let mut now = Instant::now();
        if due > now {
            self.sleep_gap_peak_us = self.sleep_gap_peak_us.max(gap.abs());
            thread::sleep(due - now);
            now = Instant::now();
        }
        self.pace_ticks = ticks;
        // Count from the deadline, not from when the sleep returned: a sleep
        // comes back a millisecond or so late, and counting from `now` lost
        // that every 20 ms, a tenth of the speed. For the same reason a batch
        // that ran slightly slow may be made up by the next one, but never
        // more than one batch of it: a slow stretch is not fast-forwarded.
        let batch = Duration::from_secs_f64(PACE_QUANTUM as f64 / HZ as f64);
        self.pace_wall = due.max(now.checked_sub(batch).unwrap_or(now));
    }

    /// The guest PC sits right after a `WFI` (in the kernel's linear map).
    /// Only then may the next quantum be an idle step rather than a slice.
    fn after_wfi(&self, pc: u32) -> bool {
        (LOWMEM + 4..LOWMEM + 0x80_0000).contains(&pc)
            && self.soc.ram().get((pc - LOWMEM - 4) as usize..(pc - LOWMEM) as usize) == Some(WFI.as_slice())
    }

    /// Run one quantum in the worker: receive FIFOs, interrupt lines, IRQ
    /// entry, then either the idle step after a `WFI` or a slice. In parallel
    /// mode the MCU starts on the interval as soon as it is known to be a
    /// slice: before the request when the PC is not after a `WFI` (IRQ entry
    /// cannot make it one), otherwise on the worker's published decision.
    fn quantum(&mut self, step: u64, lines: u32, out: &mut dyn Write) -> Result<QuantumReply, String> {
        let certain = !self.after_wfi(self.soc.status().pc);
        if self.parallel && certain {
            // From here to the next slice boundary both processors run.
            self.launch()?;
        }
        let ask = self.parallel && !certain;
        self.soc.begin(&QuantumRequest {
            step,
            wake_limit: self.target.unwrap_or(u64::MAX),
            flags: (if ask { NOTIFY_DECISION } else { 0 })
                | (if self.linux_tap.on { TRACE_POWER_BUS } else { 0 })
                | (if self.trace_qmc { TRACE_QMC_READ } else { 0 }),
            rx_line_mask: lines,
            compass_ut_bits: self.compass.fields,
        })?;
        if ask && self.soc.decision()? == Some(path::SLICE) {
            self.launch()?;
        }
        let reply = self.soc.finish()?;
        // A parallel launch already committed the peer to the next boundary.
        // Match that actual lead (possibly a shortened slice) on both wires.
        let phase = self.link.last.unwrap_or(0).saturating_sub(self.ticks);
        self.ticks = reply.status.ticks;
        for event in self.soc.sent() {
            match (event.kind, event.port) {
                (UART_TX, 0) => {
                    self.console_out.push_back(event.value as u8);
                    self.linux_tap.uart0(false, event.tick, event.value as u8);
                }
                (UART_TX, 2) | (MCU_IDLE, 13) => self.ap_link.push(*event, phase),
                (QMC_READ, _) if self.trace_qmc => self.peer.compass(*event)?,
                (ARISC_SERVICE | ARISC_OVERFLOW | GUEST_POWER, _) => {
                    if let Some(reason) = board_notice(out, event)? {
                        self.stop = Some(reason);
                    }
                }
                _ => self.linux_tap.peripheral(event),
            }
        }
        self.drain_uart0(reply.status.uart0_drained != 0, out)?;
        let cause: Vec<String> = [reply.run_error(), reply.fault()].into_iter().flatten().collect();
        if !cause.is_empty() {
            return Err(format!("{} PC={:08x}", cause.join(": "), reply.status.pc));
        }
        Ok(reply)
    }

    fn explore(
        &mut self,
        out: &mut dyn Write,
        control: &mut dyn FnMut() -> Option<String>,
    ) -> Result<(), String> {
        let manual = !self.auto_clean;
        let mut next_update = Instant::now();
        // A wall-clock wait after an idle jump is settled only once the MCU
        // has caught up with it.
        let mut deferred = false;
        self.start = next_update;
        self.pace_wall = next_update;
        self.pace_ticks = self.ticks();
        // What the observer asked for before the start holds from the first tick.
        self.poll_control(out, control)?;

        while !self.quit && self.stop.is_none() {
            let wall = Instant::now();
            if wall >= next_update {
                self.progress(out)?;
                next_update = wall + Duration::from_millis(350);
            }
            self.dump_maps(out)?;
            if self.klog.as_ref().is_some_and(|klog| self.ticks() >= klog.at) {
                let klog = self.klog.take().expect("checked");
                for line in klog.lines(self.soc.ram()) {
                    say(out, format!("KLOG {line}"))?;
                }
            }
            self.publish_robot_map(out)?;
            if let Some(target) = self.target {
                if (manual || self.services) && self.ticks() >= target {
                    break;
                }
            }

            self.apply_faults(out)?;
            if self.pause_at.is_some_and(|at| self.ticks() >= at) {
                self.pause_at = None;
                say(out, format!("CONTROL_DEADLINE ticks={}", self.ticks()))?;
                self.command("pause", out)?;
                self.poll_control(out, control)?;
                continue;
            }

            // One slice of AP time, landing exactly on the scheduled key press.
            // The worker adds the same step when the quantum starts.
            let scheduled = self.auto_clean && self.clean.is_none();
            let step = self.next_step();
            self.ticks += step;
            if scheduled && self.link.last.is_some() && self.ticks() >= CLEAN_AT {
                self.press_clean(out)?;
            }

            // UARTs 0 and 1 raise their receive line whenever the guest
            // enabled it and data waits; UART2 only once the link is in use.
            let mut lines = 0b011;
            if manual
                || self.link.last.is_some()
                || self.tail_has(b"MCU_READY")
                || self.ap_link.uart != 0
            {
                lines |= 0b100;
                self.advance_peer(false, out)?;
                if deferred {
                    self.commit_clock(false);
                    deferred = false;
                }
                if self.soc.status().ier[2] & 1 != 0 {
                    while self.soc.fifo_len(2) < 32 {
                        let Some(byte) = self.link.next_byte() else { break };
                        self.soc.queue_rx(2, byte);
                        if let Some(slam) = self.slam.as_mut() {
                            slam.mcu_byte(self.ticks - step, byte);
                        }
                    }
                }
            }

            self.poll_control(out, control)?;
            if self.quit {
                break;
            }

            // Frames exist only while the turntable turns, so the port needs
            // no gate of its own beyond the guest's receive interrupt.
            if self.soc.status().ier[1] & 1 != 0 {
                while self.soc.fifo_len(1) < 16 {
                    let Some(byte) = self.scene.frames.pop_front() else { break };
                    self.soc.queue_rx(1, byte);
                    self.linux_tap.scanner(self.ticks - step, step, byte);
                    if let Some(slam) = self.slam.as_mut() {
                        slam.lds_byte(self.ticks - step, byte, Epochs { ap: self.link.ap_epoch, mcu: self.link.mcu_epoch });
                    }
                }
            }

            let reply = self.quantum(step, lines, out)?;
            if reply.path == path::IDLE {
                if self.realtime && self.link.last.is_some() && reply.idle_jump > 0 {
                    deferred = true;
                }
                self.commit_clock(deferred);
                continue;
            }
            self.commit_clock(false);
            self.console(out)?;
        }

        let landed = self.collect(out);
        if let Some(stop) = self.stop.take() {
            return Err(format!("{stop} PC={:08x}", self.soc.status().pc));
        }
        landed?;
        if manual || self.quit {
            self.totals(out)?;
            return self.progress(out);
        }
        self.progress(out)?;
        say(out, format!(
            "LIDAR_FINAL sent={} skipped={} rays={}",
            self.scene.sent, self.scene.skipped, self.scene.pose_rays
        ))?;
        self.totals(out)?;
        self.progress(out)?;
        if self.seconds.is_some_and(|s| s >= 120.0) && self.clean.is_none() {
            return Err("the Start/Clean press at 120 s was never sent".into());
        }
        if self.clean != Some(true) {
            let error = self.clean_error.as_deref().map_or("None".into(), |e| format!("'{e}'"));
            return say(out, format!("R16_UNRESOLVED explore btn_error={error}"));
        }
        if let Some(missing) = (0..MILESTONES.len()).find(|i| self.milestones & (1 << i) == 0) {
            return Err(format!("Missing milestone {}", MILESTONES[missing]));
        }
        say(out, "R16_OK explore")
    }

    fn totals(&mut self, out: &mut dyn Write) -> Result<(), String> {
        if let Some(line) = self.tap.flush(0) {
            say(out, line)?;
        }
        self.trace_linux(true, out)?;
        let svc = self.soc.status().exceptions[2];
        say(out, format!(
            "CPU IRQ={} SVC={svc} virtual={:.3}s wall={:.3}s",
            self.soc.status().irq,
            self.seconds_now(),
            self.start.elapsed().as_secs_f64(),
        ))
    }

    /// Account for the link even when the run failed.
    fn summary(&mut self, out: &mut dyn Write) -> Result<(), String> {
        self.link.sample_sync(self.ticks());
        let link = &self.link;
        say(out, format!(
            "UART2 AP_TX={} MCU_TX={} pending={} AP_pending={} prelink={} version_CRC={} \
             TLV7={} resets={} RX_inactive={}",
            link.tx,
            link.rx,
            link.queue.len() + self.soc.fifo_len(2),
            self.ap_link.uart,
            link.startup,
            link.replies,
            link.reports,
            link.resets,
            link.inactive,
        ))?;
        let epoch = |ticks: u64| link.last.map_or("null".into(), |_| ticks.to_string());
        let mut clock = format!(
            "CLOCK {{\"pace\": \"{}\", \"ap_epoch_ticks\": {}, \"mcu_epoch_ticks\": {}, \
             \"mcu_committed_ticks\": {}, \"sync_gap_us\": {}, \"sync_peak_us\": {}, \
             \"startup\": \"MCU runs {MCU_BOOT} ticks (nominally 2.5 s) before link; elapsed \
             clocks start at the first AP link instant and actual MCU boot reply.\", \
             \"maximum\": \"Peak absolute elapsed-clock gap sampled at AP commits and peer \
             advances, including batching and WFI; prelink time excluded. Diagnostic only.\"",
            if self.realtime { "realtime" } else { "legacy" },
            epoch(link.ap_epoch),
            epoch(link.mcu_epoch),
            epoch(link.mcu_ticks),
            link.sync_gap_us,
            link.sync_peak_us,
        );
        if self.realtime {
            let _ = write!(clock, ", \"sleep_gap_peak_us\": {}", self.sleep_gap_peak_us);
        }
        clock.push('}');
        say(out, clock)?;
        // Host time only: how the worker was reached and what it cost.
        let ipc = self.soc.stats();
        let per_quantum = |total: std::time::Duration| total.as_secs_f64() * 1e6 / ipc.quanta.max(1) as f64;
        say(out, format!(
            "IPC {} quanta={} host_wait={:.3}s worker={:.3}s wait_per_quantum_us={:.2} \
             overhead_per_quantum_us={:.2} saturated={}",
            self.soc.describe(),
            ipc.quanta,
            ipc.wait.as_secs_f64(),
            ipc.worker.as_secs_f64(),
            per_quantum(ipc.wait),
            per_quantum(ipc.wait.saturating_sub(ipc.worker)),
            ipc.saturated,
        ))?;
        if !self.parallel {
            return Ok(());
        }
        // Host times vary from run to run; everything else on this line is
        // a function of virtual time.
        say(out, format!(
            "SYNC parallel slices={} with_ap_bytes={} caught_up={} ap_waited={:.3}s mcu_host={:.3}s",
            self.launched,
            self.fed,
            self.caught_up,
            self.waited.as_secs_f64(),
            self.mcu_host.as_secs_f64(),
        ))
    }
}

/// Boot the board and run it until the virtual duration elapses or `control`
/// yields `quit`. Everything the observer needs is written to `emit` one line
/// at a time, with what `publish` asks for as well.
pub(super) fn run_publishing(
    config: Config,
    publish: Publish,
    recorder: Option<crate::telemetry::Recorder>,
    emit: &mut dyn Write,
    control: &mut dyn FnMut() -> Option<String>,
) -> Result<(), String> {
    let mut board = Board::open(&config, recorder)?;
    board.robot_map = publish.robot_map.map(|seconds| RobotMap::new(seconds, 0));
    if publish.board_view || publish.battery_soc.is_some() {
        board.peer.configure(publish.battery_soc, publish.board_view)?;
    }
    if let Some((path, scene)) = &publish.record_slam {
        let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let mut header = slam_record::header_for(&config.robot, &config.robot.name, scene);
        header.push(board.compass.world.header());
        board.slam = Some(Recorder::new(std::io::BufWriter::new(file), &header)?);
        board.scene.keep_ticks = true;
    }
    // The host field stays last, where tools/check/same-r16-run.sh expects it.
    // The speed is always stated, so a log says which speed made it.
    if config.nodes.ap.is_some() {
        say(emit, "PROCESSOR ap=native-r16")?;
    } else {
        let speed = format!(" · AP speed {}x", config.ap_speed);
        say(emit, format!("UNICORN 2.1.4 ARMv7-A Cortex-A7 · sun8i · 512 MiB · explore{speed} · unicorn-worker"))?;
        input_banner(emit, &board.image_sha256, config.kernel.is_some(), board.compass.world)?;
    }
    if config.nodes.mcu.is_some() { say(emit, "PROCESSOR mcu=native-f103")?; }
    let result = board.explore(emit, control);
    let summary = board.summary(emit);
    let recorded = board.slam.as_mut().map_or(Ok(()), |slam| slam.finish());
    let cost = &board.robot_map_cost;
    if cost.count > 0 {
        // Host time, so not on the run's output, which two runs must share.
        eprintln!(
            "ROBOT_MAP_HOST publications={} total_ms={:.3} mean_us={:.1} peak_us={}",
            cost.count,
            cost.total.as_secs_f64() * 1e3,
            cost.total.as_secs_f64() * 1e6 / cost.count as f64,
            cost.peak.as_micros(),
        );
    }
    emit.flush().map_err(|e| e.to_string())?;
    result.and(summary).and(recorded)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn explicitly_supplied_image_keeps_its_bytes_and_length_checks() {
        let root = std::env::temp_dir().join(format!("s50-custom-kernel-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let file = root.join("custom");
        let config = Config {
            robot: Default::default(),
            nodes: Default::default(),
            root: root.clone(), kernel: Some(file.clone()), firmware: PathBuf::new(), scene: String::new(),
            magnetic_field_ut: None, unicorn_lib: PathBuf::new(), shim_dir: PathBuf::new(),
            worker: None, seconds: None, auto_clean: false, realtime: false, parallel: true,
            trace: false, trace_duty: false, ap_speed: ApSpeed::default(), map_saving: false,
        };
        let synthetic = b"synthetic custom input";
        std::fs::write(&file, synthetic).unwrap();
        assert_eq!(kernel(&config).unwrap(), synthetic);
        std::fs::write(&file, &synthetic[..3]).unwrap();
        assert!(kernel(&config).unwrap_err().contains("length"));
        std::fs::remove_dir_all(&root).unwrap();
    }

    /// A minimal version 17 blob: one root node with the given properties.
    fn tree(properties: &[(&str, &[u8])]) -> Vec<u8> {
        let mut strings = Vec::new();
        let mut body = vec![0, 0, 0, 1, 0, 0, 0, 0];
        for (name, value) in properties {
            body.extend(3u32.to_be_bytes());
            body.extend((value.len() as u32).to_be_bytes());
            body.extend((strings.len() as u32).to_be_bytes());
            body.extend(*value);
            body.resize((body.len() + 3) & !3, 0);
            strings.extend(name.as_bytes());
            strings.push(0);
        }
        body.extend([0, 0, 0, 2, 0, 0, 0, 9]);
        let mut blob = DTB_MAGIC.to_vec();
        for word in [40 + body.len() + strings.len(), 40, 40 + body.len(), 40, 17, 16, 0, strings.len(), body.len()] {
            blob.extend((word as u32).to_be_bytes());
        }
        blob.extend(body);
        blob.extend(strings);
        blob
    }

    #[test]
    fn a_device_tree_gets_the_initramfs_range_and_nothing_else_changes() {
        let empty: [(&str, &[u8]); 3] =
            [("model", b"x\0"), ("linux,initrd-start", &[0; 4]), ("linux,initrd-end", &[0; 8])];
        let mut blob = tree(&empty);
        set_initrd_range(&mut blob, 0x4800_0000, 0x1234).unwrap();
        let filled: [(&str, &[u8]); 3] = [
            ("model", b"x\0"),
            ("linux,initrd-start", &0x4800_0000u32.to_be_bytes()),
            ("linux,initrd-end", &0x4800_1234u64.to_be_bytes()),
        ];
        assert_eq!(blob, tree(&filled));
        let mut missing = tree(&[("linux,initrd-start", &[0; 4])]);
        assert!(set_initrd_range(&mut missing, 0x4800_0000, 1).unwrap_err().contains("initrd-end"));
        assert!(set_initrd_range(&mut blob[..50], 0x4800_0000, 1).is_err());
    }

    #[test]
    fn diagnostic_copy_in_the_stock_slot_is_refused() {
        let root = std::env::temp_dir().join(format!("s50-synthetic-kernel-{}", std::process::id()));
        std::fs::create_dir_all(&root).unwrap();
        let config = Config {
            robot: Default::default(),
            nodes: Default::default(),
            root: root.clone(), kernel: None, firmware: PathBuf::new(), scene: String::new(), magnetic_field_ut: None,
            unicorn_lib: PathBuf::new(), shim_dir: PathBuf::new(), worker: None, seconds: None,
            auto_clean: false, realtime: false, parallel: true, trace: false, trace_duty: false,
            ap_speed: ApSpeed::default(),
            map_saving: false,
        };
        let at = 0xc076_c614usize - 0xc000_8000;
        let mut diagnostic = vec![0x5a; at + 16];
        diagnostic[at..at + 4].copy_from_slice(&0xe3e0_0012u32.to_le_bytes());
        diagnostic[at + 4..at + 8].copy_from_slice(&0xe12f_ff1eu32.to_le_bytes());
        std::fs::write(root.join("diag.Image"), &diagnostic).unwrap();
        std::fs::write(root.join("Image"), &diagnostic).unwrap();
        let refused = kernel(&config).err().unwrap();
        let mut original = diagnostic.clone();
        original[at..at + 8].fill(0xa5);
        std::fs::write(root.join("Image"), &original).unwrap();
        let loaded = kernel(&config).unwrap();
        std::fs::remove_dir_all(&root).unwrap();
        assert!(refused.contains("diagnostic stub"));
        assert_eq!(loaded, original);
        assert_ne!(image_sha256(&loaded).unwrap(), image_sha256(&diagnostic).unwrap());
        assert!(check_stock_image(&loaded[..at], &diagnostic[..at]).is_err());
        assert!(check_stock_image(&loaded, &original).is_err());
        for index in [at - 1, at + 8] {
            original[index] ^= 1;
            assert!(check_stock_image(&original, &diagnostic).is_err());
            original[index] ^= 1;
        }
    }

    #[test]
    fn banner_digest_is_sha256_of_the_complete_buffer() {
        let expected = "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad";
        let field = compass::WorldField::resolve("lidar 1 1 1 0 0 0 . magneticFieldUt=1,2,-3", None).unwrap();
        for (custom, source) in [(false, "default"), (true, "option")] {
            let mut out = Vec::new();
            input_banner(&mut out, &image_sha256(b"abc").unwrap(), custom, field).unwrap();
            assert_eq!(String::from_utf8(out).unwrap(), format!(
                "Raw Image sha256={expected} source={source} · FEX · ATAGS · initramfs\nMAGNETIC_FIELD_UT 1,2,-3 source=scene\n"
            ));
        }
    }

    #[test]
    fn the_board_refuses_a_scanner_that_is_not_360_bins() {
        let sensor = |bins| crate::lidar::Sensor { bins, ..crate::lidar::Sensor::REFERENCE };
        assert_eq!(check_scanner(&sensor(360), "m"), Ok(()));
        assert_eq!(
            check_scanner(&sensor(400), "switchbot_k10_plus").unwrap_err(),
            "the R16 board's LDS wire format addresses 360 samples per turn; model switchbot_k10_plus has 400"
        );
    }

    fn member(name: &[u8], data: &[u8]) -> Vec<u8> {
        let mut header = b"070701".to_vec();
        for field in 0..13 {
            let value = match field {
                6 => data.len(),
                11 => name.len() + 1,
                _ => 0,
            };
            header.extend_from_slice(format!("{value:08x}").as_bytes());
        }
        header.extend_from_slice(name);
        header.push(0);
        header.resize((header.len() + 3) & !3, 0);
        header.extend_from_slice(data);
        header.resize((header.len() + 3) & !3, 0);
        header
    }

    #[test]
    fn init_is_replaced_in_place_and_other_members_keep_their_bytes() {
        let before = member(b"bin/tool", b"12345");
        let after = [member(b"etc/x", b"y"), member(b"TRAILER!!!", b"")].concat();
        let archive = [before.clone(), member(b"init", b"old script"), after.clone()].concat();
        let result = initramfs(&archive, b"#!/bin/sh\nnew\n").unwrap();
        let expected = [before, member(b"init", b"#!/bin/sh\nnew\n"), after].concat();
        assert_eq!(result, expected);
        assert_eq!(initramfs(&result, b"x").unwrap().len() % 4, 0);
        assert!(initramfs(&[member(b"a", b"b"), member(b"TRAILER!!!", b"")].concat(), b"x").is_err());
        assert!(initramfs(&archive, b"").is_err());
        assert!(initramfs(b"070701", b"x").is_err());
    }

    fn ray(bin: u64, distance: f64) -> RaySample {
        RaySample { tick: bin, bin, origin: [0.0; 2], end: [0.0; 2], distance, blocked: false }
    }

    #[test]
    fn cap_holes_keep_lds_slots_checksums_and_observer_ticks() {
        let robot = crate::robot::resolve_value("roborock_s50").unwrap().robot;
        let mut lidar = crate::lidar::Lidar::new(5, 5, 1., "######...##...##...######",
            [2.5, 2.5, 0.], 0, [0.; 3]).unwrap().with_sensor(robot.scanner())
            .with_ground_for(&crate::ground::GroundSpec::default(), &robot).unwrap();
        let mut scene = Scene::new();
        scene.keep_ticks = true;
        scene.spindle.rpm = 300.;
        lidar.set_table(scene.table());
        lidar.advance(28_800_000, |_| crate::lidar::Placement::level([0.; 3], 0.031));
        let (_, rays) = lidar.take_delta();
        assert_eq!(rays.len(), 720);
        for batch in rays.chunks(7) { scene.ingest(batch, true); }
        assert_eq!((scene.sent, scene.skipped, scene.frames.len()), (180, 0, 180 * 22));
        let mut blocked = 0;
        for (frame, raw) in scene.frames.make_contiguous().chunks_exact(22).enumerate() {
            let packet = crate::slam::Packet::decode(raw.try_into().unwrap()).unwrap();
            assert_eq!(usize::from(packet.slot), frame % 90);
            for (i, sample) in packet.samples.iter().enumerate() {
                let ordinal = frame * 4 + i;
                let bin = ordinal % 360;
                assert_eq!(scene.sent_ticks[frame][i] as u64, 40_000 * (ordinal as u64 + 1));
                if matches!(bin, 99..=105 | 223..=230 | 350..=355) {
                    blocked += 1;
                    assert_eq!((sample.flags, sample.distance_mm, sample.strength), (2, 32, 0));
                    assert_eq!(rays[ordinal].distance, 0.);
                } else {
                    assert_eq!(sample.flags, 0);
                    assert!(sample.distance_mm > 1000 && sample.strength > 0);
                }
            }
        }
        assert_eq!(blocked, 42);
        assert_eq!(scene.scan.len(), 360);
        assert_eq!(scene.scan.values().filter(|r| r.distance == 0.).count(), 21);
        assert_eq!(scene.scan[&355].tick, rays[715].tick);
        let observer = scene.take_scan();
        assert_eq!(observer.matches(",0]").count(), 21);
    }

    #[test]
    fn lds_frame_matches_the_reference_encoder() {
        // Expected bytes were produced by the reference host's encoder.
        // Half-millimetre ties round to even; no return and 16384 mm are invalid.
        let four = [ray(8, 1.2345), ray(9, 0.0025), ray(10, 0.0), ray(11, 16.384)];
        assert_eq!(
            encode_lds(&four, 300.0),
            [250, 162, 0, 75, 210, 4, 120, 0, 2, 0, 120, 0, 0, 128, 0, 0, 0, 128, 0, 0, 241, 5]
        );
        let ties = [ray(40, 0.0005), ray(41, 0.0015), ray(42, 16.3835), ray(43, 3.14159)];
        assert_eq!(
            encode_lds(&ties, 300.0),
            [250, 170, 0, 75, 0, 128, 0, 0, 2, 0, 120, 0, 0, 128, 0, 0, 70, 12, 120, 0, 142, 24]
        );
        // A misaligned group still describes the slot of its first ray.
        let shifted = [ray(359, 0.5), ray(0, 0.25), ray(1, 0.25), ray(2, 0.25)];
        assert_eq!(
            encode_lds(&shifted, 300.0),
            [250, 249, 0, 75, 0, 128, 0, 0, 0, 128, 0, 0, 0, 128, 0, 0, 244, 1, 120, 0, 133, 125]
        );
    }

    #[test]
    fn scanner_groups_rays_and_keeps_the_newest_bearing() {
        let mut scene = Scene::new();
        scene.spindle.rpm = LDS_NOMINAL_RPM;
        scene.ingest(&[ray(0, 1.0), ray(1, 1.0), ray(2, 1.0)], false);
        assert_eq!((scene.sent, scene.skipped, scene.rays.len()), (0, 0, 3));
        scene.ingest(&[ray(3, 1.0), ray(4, 1.0)], false);
        assert_eq!((scene.sent, scene.skipped, scene.rays.len()), (0, 1, 1));
        scene.ingest(&[ray(5, 1.0), ray(6, 1.0), ray(7, 1.0)], false);
        assert_eq!((scene.sent, scene.skipped), (0, 2));
        let mut newer = ray(1, 2.0);
        newer.tick = 400;
        scene.ingest(&[ray(8, 1.0), ray(9, 1.0), ray(10, 1.0), newer], true);
        assert_eq!((scene.sent, scene.frames.len(), scene.pose_rays), (1, 22, 12));
        let text = scene.take_scan();
        assert!(text.starts_with("SCAN_RAYS [[0,0,"));
        assert!(text.ends_with(",[400,1,0.00000000,0.00000000,0.00000000,0.00000000,2]]"));
        assert_eq!(text.matches("],[").count(), 10);
        assert!(scene.scan.is_empty());
    }

    #[test]
    fn board_notices_log_virtual_time_and_only_power_stops_the_run() {
        let mut out = Vec::new();
        let mut notice = |kind, port, value| board_notice(&mut out, &sim_ipc_proto::Event {
            tick: HZ / 2, kind, port, value, _pad: 0,
        }).unwrap();
        assert_eq!(notice(ARISC_SERVICE, 0x53, 61), None);
        assert_eq!(notice(ARISC_SERVICE, 0xff, 95), None);
        assert_eq!(notice(ARISC_OVERFLOW, 5, 0x13200), None);
        for (port, value, source, action) in [
            (0x32, 0xc3, "AXP", "power-off"), (0x31, 0x43, "AXP", "reset"),
            (0x19, 0, "ARISC", "fake-power-off"), (0x58, 0, "ARISC", "power-off"),
            (0x58, 1, "ARISC", "IR-wait"), (0x58, 2, "ARISC", "reset"),
        ] {
            assert_eq!(notice(GUEST_POWER, port, value),
                Some(format!("guest requested {action} via {source} at AP tick 12000000")));
        }
        let log = String::from_utf8(out).unwrap();
        let lines: Vec<_> = log.lines().collect();
        assert_eq!(lines[0], "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0x53 status=61");
        assert_eq!(lines[1], "ARISC_SERVICE ap_tick=12000000 t_abs=0.500000000s opcode=0xff status=95");
        assert_eq!(lines[2], "ARISC_OVERFLOW ap_tick=12000000 t_abs=0.500000000s queue=5 dropped=0x13200");
        assert_eq!(lines[3], "GUEST_POWER ap_tick=12000000 t_abs=0.500000000s source=AXP command=0x32 value=0xc3 action=power-off stopping");
        assert_eq!(lines.len(), 9);
    }

    #[test]
    fn linux_power_and_bus_trace_uses_virtual_time_and_ignores_uart_events() {
        let mut tap = LinuxTap::default();
        let power = sim_ipc_proto::Event { tick: 20, kind: DLDO_MV, port: 3, value: 3300, _pad: 0 };
        let nack = sim_ipc_proto::Event { tick: 40, kind: TWI_ACK, port: 0x20, value: 0x18, _pad: 0 };
        tap.peripheral(&power);
        assert!(tap.held.is_empty());
        tap.on = true;
        tap.peripheral(&power);
        tap.peripheral(&sim_ipc_proto::Event::uart_tx(30, 2, 0x55));
        tap.peripheral(&nack);
        assert_eq!(
            tap.lines(Some((10, 1000)), 50, true),
            ["LINUX_EVENTS [[1030,14,3,3300],[1090,13,32,24]]"]
        );
    }

    #[test]
    fn linux_serial_events_leave_on_the_mcu_clock_only_when_asked() {
        let mut tap = LinuxTap::default();
        tap.uart0(false, 5, b'A');
        tap.scanner(0, QUANTUM, 0xfa);
        assert!(tap.held.is_empty() && tap.burst.is_none());
        assert!(tap.lines(Some((0, 0)), 1 << 30, true).is_empty());

        tap.on = true;
        tap.uart0(false, 100, b'L');
        tap.uart0(true, 130, 0x0d);
        // Nothing can be put on the MCU's clock before the link opens.
        assert!(tap.lines(None, 1 << 30, true).is_empty());
        // AP tick 200 is MCU tick 1000, and 3 MCU ticks make one AP tick.
        assert_eq!(
            tap.lines(Some((200, 1000)), 1 << 30, false),
            ["LINUX_EVENTS [[700,10,76,0],[790,11,13,0]]"]
        );
        // Not due again until a period or a batch.
        tap.uart0(false, 300, b'x');
        assert!(tap.lines(Some((200, 1000)), 1 << 30, false).is_empty());
        assert_eq!(tap.lines(Some((200, 1000)), 1 << 30, true), ["LINUX_EVENTS [[1300,10,120,0]]"]);
        // Before the MCU existed is tick 0; a channel never goes back.
        let mut tap = LinuxTap { on: true, ..LinuxTap::default() };
        tap.uart0(false, 10, b'a');
        tap.uart0(false, 5, b'b');
        assert_eq!(
            tap.lines(Some((200, 100)), 1 << 30, true),
            ["LINUX_EVENTS [[0,10,97,0],[0,10,98,0]]"]
        );
        tap.uart0(false, 400, b'c');
        tap.uart0(false, 300, b'd');
        assert_eq!(
            tap.lines(Some((200, 100)), 1 << 30, true),
            ["LINUX_EVENTS [[700,10,99,0],[700,10,100,0]]"]
        );
    }

    #[test]
    fn the_scanner_uart_goes_out_in_bursts() {
        let mut tap = LinuxTap { on: true, ..LinuxTap::default() };
        let clock = Some((0, 0));
        // Three bytes in one slice and two in the next are one burst.
        for byte in [0xfa, 1, 2] {
            tap.scanner(1000, QUANTUM, byte);
        }
        for byte in [3, 4] {
            tap.scanner(1000 + QUANTUM, QUANTUM, byte);
        }
        // Still open while a byte may yet come: nothing sent.
        assert!(tap.lines(clock, 1000 + 2 * QUANTUM + QUANTUM, false).is_empty() && tap.burst.is_some());
        // A slice without a byte, then another one: it is complete.
        let end = 1000 + 2 * QUANTUM;
        tap.scanner(end + 5 * QUANTUM, QUANTUM, 0xfa);
        assert_eq!(tap.lines(clock, 1 << 30, true), ["LINUX_EVENTS [[3000,12,250,5],[255000,12,250,1]]"]);
        // A burst holds at most 255 bytes (ticks never go back on a channel).
        for n in 0..300u32 {
            tap.scanner(0, QUANTUM, n as u8);
        }
        assert_eq!(tap.lines(clock, 1 << 30, true), ["LINUX_EVENTS [[255000,12,0,255],[255000,12,255,45]]"]);
        // Lines hold a batch each.
        for n in 0..(2 * TAP_BATCH + 7) as u64 {
            tap.uart0(false, n, 65);
        }
        let lines = tap.lines(clock, 1 << 30, false);
        let events: Vec<usize> = lines.iter().map(|l| l.matches("],[").count() + 1).collect();
        assert_eq!(events, [TAP_BATCH, TAP_BATCH, 7]);
        assert!(lines[0].starts_with("LINUX_EVENTS [[0,10,65,0],[3,10,65,0]"));
    }

    #[test]
    fn mcu_events_leave_in_batches_only_when_asked() {
        let frame = |ticks: u64, events: &[[u64; 4]]| Frame {
            ticks,
            events: events.to_vec(),
            ..Frame::default()
        };
        let mut tap = Tap::default();
        assert_eq!(tap.take(&frame(TAP_PERIOD, &[[5, 2, 0xaa, 0]])), None);
        assert!(tap.held.is_empty());

        tap.on = true;
        // The first frame is due at once; later ones wait for the period.
        assert_eq!(
            tap.take(&frame(TAP_PERIOD, &[[5, 2, 0xaa, 0], [9, 4, 0x80, 0xd1]])).as_deref(),
            Some("MCU_EVENTS [[5,2,170,0],[9,4,128,209]]")
        );
        assert_eq!(tap.take(&frame(TAP_PERIOD + 10, &[[TAP_PERIOD + 3, 6, 1, 0]])), None);
        assert_eq!(tap.take(&frame(2 * TAP_PERIOD - 1, &[])), None);
        assert_eq!(
            tap.take(&frame(2 * TAP_PERIOD, &[[2 * TAP_PERIOD, 7, 0, 0]])).as_deref(),
            Some("MCU_EVENTS [[1440003,6,1,0],[2880000,7,0,0]]")
        );
        // A full batch does not wait, and a flush hands over the rest.
        let burst: Vec<[u64; 4]> = (0..TAP_BATCH as u64).map(|n| [n, 1, 65, 0]).collect();
        assert!(tap.take(&frame(2 * TAP_PERIOD + 1, &burst)).is_some());
        assert_eq!(tap.take(&frame(2 * TAP_PERIOD + 2, &[[7, 3, 1, 0]])), None);
        assert_eq!(tap.flush(0).as_deref(), Some("MCU_EVENTS [[7,3,1,0]]"));
        assert_eq!(tap.flush(0), None);
        // Keys and bumper switches travel as masks, like any other event.
        assert_eq!(
            tap.take(&frame(4 * TAP_PERIOD, &[[3 * TAP_PERIOD, 8, 1, 0], [3 * TAP_PERIOD + 1, 9, 3, 0]]))
                .as_deref(),
            Some("MCU_EVENTS [[4320000,8,1,0],[4320001,9,3,0]]")
        );
    }

    #[test]
    fn turntable_follows_the_drive_on_ph0() {
        let mut spindle = Spindle::new();
        // Full drive from second 1, as the kernel starts the motor: past
        // 300 rpm within a second.
        spindle.advance(HZ, Some(0.99));
        assert_eq!((spindle.rpm, spindle.scanning(), spindle.driven), (0.0, false, true));
        spindle.advance(HZ + HZ / 2, Some(0.99));
        assert!(spindle.rpm > 200.0 && spindle.rpm < 300.0, "{}", spindle.rpm);
        spindle.advance(2 * HZ, Some(0.70));
        assert!(spindle.rpm > 300.0, "{}", spindle.rpm);
        spindle.advance(60 * HZ, Some(0.2));
        assert!((spindle.rpm - LDS_NOMINAL_RPM).abs() < 1e-6, "{}", spindle.rpm);
        // Too little drive to turn, and the pin released: the table runs down.
        spindle.advance(120 * HZ, Some(0.70));
        assert_eq!(spindle.rpm, 0.0);
        spindle.advance(121 * HZ, None);
        assert!(spindle.rpm > 200.0 && !spindle.driven, "{}", spindle.rpm);
        spindle.advance(122 * HZ, None);
        assert!(spindle.rpm > 0.0 && spindle.rpm < LDS_DATA_RPM + 5.0, "{}", spindle.rpm);
        spindle.advance(140 * HZ, None);
        assert_eq!(spindle.rpm, 0.0);
    }

    #[test]
    fn scanner_sends_only_while_the_turntable_turns() {
        let slot = |n: u64| [ray(4 * n, 1.0), ray(4 * n + 1, 1.0), ray(4 * n + 2, 1.0), ray(4 * n + 3, 1.0)];
        let mut scene = Scene::new();
        scene.ingest(&slot(0), true);
        assert_eq!((scene.sent, scene.skipped, scene.pose_rays, scene.scan.len()), (0, 0, 0, 0));

        // Half speed: every second slot of the sweep, stamped with that speed.
        scene.spindle.rpm = 150.0;
        for n in 0..8 {
            scene.ingest(&slot(n), true);
        }
        assert_eq!((scene.sent, scene.skipped, scene.pose_rays), (4, 4, 32));
        assert_eq!(scene.frames.len(), 4 * 22);
        assert_eq!(&scene.frames.make_contiguous()[..4], &[250, 161, 0x80, 0x25]);

        // At speed every slot goes out; a faster table cannot send more.
        scene.frames.clear();
        scene.spindle.rpm = 301.0;
        for n in 8..12 {
            scene.ingest(&slot(n), true);
        }
        scene.spindle.rpm = 400.0;
        for n in 12..16 {
            scene.ingest(&slot(n), true);
        }
        assert_eq!((scene.sent, scene.skipped), (12, 4));

        // A sweep that resumes inside a slot waits for the next one.
        scene.spindle.rpm = 0.0;
        scene.ingest(&slot(16), true);
        scene.spindle.rpm = 300.0;
        scene.ingest(&[ray(70, 1.0), ray(71, 1.0), ray(72, 1.0)], true);
        assert_eq!((scene.sent, scene.rays.len()), (12, 1));
    }

    #[test]
    fn turntable_changes_are_worded_once() {
        let mut scene = Scene::new();
        assert_eq!(scene.spin(HZ, None), ["LDS_DATA off t=1.000 rpm=0.0"]);
        assert!(scene.spin(HZ + 1, None).is_empty());
        assert_eq!(scene.spin(2 * HZ, Some(0.99)), ["LDS_MOTOR on t=2.000 drive=0.990"]);
        let lines = scene.spin(3 * HZ, Some(0.99));
        assert_eq!(lines.len(), 2, "{lines:?}");
        assert!(lines[0].starts_with("LDS_DATA on t=3.000 rpm="));
        assert!(lines[1].starts_with("LDS_SPEED t=3.000 rpm="));
        assert!(scene.spin(3 * HZ + HZ / 2, Some(0.99)).is_empty());
        assert_eq!(scene.spin(4 * HZ, Some(0.99)).len(), 1);
        let lines = scene.spin(4 * HZ + 1, None);
        assert_eq!(lines.len(), 1, "{lines:?}");
        assert!(lines[0].starts_with("LDS_MOTOR off t=4.000 rpm="));
        let lines = scene.spin(30 * HZ, None);
        assert_eq!(lines, ["LDS_DATA off t=30.000 rpm=0.0"]);
    }

    #[test]
    fn console_filters_follow_the_reference_patterns() {
        assert_eq!(printable(b"\x1b[1;32mok\x1b[0m\r"), "ok");
        assert_eq!(printable(b"a\x00b\x1b[x"), "a\u{fffd}b\u{fffd}[x");
        for line in [
            "Linux version 3.4.39",
            "APP_DONE",
            "[ 1.0] ttyS2 start up",
            "x chassis.so abc load succ",
            "/bin/Provision.sh: not found",
            "robot mode_change to 5",
            "ButtonPressed",
        ] {
            assert!(milestone_line(line), "{line}");
        }
        for line in ["  APP_DONE", "model change", "chassis.so", "plain text"] {
            assert!(!milestone_line(line), "{line}");
        }
        assert!(safe_mcu("Rockrobo board initialization has finished"));
        assert!(!safe_mcu("version key=1234"));
        assert!(!safe_mcu("init at 0x08001234"));
        assert!(safe_mcu("init at 0x0800"));
        assert!(!safe_mcu("nothing relevant"));
    }

    #[test]
    fn kernel_lines_are_found_in_ram_once_and_format_strings_left_out() {
        let klog = KlogGrep { pattern: b"BogoMIPS".to_vec(), at: 0 };
        let mut ram = vec![0u8; 256];
        let text = b"<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)\n<6>other\nCalibrating... %lu.%02lu BogoMIPS (lpj=%lu)\n<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)\n";
        ram[10..10 + text.len()].copy_from_slice(text);
        assert_eq!(klog.lines(&ram), ["<6>Calibrating delay loop... 48.00 BogoMIPS (lpj=240000)"]);
    }

    #[test]
    fn map_saving_is_seeded_right_after_the_data_partition_is_made() {
        let script = "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\nstart-services\n";
        let seeded = String::from_utf8(seed_map_saving(script.as_bytes()).unwrap()).unwrap();
        assert_eq!(
            seeded,
            "#!/bin/sh\nmount -t tmpfs tmpfs /run\nmount -t tmpfs tmpfs /mnt/data\n\
             mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\nstart-services\n"
        );
        assert!(seed_map_saving(b"#!/bin/sh\nexit 0\n").unwrap_err().contains("app/start"));
    }

    #[test]
    fn ap_speed_is_exact_in_thousandths() {
        assert_eq!(ApSpeed::default().slice_bytes(), 1_600_000);
        assert_eq!(ApSpeed::default().to_string(), "4");
        assert!(ApSpeed::default().is_default());
        assert!(!ApSpeed::parse("1").unwrap().is_default());
        assert_eq!(ApSpeed::parse("1").unwrap().slice_bytes(), 400_000);
        for (text, bytes, shown) in [("1", 400_000, "1"), ("4", 1_600_000, "4"), ("1.5", 600_000, "1.5"), ("0.25", 100_000, "0.25"), ("2.125", 850_000, "2.125"), ("64", 25_600_000, "64")] {
            let speed = ApSpeed::parse(text).unwrap();
            assert_eq!((speed.slice_bytes(), speed.to_string().as_str()), (bytes, shown), "{text}");
        }
        assert!(ApSpeed::parse("4").unwrap().is_default());
        assert!(ApSpeed::parse("4.000").unwrap().is_default());
        for bad in ["0", "0.000", "64.001", "1.0005", "-1", "1e3", "", ".5", "5.", "x", "4x"] {
            assert!(ApSpeed::parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn processor_uart_serializes_tx_writes_and_keeps_later_idle_gaps() {
        let mut link = Link { wire: Some(0), ..Link::default() };
        let frame = Frame { events: vec![[100, 2, 7, 0], [228, 2, 9, 0], [2500, 2, 6, 0]], ..Frame::default() };
        link.receive(&frame, &mut Vec::new()).unwrap();
        for (now, expected) in [(724, None), (725, Some(7)), (1349, None), (1350, Some(9)),
                                (3124, None), (3125, Some(6))] {
            link.mcu_ticks = now;
            assert_eq!(link.next_byte(), expected);
        }
        let mut legacy = Link::default();
        legacy.receive(&frame, &mut Vec::new()).unwrap();
        assert_eq!([legacy.next_byte(), legacy.next_byte(), legacy.next_byte()], [Some(7), Some(9), Some(6)]);
    }

    #[test]
    fn link_clock_and_control_bytes() {
        let mut link = Link::default();
        assert_eq!(link.sample_sync(1_000), 0.0);
        link.last = Some(24_000);
        link.ap_epoch = 24_000;
        link.mcu_epoch = 180_000_000;
        link.mcu_ticks = 180_000_000 + 72_000;
        // 24,000 AP ticks are 72,000 MCU ticks: one millisecond on both sides.
        assert_eq!(link.sample_sync(48_000), 0.0);
        assert_eq!(link.sample_sync(72_000), 1_000.0);
        assert_eq!(link.sync_peak_us, 1_000.0);
        assert_eq!(hex_bytes(&["0a", "FF10"]), Some(vec![0x0a, 0xff, 0x10]));
        assert_eq!(hex_bytes(&["0"]), None);
        assert_eq!(hex_bytes(&["zz"]), None);
        assert_eq!(hex_bytes(&[]), None);
    }

    #[test]
    fn base64_is_the_standard_alphabet_with_padding() {
        let cases = [("", ""), ("f", "Zg=="), ("fo", "Zm8="), ("foo", "Zm9v"), ("foobar", "Zm9vYmFy")];
        for (plain, coded) in cases {
            assert_eq!(base64(plain.as_bytes()), coded);
        }
        assert_eq!(base64(&[0xfb, 0xff, 0xbf]), "+/+/");
    }

    /// A grid with 70 free cells on row 600 from column 500, a wall at (510,
    /// 601) and a cell of another value at (569, 601).
    fn small_grid() -> Vec<u8> {
        let mut grid = vec![0u8; GRID * GRID];
        grid[600 * GRID + 500..600 * GRID + 570].fill(255);
        grid[601 * GRID + 510] = 1;
        grid[601 * GRID + 569] = 7;
        grid
    }

    #[test]
    fn grid_is_cropped_to_its_known_cells_and_run_length_coded() {
        assert_eq!(encode_grid(&vec![0; GRID * GRID]), None);
        // Free 64 + 6; then, on the next row, unknown 10, wall 1, unknown 58,
        // other 1: BF 85 09 40 39 C0.
        assert_eq!(
            encode_grid(&small_grid()).unwrap(),
            "x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA"
        );
    }

    fn info(valid: u8, x: i16, y: i16, yaw: f32, path: &[(i16, i16)]) -> Vec<u8> {
        let mut info = vec![0u8; INFO_PATH + 4 * 8];
        info[0] = valid;
        info[4..6].copy_from_slice(&x.to_le_bytes());
        info[6..8].copy_from_slice(&y.to_le_bytes());
        info[8..12].copy_from_slice(&yaw.to_le_bytes());
        info[0x18..0x1c].copy_from_slice(&(path.len() as u32).to_le_bytes());
        for (i, (px, py)) in path.iter().enumerate() {
            info[INFO_PATH + 4 * i..INFO_PATH + 4 * i + 2].copy_from_slice(&px.to_le_bytes());
            info[INFO_PATH + 4 * i + 2..INFO_PATH + 4 * i + 4].copy_from_slice(&py.to_le_bytes());
        }
        info
    }

    /// A grid with two 3 x 2 floors and a `SharedMapInfo` that divides them.
    fn two_rooms() -> (Vec<u8>, Vec<u8>) {
        let mut grid = vec![0u8; GRID * GRID];
        let mut info = vec![0u8; ROOMS_PLANE + GRID * GRID];
        for y in 600..602 {
            for x in 500..506 {
                grid[y * GRID + x] = 255;
                // The upper bits of the plane are not room numbers.
                info[ROOMS_PLANE + y * GRID + x] = 0x60 | if x < 503 { 1 } else { 2 };
            }
            grid[y * GRID + 506] = 1;
            info[ROOMS_PLANE + y * GRID + 506] = 2;
        }
        info[ROOMS_PLANE + 700 * GRID + 700] = 3;
        (grid, info)
    }

    #[test]
    fn robot_map_rooms_are_sent_only_while_valid_and_only_on_the_floor() {
        let (grid, mut info) = two_rooms();
        let mut map = RobotMap::new(2.0, 0);
        let plain = map.lines(2.0, Ok((grid.clone(), info.clone())));
        assert!(!plain.iter().any(|line| line.starts_with("ROBOT_MAP_ROOMS")), "{plain:?}");
        info[ROOMS_VALID] = 1;
        // Two runs of three per row: (1, 3) (2, 3) twice.
        let words = format!("x=500 y=600 w=6 h=2 cell_mm=50 size=1024 rooms=2 cells=12 rle={}", base64(&[1, 2, 2, 2, 1, 2, 2, 2]));
        assert_eq!(map.lines(4.0, Ok((grid.clone(), info.clone())))[0], format!("ROBOT_MAP_ROOMS t=4.000 {words}"));
        let again = map.lines(6.0, Ok((grid.clone(), info.clone())));
        assert!(again.iter().all(|line| line.starts_with("ROBOT_MAP_POSE")), "{again:?}");
        info[ROOMS_VALID] = 0;
        assert_eq!(map.lines(8.0, Ok((grid.clone(), info.clone())))[0], "ROBOT_MAP_ROOMS t=8.000 rooms=0");
        assert_eq!(map.lines(10.0, Ok((grid.clone(), info.clone()))).len(), 1);
        // A short file has no plane at all.
        info.truncate(INFO_PATH + 8);
        assert_eq!(map.lines(12.0, Ok((grid, info))).len(), 1);
    }

    #[test]
    fn robot_map_lines_say_changes_once_and_send_only_new_path_points() {
        let mut map = RobotMap::new(2.0, 0);
        assert_eq!((map.every, map.next), (48_000_000, 48_000_000));
        assert_eq!(RobotMap::new(2.0, 50_000_000).next, 96_000_000);
        assert_eq!(map.lines(2.0, Err(("GridMap", "absent"))), ["ROBOT_MAP_STATUS t=2.000 state=none file=GridMap"]);
        assert!(map.lines(4.0, Err(("GridMap", "absent"))).is_empty());
        let empty = vec![0u8; GRID * GRID];
        assert_eq!(
            map.lines(6.0, Ok((empty.clone(), info(0, 0, 0, 0.0, &[])))),
            [
                "ROBOT_MAP_STATUS t=6.000 state=empty",
                "ROBOT_MAP_POSE t=6.000 valid=0 x_mm=0 y_mm=0 yaw=0.0000 path=0",
            ]
        );
        let two = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40)]);
        assert_eq!(
            map.lines(8.0, Ok((small_grid(), two.clone()))),
            [
                "ROBOT_MAP_STATUS t=8.000 state=ok",
                "ROBOT_MAP_GRID t=8.000 x=500 y=600 w=70 h=2 cell_mm=50 size=1024 walls=1 free=70 rle=v4UJQDnA",
                "ROBOT_MAP_POSE t=8.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2",
                "ROBOT_MAP_PATH t=8.000 from=0 to=2 pts=10,20;30,-40",
            ]
        );
        // Nothing changed but the time: the pose alone.
        assert_eq!(
            map.lines(10.0, Ok((small_grid(), two))),
            ["ROBOT_MAP_POSE t=10.000 valid=1 x_mm=-982 y_mm=-2200 yaw=0.5000 path=2"]
        );
        let three = info(1, -982, -2200, 0.5, &[(10, 20), (30, -40), (50, 60)]);
        assert_eq!(
            map.lines(12.0, Ok((small_grid(), three)))[1..],
            ["ROBOT_MAP_PATH t=12.000 from=2 to=3 pts=50,60"]
        );
        // A shorter or rewritten path replaces the old one.
        let other = info(1, 5, 6, -1.25, &[(7, 8)]);
        assert_eq!(map.lines(14.0, Ok((small_grid(), other)))[1..], ["ROBOT_MAP_PATH t=14.000 from=0 to=1 pts=7,8"]);
        // A failed read is said once and leaves the memory alone.
        assert_eq!(
            map.lines(16.0, Err(("SharedMapInfo", "busy"))),
            ["ROBOT_MAP_STATUS t=16.000 state=unreadable file=SharedMapInfo reason=busy"]
        );
        assert_eq!(
            map.lines(18.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)])))),
            [
                "ROBOT_MAP_STATUS t=18.000 state=ok",
                "ROBOT_MAP_POSE t=18.000 valid=1 x_mm=5 y_mm=6 yaw=-1.2500 path=1",
            ]
        );
        assert_eq!(
            map.lines(20.0, Ok((vec![0; 10], Vec::new()))),
            ["ROBOT_MAP_STATUS t=20.000 state=unreadable file=GridMap reason=size"]
        );
        // After the file is gone, everything is sent again.
        map.lines(22.0, Err(("GridMap", "absent")));
        assert_eq!(map.lines(24.0, Ok((small_grid(), info(1, 5, 6, -1.25, &[(7, 8)])))).len(), 4);
        // A path count beyond the file is cut to what the file holds.
        let mut long = info(1, 0, 0, 0.0, &[]);
        long[0x18..0x1c].copy_from_slice(&1000u32.to_le_bytes());
        assert!(map.lines(26.0, Ok((empty, long)))[1].ends_with(" path=8"));
        assert_eq!(robot_map_period("0.09"), Err("robot-map SECONDS (0.1 to 3600) or off".into()));
    }
}
