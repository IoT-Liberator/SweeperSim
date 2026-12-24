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
//! `sweepersim-unicorn-worker` process, one quantum per request (`allwinner_r16::worker`). Guest
//! RAM is shared memory, read here with no copy. Everything else, and every
//! decision this loop makes, is here.

pub(crate) mod maps;
pub(crate) mod peer;
pub(crate) mod worker;
mod compass;
mod processor;
use processor::Processor;

use crate::allwinner_r16::maps::{GuestMaps, Miss, PageCache, NAMES};
use crate::sensors::lidar::Table;
use crate::{slam::AP_HZ, tick};

/// The R16's counter, 24 MHz.
pub(crate) const AP_CLOCK: tick::Clock = tick::Clock::new(AP_HZ);
use crate::allwinner_r16::peer::{ApInputs, Frame, Peer, RaySample};
use crate::allwinner_r16::worker::{Soc, WorkerConfig};
use crate::slam::record::{self as slam_record, Epochs, Recorder};
use sweepersim_worker_link::proto::{path, InitRequest, QuantumReply, QuantumRequest, NOTIFY_DECISION, TRACE_POWER_BUS, TRACE_QMC_READ};
use sweepersim_worker_link::ring::{ARISC_OVERFLOW, ARISC_SERVICE, DLDO_MV, GUEST_POWER, MCU_IDLE, QMC_READ, TWI_ACK, UART_TX};
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

mod ap_speed;
mod boot_flash;
mod boot_image;
mod console;
mod lds;
mod taps;
mod mcu_link;
mod map_publish;
mod board;
mod board_output;
mod board_mcu;
mod board_commands;
mod board_loop;
pub use ap_speed::*;
use boot_image::*;
use console::*;
pub(crate) use lds::*;
use taps::*;
use mcu_link::*;
pub(crate) use map_publish::*;
use board::*;

const HZ: u64 = 24_000_000;
/// AP time committed per scheduling slice, and the code budget that goes with
/// it at `--ap-speed 1` (the scale of `ApSpeed`, not its default).
const QUANTUM: u64 = 12_000;
const SLICE_BYTES: i64 = 400_000;


/// The MCU is stepped every 2 ms of AP time unless AP bytes are waiting.
const PEER_QUANTUM: u64 = 48_000;
/// Wall-clock pacing settles in batches of at least 20 ms of AP time.
const PACE_QUANTUM: u64 = 480_000;
/// MCU ticks (72 MHz) the board firmware runs before the AP opens the link.
const MCU_BOOT: u64 = 180_000_000;
const CLEAN_AT: u64 = 120 * HZ;
const SCAN_PERIOD: u64 = 960_000;
const POSE_PERIOD: u64 = 4_800_000;






const RAM: u32 = 0x4000_0000;
const RAM_SIZE: usize = 512 << 20;
/// Kernel virtual address of the first RAM byte.
const LOWMEM: u32 = 0xc000_0000;
const WFI: [u8; 4] = [0x03, 0xf0, 0x20, 0xe3];
const KEY_MS: u32 = 250;

/// What the AP's Linux starts from.
#[derive(Clone, Debug)]
pub(super) enum BootSource {
    /// A directory holding Image, params, fex.bin, flat.cpio and app/start.
    Directory(PathBuf),
    /// A whole-disk flash image, which the robot reads and writes.
    Flash(PathBuf),
}

pub(super) struct Config {
    pub robot: std::sync::Arc<crate::robot::Robot>,
    pub registers: crate::sil::register_library::Selection,
    pub boot: BootSource,
    /// Raw ARM Image linked for this board, used as supplied, with a boot
    /// directory only.
    pub kernel: Option<PathBuf>,
    pub firmware: PathBuf,
    /// The complete lidar command, including optional scene members.
    pub scene: String,
    /// Headless override. The app supplies the field in the command.
    pub magnetic_field_ut: Option<crate::scene::grid_boxes::MagneticField>,
    pub unicorn_lib: PathBuf,
    pub shim_dir: PathBuf,
    /// The `sweepersim-unicorn-worker` executable; found next to this one when `None`.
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

fn input_banner(out: &mut dyn Write, digest: &str, custom: bool, boot: &BootSource, world: compass::WorldField) -> Result<(), String> {
    let source = if custom { "option" } else { "default" };
    say(out, match boot {
        BootSource::Directory(_) => format!("Raw Image sha256={digest} source={source} · FEX · ATAGS · initramfs"),
        BootSource::Flash(_) => format!("Kernel sha256={digest} source=flash image"),
    })?;
    say(out, world.banner())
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
    fn parse(words: &[&str], floors: &[String]) -> Option<Self> {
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
        crate::physics::disturbances::Disturbance::from_spec(&spec, false, &[], floors).ok()?;
        Some(Self { id: Some(id.parse().ok()?), at: optional(at)?.map_or(0, |ns| AP_CLOCK.cycles(tick::at_ns(ns))), spec })
    }
}

/// Boot the board and run it until the virtual duration elapses or `control`
/// yields `quit`. Everything the observer needs is written to `emit` one line
/// at a time, with what `publish` asks for as well.
pub(super) fn run_publishing(
    config: Config,
    publish: Publish,
    recorder: Option<crate::observe::telemetry::Recorder>,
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
    // The host field stays last: comparisons of runs drop it.
    // The speed is always stated, so a log says which speed made it.
    if config.registers.ap.is_some() {
        say(emit, "PROCESSOR ap=native-r16")?;
    } else {
        let speed = format!(" · AP speed {}x", config.ap_speed);
        say(emit, format!("UNICORN 2.1.4 ARMv7-A Cortex-A7 · sun8i · 512 MiB · explore{speed} · sweepersim-unicorn-worker"))?;
        input_banner(emit, &board.image_sha256, config.kernel.is_some(), &config.boot, board.compass.world)?;
    }
    if config.registers.mcu.is_some() { say(emit, "PROCESSOR mcu=native-f103")?; }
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
mod tests;
