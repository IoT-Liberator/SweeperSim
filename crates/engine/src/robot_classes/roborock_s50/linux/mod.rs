// SPDX-License-Identifier: Apache-2.0
//! The S50's Linux half: the R16 running the OEM image or a register library
//! in its place, the scanner it reads, its compass and console, and its end of
//! the serial link to the motion controller, which it knows as an [`Mcu`] only.
//! The robot's class turns it one slice at a time ([`LinuxHalf::turn`]).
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

mod ap_speed;
mod apps_text;
mod half;
mod inputs;
mod slices;
mod mcu_steps;
mod output;
mod boot_flash;
mod boot_image;
mod command;
mod compass;
mod console;
mod lds;
mod maker_kernel;
mod map_publish;
pub(crate) mod maps;
mod mcu_link;
mod report;
mod taps;

pub use ap_speed::*;
pub(crate) use apps_text::{command as apps_command, event_rows, line as apps_line, write as apps_write, FAULT_USAGE};
pub(crate) use half::LinuxHalf;
pub(crate) use slices::Turns;
pub(crate) use command::*;
pub(crate) use console::McuLines;
pub(crate) use lds::*;
pub(crate) use map_publish::*;
pub(crate) use report::*;

use half::*;
use boot_image::*;
use console::*;
use mcu_link::*;
use taps::*;

use crate::processor::{
    allwinner_r16::{Boot, Options as ChipOptions, WorkerConfig, R16, RAM, RAM_SIZE},
    Happened, HostCost, Inspect, Inspected, Point, Processor, Reading, Value,
};
use crate::observe::telemetry::Recorder as Telemetry;
use crate::robot_classes::roborock_s50::link::{ApInputs, FromMcu, Mcu, RaySample};
use crate::robot_classes::roborock_s50::linux::maps::{GuestMaps, Miss, PageCache, NAMES};
use crate::sensors::lidar::Table;
use crate::session::{VirtualDuration, VirtualTime};
use crate::slam::{record::{self as slam_record, Epochs, Recorder}, AP_HZ};
use crate::tick;
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

/// The R16's counter, 24 MHz.
pub(crate) const AP_CLOCK: tick::Clock = tick::Clock::new(AP_HZ);
const HZ: u64 = AP_HZ;
/// AP time committed per scheduling slice, and the code budget that goes with
/// it at `--ap-speed 1` (the scale of `ApSpeed`, not its default).
const QUANTUM: u64 = 12_000;
const SLICE_BYTES: i64 = 400_000;
/// The MCU is stepped every 2 ms of AP time unless AP bytes are waiting.
const PEER_QUANTUM: u64 = 48_000;
/// Wall-clock pacing settles in batches of at least 20 ms of AP time.
const PACE_QUANTUM: u64 = 480_000;
/// MCU ticks (72 MHz) the motion firmware runs before the AP opens the link.
const MCU_BOOT: u64 = 180_000_000;
/// When an unattended run presses Start/Clean.
pub(crate) const PRESS_AT: VirtualTime = VirtualTime(120_000_000_000);
const CLEAN_AT: u64 = PRESS_AT.0 / 1_000_000_000 * HZ;
const SCAN_PERIOD: u64 = 960_000;
const POSE_PERIOD: u64 = 4_800_000;
/// How long a panel key is held.
pub(crate) const KEY_HOLD: VirtualDuration = VirtualDuration(250_000_000);
const KEY_MS: u32 = (KEY_HOLD.0 / 1_000_000) as u32;

/// What the AP's Linux starts from.
#[derive(Clone, Debug)]
pub(crate) enum BootSource {
    /// A directory holding Image, params, fex.bin, flat.cpio and app/start.
    Directory(PathBuf),
    /// A whole-disk flash image, which the robot reads and writes.
    Flash(PathBuf),
}

pub(crate) struct Config {
    pub robot: std::sync::Arc<crate::robot::Robot>,
    /// A register library in the R16's place; nothing boots then.
    pub library: Option<PathBuf>,
    /// Bytes from the MCU reach the AP no faster than the wire carries them.
    pub paced_link: bool,
    pub boot: BootSource,
    /// Raw ARM Image linked for this board, used as supplied, with a boot
    /// directory only.
    pub kernel: Option<PathBuf>,
    /// The complete lidar command, including optional scene members.
    pub scene: String,
    /// Headless override. The app supplies the field in the command.
    pub magnetic_field_ut: Option<crate::scene::grid_boxes::MagneticField>,
    pub unicorn_lib: PathBuf,
    pub shim_dir: PathBuf,
    /// The `sweepersim-unicorn-worker` executable; found next to this one when `None`.
    pub worker: Option<PathBuf>,
    /// The AP tick at which the run ends; `None` runs until it is stopped.
    pub end: Option<u64>,
    /// Press Start/Clean at 120 s and check the service milestones at the end.
    pub auto_clean: bool,
    /// Never let committed AP time run ahead of the wall clock.
    pub realtime: bool,
    /// Run the MCU beside the AP instead of in turns with it.
    pub parallel: bool,
    /// Send the MCU's UART, SPI and GPIO events out from its first tick.
    pub trace: bool,
    /// Guest code per slice (`--ap-speed`); the default is N = 4.
    pub ap_speed: ApSpeed,
    /// Start the robot's Linux with the phone app's "Map saving" setting on
    /// (`--map-saving`). Off leaves the boot exactly as it was.
    pub map_saving: bool,
}

/// How the run was set up, as its first reports say it.
fn input_banner(out: &mut Listener, digest: &str, custom: bool, boot: &BootSource, world: compass::WorldField) -> Result<(), String> {
    let source = if custom { "option" } else { "default" };
    out(0, Report::Setup(match boot {
        BootSource::Directory(_) => format!("Raw Image sha256={digest} source={source} · FEX · ATAGS · initramfs"),
        BootSource::Flash(_) => format!("Kernel sha256={digest} source=flash image"),
    }))?;
    out(0, Report::Setup(world.banner()))
}

impl LinuxHalf {
    /// The half switched off at time zero, with what `publish` asks to see.
    pub(crate) fn open(
        config: &Config,
        publish: Publish,
        recorder: Option<Telemetry>,
        open_mcu: impl OpenMcu,
    ) -> Result<Self, String> {
        let mut half = LinuxHalf::wired(config, recorder, open_mcu)?;
        half.robot_map = publish.robot_map.map(|seconds| RobotMap::new(seconds, 0));
        if publish.board_view || publish.battery_soc.is_some() {
            half.mcu.configure(publish.battery_soc, publish.board_view)?;
        }
        if let Some((path, scene)) = &publish.record_slam {
            let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
            let mut header = slam_record::header_for(&config.robot, &config.robot.name, scene);
            header.push(half.compass.world.header());
            half.slam = Some(Recorder::new(std::io::BufWriter::new(file), &header)?);
            half.scene.keep_ticks = true;
        }
        Ok(half)
    }

    /// Say how the run is set up, before anything runs.
    pub(crate) fn announce(&self, config: &Config, out: &mut Listener) -> Result<(), String> {
        // The host field stays last: comparisons of runs drop it.
        // The speed is always stated, so a log says which speed made it.
        if config.library.is_some() {
            out(0, Report::Setup("PROCESSOR ap=native-r16".into()))?;
        } else {
            let speed = format!(" · AP speed {}x", config.ap_speed);
            let engine = format!("UNICORN 2.1.4 ARMv7-A Cortex-A7 · sun8i · 512 MiB · explore{speed} · sweepersim-unicorn-worker");
            out(0, Report::Setup(engine))?;
            input_banner(out, &self.image_sha256, config.kernel.is_some(), &config.boot, self.compass.world)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
