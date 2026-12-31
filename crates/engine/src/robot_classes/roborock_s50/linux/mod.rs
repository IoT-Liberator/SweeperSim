// SPDX-License-Identifier: Apache-2.0
//! The S50's Linux half: the R16 running the OEM image or a register library
//! in its place, the scanner it reads, its compass and console, and its end of
//! the serial link to the motion controller, of which it sees only the reports.
//! The robot's class turns it with the motion half, one slice at a time.
//!
//! The architected 24 MHz counter is the only source of virtual time. Wall
//! time can delay a commit, never advance it, so a run is reproducible on any
//! host.

use sweepersim_error::{Context, Error};
mod boot_flash;
mod boot_image;
mod compass;
mod console;
mod half;
mod inputs;
mod intake;
mod lds;
mod maker_kernel;
mod map_publish;
pub(crate) mod maps;
mod mcu_link;
mod output;
mod report;
mod report_lines;
mod slices;
mod taps;

pub(crate) use crate::host::{MapGrid, MapRead};
pub(crate) use console::McuLines;
pub(crate) use half::LinuxHalf;
use lds::*;
pub(crate) use map_publish::*;
pub(crate) use report::*;
pub(crate) use report_lines::line as report_line;

use boot_image::*;
use console::*;
use half::*;
use mcu_link::*;
use taps::*;

use crate::observe::telemetry::Recorder as Telemetry;
use crate::processor::{
    allwinner_r16::{
        ApSpeed, Boot, Options as ChipOptions, WorkerConfig, AP_CLOCK, R16, RAM, RAM_SIZE,
    },
    Happened, HostCost, Point, Processor, Reading, Value,
};
use crate::robot_classes::roborock_s50::link::{ApInputs, FromMcu, RaySample};
use crate::robot_classes::roborock_s50::linux::maps::{GuestMaps, Miss, PageCache, NAMES};
use crate::sensors::lidar::{Spindle, Table};
use crate::session::VirtualDuration;
use crate::slam::{
    record::{self as slam_record, Epochs, Recorder},
    AP_HZ,
};
use crate::tick;
use std::collections::{BTreeMap, VecDeque};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

const HZ: u64 = AP_HZ;
/// AP time committed per scheduling slice.
pub(crate) const QUANTUM: u64 = 12_000;
/// Wall-clock pacing settles in batches of at least 20 ms of AP time.
const PACE_QUANTUM: u64 = 480_000;
/// MCU ticks (72 MHz) the motion firmware runs before the AP opens the link.
pub(crate) const MCU_BOOT: u64 = 180_000_000;
const SCAN_PERIOD: u64 = 960_000;
const POSE_PERIOD: u64 = 4_800_000;
/// How long a panel key is held.
pub(crate) const KEY_HOLD: VirtualDuration = VirtualDuration(250_000_000);
pub(crate) const KEY_MS: u32 = (KEY_HOLD.0 / 1_000_000) as u32;

/// What the AP's Linux starts from.
#[derive(Clone, Debug)]
pub(crate) enum BootSource {
    /// A directory holding Image, params, fex.bin, flat.cpio and app/start.
    Directory(PathBuf),
    /// A whole-disk flash image, which the robot reads and writes.
    Flash(PathBuf),
}

pub(crate) struct Config {
    pub robot: std::sync::Arc<crate::description::Robot>,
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
    pub magnetic_field_ut: Option<crate::scene::geometry_files::MagneticField>,
    pub unicorn_lib: PathBuf,
    pub shim_dir: PathBuf,
    /// The `sweepersim-unicorn-worker` executable; found next to this one when `None`.
    pub worker: Option<PathBuf>,
    /// The AP tick at which the run ends; `None` runs until it is stopped.
    pub end: Option<u64>,
    /// The AP tick of the Start/Clean press the run was given before its start:
    /// such a run is unattended and checks the service milestones at its end.
    pub press_at: Option<u64>,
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
    /// The chip ID file given for this run; else the one beside the image.
    pub chip_id_file: Option<PathBuf>,
}

/// How the run was set up, as its first reports say it.
fn input_banner(
    out: &mut Listener,
    digest: &str,
    custom: bool,
    boot: &BootSource,
    world: compass::WorldField,
) -> Result<(), Error> {
    let source = if custom { "option" } else { "default" };
    out(
        0,
        Report::Setup(match boot {
            BootSource::Directory(_) => {
                format!("Raw Image sha256={digest} source={source} · FEX · ATAGS · initramfs")
            }
            BootSource::Flash(_) => format!("Kernel sha256={digest} source=flash image"),
        }),
    )?;
    out(0, Report::Setup(world.banner()))
}

impl LinuxHalf {
    /// Publish the robot's map and the slam record, as `publish` asks.
    pub(crate) fn publish(&mut self, config: &Config, publish: Publish) -> Result<(), Error> {
        self.robot_map = publish.robot_map.map(|seconds| RobotMap::new(seconds, 0));
        if let Some((path, scene)) = &publish.record_slam {
            let file = std::fs::File::create(path).context(path.display())?;
            let mut header = slam_record::header_for(&config.robot, &config.robot.name, scene);
            header.push(self.compass.world.header());
            self.slam = Some(Recorder::new(std::io::BufWriter::new(file), &header)?);
            self.scene.keep_ticks = true;
        }
        Ok(())
    }

    /// Say how the run is set up, before anything runs.
    pub(crate) fn announce(&self, config: &Config, out: &mut Listener) -> Result<(), Error> {
        // The host field stays last: comparisons of runs drop it.
        // The speed is always stated, so a log says which speed made it.
        if config.library.is_some() {
            out(0, Report::Setup("PROCESSOR ap=native-r16".into()))?;
        } else {
            let speed = format!(" · AP speed {}x", config.ap_speed);
            let engine = format!("UNICORN 2.1.4 ARMv7-A Cortex-A7 · sun8i · 512 MiB · explore{speed} · sweepersim-unicorn-worker");
            out(0, Report::Setup(engine))?;
            input_banner(
                out,
                &self.image_sha256,
                config.kernel.is_some(),
                &config.boot,
                self.compass.world,
            )?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
