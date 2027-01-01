// SPDX-License-Identifier: Apache-2.0
use super::{ChannelDescriptor, Pose, VirtualDuration, VirtualTime};
use crate::{
    description::ImageKind,
    host::{ApSpeed, LinkConfig, MagneticField},
};
use std::{collections::BTreeMap, num::NonZeroU64, path::PathBuf};

/// Stable key in the selected robot model (for example `ap` or `mcu`).
#[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SlotId(pub String);

/// Functional role of an installed slot. A model designates its focus MCU.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SlotRole {
    ApplicationProcessor,
    Microcontroller,
    Other,
}

/// Fully resolved local artifact selection. OEM alias resolution and builds
/// happen in the caller's adapter, before submitting the configuration.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum SlotImage {
    Vendor {
        artifacts: ImageArtifacts,
    },
    Custom {
        artifacts: ImageArtifacts,
    },
    FirmwareLibrary {
        path: PathBuf,
    },
    /// A register library in place of the processor's image, on its board bus.
    RegisterLibrary {
        path: PathBuf,
    },
}

impl SlotImage {
    /// What the processor itself runs; `None` where a library takes its place.
    pub(crate) fn artifacts(&self) -> Option<&ImageArtifacts> {
        match self {
            Self::Vendor { artifacts } | Self::Custom { artifacts } => Some(artifacts),
            Self::FirmwareLibrary { .. } | Self::RegisterLibrary { .. } => None,
        }
    }
}

/// Emulated input with an explicit kind.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ImageArtifacts {
    Raw(PathBuf),
    Elf(PathBuf),
    /// Today's Linux boot set: a directory with `Image`,
    /// `params`, `fex.bin`, `flat.cpio` and `app/start`, optionally booting
    /// another raw kernel image with the same files.
    BootDirectory {
        root: PathBuf,
        kernel: Option<PathBuf>,
    },
    /// A whole-disk flash image the Linux board boots from, reads and writes.
    FlashImage(PathBuf),
    /// One's own program on a chip that boots it directly: an arm64 `Image`,
    /// its device tree and, optionally, an initial RAM disk.
    Kernel {
        image: PathBuf,
        tree: PathBuf,
        initrd: Option<PathBuf>,
    },
}

impl ImageArtifacts {
    /// Where a Linux chip's ID file lies for this image, if nothing else
    /// names one: in a boot directory, beside a flash image.
    pub fn chip_id_beside(&self) -> Option<PathBuf> {
        let folder = match self {
            Self::BootDirectory { root, .. } => root.as_path(),
            Self::FlashImage(image) => image.parent().unwrap_or(std::path::Path::new("")),
            Self::Raw(_) | Self::Elf(_) | Self::Kernel { .. } => return None,
        };
        Some(folder.join("sid16.bin"))
    }
}

/// Robot assets and backend-independent identity.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RobotModel {
    pub id: String,
    pub sdf: PathBuf,
}

/// What a drawing of a robot needs, as its description gives it: metres and
/// radians in the model frame (origin at the centre of the shell, +X forward,
/// +Y left, +Z up).
#[derive(Clone, Debug, PartialEq)]
pub struct Geometry {
    /// Radius of the shell with its bumper released.
    pub radius: f64,
    /// How high the body reaches.
    pub height: f64,
    /// Width of the front arc that moves with the bumper.
    pub bumper_coverage: f64,
    /// Shell travel that closes a bumper switch.
    pub bumper_trigger: f64,
    /// Left and right drive wheel.
    pub wheels: [Wheel; 2],
    /// Single-ray sensors (floor, wall, proximity), in the description's order.
    pub rangers: Vec<Ranger>,
    pub lidar: Option<Lidar>,
    pub imu: Option<[f64; 3]>,
    pub dock_receivers: Vec<[f64; 3]>,
    /// None without one, or under an attached mop that covers it.
    pub main_brush: Option<MainBrush>,
    /// Left before right.
    pub side_brushes: Vec<SideBrush>,
    /// The fastest the maker's firmware drives: m/s forward and rad/s of turn.
    pub drive_limits: Option<[f64; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MainBrush {
    pub position: [f64; 3],
    pub width: f64,
    pub rpm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SideBrush {
    pub position: [f64; 3],
    pub sweep_radius: f64,
    /// Its speed driving, and following a wall.
    pub rpm_normal: f64,
    pub rpm_wall_follow: f64,
    /// How many evenly spaced blades, and the yaw of one of their tips before
    /// the brush has turned, radians. The second brush of a pair mirrors it.
    pub blades: u8,
    pub blade_yaw: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    pub position: [f64; 3],
    pub radius: f64,
    pub width: f64,
    pub ticks_per_rev: f64,
    pub sample_hz: Option<f64>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Ranger {
    pub name: String,
    pub kind: RangerKind,
    pub position: [f64; 3],
    pub yaw: f64,
    /// Range below which a floor sensor sees floor.
    pub trigger: Option<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RangerKind {
    /// Looks down for drops.
    Floor,
    Wall,
    Proximity,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lidar {
    pub position: [f64; 3],
    pub turret_radius: Option<f64>,
    /// How many ranges a turn gives.
    pub samples: usize,
}

/// Catalog entry for a model, including its active MCU and instrument wiring.
#[derive(Clone, Debug, PartialEq)]
pub struct RobotDescriptor {
    pub model: RobotModel,
    pub slots: BTreeMap<SlotId, SlotRole>,
    pub focus_mcu: Option<SlotId>,
    pub channels: Vec<ChannelDescriptor>,
    pub scenes: Vec<SceneConfig>,
    pub signals: Vec<super::SignalDescriptor>,
    pub geometry: Geometry,
    /// The number recordings carry.
    pub profile: u32,
    /// The processor slots, the navigating one first.
    pub processors: Vec<ProcessorInfo>,
    /// Whether a run of firmware libraries tells the robot's own map and the
    /// path it believes.
    pub library_robot_map: bool,
    /// Whether the emulated Linux chip has an ID of its own, which a run can be
    /// given a file of ([`BoardOptions::chip_id_file`]).
    pub chip_id: bool,
    /// Every set of processors a session of this robot may fill.
    pub choices: Vec<BTreeMap<SlotId, ImageKind>>,
    /// Why the robot's sets hold firmware libraries only.
    pub libraries_only: Option<String>,
    /// The names of the ports, buses and timers of the board, each under the
    /// word the views ask for it by; none where the wiring is not described.
    pub board_names: BTreeMap<&'static str, String>,
    /// The panel keys it has, of `start`, `dock` and `spot`.
    pub buttons: Vec<&'static str>,
    /// The description wires the keys; they are not the software's stand-ins.
    pub keys_on_robot: bool,
    /// The commands a run of its flash image takes.
    pub commands: &'static [super::RobotCommand],
    /// The parts a hand can take off it, each with whether it is on when a run
    /// starts.
    pub removable: Vec<(super::Removable, bool)>,
}

/// What an app shows of one processor slot.
#[derive(Clone, Debug, PartialEq)]
pub struct ProcessorInfo {
    pub slot: SlotId,
    /// The description's role: `navigation`, `motion` or `both`.
    pub role: &'static str,
    /// None where the description does not know it.
    pub chip: Option<String>,
    pub core: Option<&'static str>,
    /// Whether it runs Linux; none where neither the description nor the
    /// chip tells.
    pub linux: Option<bool>,
    /// The forms its image comes in; none where it cannot be emulated.
    pub images: &'static [ImageForm],
    /// For a processor that can be emulated or virtualised; none for the rest.
    pub cpu: Option<CpuChoices>,
}

/// What this computer offers a processor that can be emulated or virtualised.
/// Emulating it is always offered.
#[derive(Clone, Debug, PartialEq)]
pub struct CpuChoices {
    /// Why it cannot be virtualised here.
    pub virtualize_refused: Option<String>,
}

/// One form of an emulated processor's image.
#[derive(Clone, Debug, PartialEq)]
pub struct ImageForm {
    /// `flash`, or `boot_directory` with its optional `kernel`, or `flash_image`.
    pub files: &'static [&'static str],
    /// The sentence to show for a chosen file.
    pub warning: Option<crate::messages::Message<'static>>,
    /// Whether "Map saving" goes with it.
    pub map_saving: bool,
    /// Whether a run tells the robot's own map and the path it believes.
    pub robot_map: bool,
    /// Whether the run's Linux console takes what is typed.
    pub console_input: bool,
}

/// Resolved scene asset and initial placement.
#[derive(Clone, Debug, PartialEq)]
pub struct SceneConfig {
    pub asset: PathBuf,
    pub start: StartPose,
}

#[derive(Clone, Debug, PartialEq)]
pub enum StartPose {
    Dock,
    World(Pose),
}

/// The options of an emulated board: of its Linux processor and of a test
/// bench. A session without such a board refuses one that is set.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardOptions {
    /// How much guest code a 0.5 ms slice of AP time buys, as a multiple of
    /// the original model's (see `ApSpeed`; the default is 4).
    pub ap_speed: ApSpeed,
    /// The phone app's "Map saving" on the robot's fresh data partition.
    pub map_saving: bool,
    /// Overrides the scene's magnetic field, in microtesla.
    pub magnetic_field_ut: Option<MagneticField>,
    /// For a test bench: publish the board's sensor view as signals under the
    /// names of `docs/firmware-names.md`, and allow any virtual time as a
    /// `run_until` deadline (the board pauses at the first AP slice at or
    /// after it).
    pub board_access: bool,
    /// The one time at which a Start/Clean press may be asked for before the
    /// start, and at which it then lands exactly. A board that boots Linux
    /// takes no other timed input but faults.
    pub start_press_at: Option<VirtualTime>,
    /// Write what the Linux processor receives, with the true pose, to this
    /// file, for `sweepersim-slam-replay`.
    pub record_slam: Option<PathBuf>,
    /// The MCU alone: nothing stands in for the Linux processor on its link.
    pub without_stand_in: bool,
    /// The file of the Linux chip's 16-byte ID, in place of the one beside its
    /// image. Only its path is ever held here.
    pub chip_id_file: Option<PathBuf>,
    /// How a processor that can be emulated or virtualised is run.
    pub cpu: sweepersim_cpu::Choice,
}

/// The options of a session of firmware libraries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LibraryOptions {
    /// The processor link of a two-processor robot, instead of same-step
    /// delivery.
    pub link: Option<LinkConfig>,
    /// Record what each library is given and returns.
    pub record: Option<RecordInputs>,
    /// The directory where the slots' persistent storage is read from and
    /// written back to.
    pub storage: Option<PathBuf>,
}

/// A recording of what the libraries are given and answer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordInputs {
    pub path: PathBuf,
    /// First step (1 ms) recorded. A replay starts its libraries fresh, so
    /// only a recording from 0 reproduces a stateful firmware.
    pub from_ms: u64,
    /// First step not recorded.
    pub to_ms: Option<u64>,
    /// Recording ends at the first step boundary past this size.
    pub max_bytes: u64,
    /// Only the steps of one slot, 0 AP or 1 MCU.
    pub slot: Option<u8>,
}

/// Host pacing as a cap. Factor is thousandths of real time (1500 = 1.5×).
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Pace {
    RealTime,
    Factor(NonZeroU64),
    Maximum,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Coupling {
    Serial,
    Parallel,
}

/// Memory budget includes retained event payloads and indexing overhead.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RecordingConfig {
    pub max_trace_bytes: NonZeroU64,
    pub signal_interval: Option<VirtualDuration>,
}

/// All resolved choices used to build a session. The model selects hardware
/// profiles; the contract does not expose backend IPC or library internals.
#[derive(Clone, Debug, PartialEq)]
pub struct SessionConfig {
    pub robot: RobotModel,
    pub scene: SceneConfig,
    pub slots: BTreeMap<SlotId, SlotImage>,
    pub seed: u64,
    pub pace: Pace,
    pub coupling: Coupling,
    pub recording: RecordingConfig,
    /// The pack's state of charge at time zero, 0..1; none is the model's.
    pub battery_soc: Option<f64>,
    pub board: BoardOptions,
    pub libraries: LibraryOptions,
    /// End of the timeline. Execution stops there (state Stopped, reason
    /// `End`) and no deadline may lie beyond it. Backends that fix their
    /// horizon when they load need it to land a deadline exactly; `None`
    /// leaves the timeline open.
    pub end: Option<VirtualTime>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RunMode {
    /// The robot's own images on emulated processors.
    VendorImages,
    /// Images of the caller's own on emulated processors.
    OwnImages,
    /// Firmware libraries for every processor.
    FirmwareLibraries,
    /// Register libraries for some or all of an emulated board's processors.
    RegisterLibraries,
}

impl SessionConfig {
    /// Classify the supported image combinations. The host still
    /// validates slot completeness, formats, and actual backend availability.
    pub fn mode(&self) -> Option<RunMode> {
        classify_images(self.slots.values())
    }
}

fn classify_images<'a>(images: impl IntoIterator<Item = &'a SlotImage>) -> Option<RunMode> {
    let mut processor = false;
    let mut native = false;
    let mut vendor = false;
    let mut custom = false;
    for image in images {
        match image {
            SlotImage::FirmwareLibrary { .. } => native = true,
            SlotImage::RegisterLibrary { .. } => processor = true,
            SlotImage::Vendor { .. } => vendor = true,
            SlotImage::Custom { .. } => custom = true,
        }
    }
    if processor {
        return (!native).then_some(RunMode::RegisterLibraries);
    }
    match (native, vendor, custom) {
        (true, false, false) => Some(RunMode::FirmwareLibraries),
        (false, _, true) => Some(RunMode::OwnImages),
        (false, true, false) => Some(RunMode::VendorImages),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_chip_id_file_lies_in_a_boot_directory_or_beside_a_flash_image() {
        let directory = ImageArtifacts::BootDirectory {
            root: "boot".into(),
            kernel: None,
        };
        let image = ImageArtifacts::FlashImage("disk/emmc.img".into());
        let beside = |of: &ImageArtifacts| of.chip_id_beside();
        assert_eq!(beside(&directory), Some(PathBuf::from("boot/sid16.bin")));
        assert_eq!(beside(&image), Some(PathBuf::from("disk/sid16.bin")));
        assert_eq!(beside(&ImageArtifacts::Raw("mcu.bin".into())), None);
    }

    #[test]
    fn vendor_and_own_images_share_emulated_mode_family() {
        let vendor = SlotImage::Vendor {
            artifacts: ImageArtifacts::Raw("oem.bin".into()),
        };
        let custom = SlotImage::Custom {
            artifacts: ImageArtifacts::Elf("own.elf".into()),
        };
        let native = SlotImage::FirmwareLibrary {
            path: "control.dylib".into(),
        };
        assert_eq!(classify_images([&vendor]), Some(RunMode::VendorImages));
        assert_eq!(
            classify_images([&vendor, &custom]),
            Some(RunMode::OwnImages)
        );
        assert_eq!(classify_images([&native]), Some(RunMode::FirmwareLibraries));
        assert_eq!(classify_images([&custom, &native]), None);
        assert_eq!(classify_images([]), None);
    }
}
