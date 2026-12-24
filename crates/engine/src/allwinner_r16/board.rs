// SPDX-License-Identifier: Apache-2.0
//! The emulated board: its state, and how it is opened.

use super::*;
use crate::processor::PointKind::{self, Circuit, Serial};

/// The LDS wire format of this board addresses 360 samples per turn (90
/// slots of four, see `encode_lds`). A scanner with another count would fold
/// onto the same slots, so the board refuses such a model before it starts.
/// A model without a scanner has the reference 360 bins and passes.
pub(super) fn check_scanner(sensor: &crate::sensors::lidar::Sensor, model: &str) -> Result<(), String> {
    if sensor.bins == 360 {
        return Ok(());
    }
    Err(format!(
        "the R16 board's LDS wire format addresses 360 samples per turn; model {model} has {}",
        sensor.bins
    ))
}

pub(super) type Slam = Recorder<std::io::BufWriter<std::fs::File>>;

/// What a boot loader would have put into RAM, and the register that
/// points the kernel at its board description.
pub(super) struct BootImage {
    pub(super) kernel_offset: usize,
    pub(super) kernel: Vec<u8>,
    /// `(RAM offset, bytes)` of everything else.
    pub(super) loads: Vec<(usize, Vec<u8>)>,
    pub(super) r2: u32,
}

fn prepare_directory(config: &Config, root: &Path) -> Result<BootImage, String> {
    let image = kernel(config)?;
    let mut params = asset(root, "params")?;
    if !(52..0x7f00).contains(&params.len()) {
        return Err("invalid boot parameter block".into());
    }
    let fex = asset(root, "fex.bin")?;
    if fex.len() > 0x0800_0000 - 0x0300_0000 {
        return Err("invalid FEX length".into());
    }
    let mut script = asset(root, "app/start")?;
    if config.map_saving {
        script = seed_map_saving(&script)?;
    }
    let initrd = initramfs(&asset(root, "flat.cpio")?, &script)?;
    if initrd.len() > RAM_SIZE - 0x0800_0000 {
        return Err("initramfs does not fit in RAM".into());
    }
    if params.starts_with(&DTB_MAGIC) {
        set_initrd_range(&mut params, RAM + 0x0800_0000, initrd.len() as u32)?;
    } else {
        params[48..52].copy_from_slice(&(initrd.len() as u32).to_le_bytes());
    }
    Ok(BootImage {
        kernel_offset: 0x8000,
        kernel: image,
        loads: vec![(0x100, params), (0x0300_0000, fex), (0x0800_0000, initrd)],
        r2: RAM + 0x100,
    })
}

/// The AP's points that the S50's board is wired to.
pub(super) struct Points {
    pub(super) console: Point,
    pub(super) scanner: Point,
    pub(super) mcu: Point,
    /// High while the application processor's kernel is idle.
    pub(super) mcu_idle: Point,
    pub(super) scanner_motor: Point,
    pub(super) compasses: Vec<Point>,
    /// DLDO1 to DLDO4.
    supplies: [Point; 4],
}

impl Points {
    fn of(chip: &dyn Processor, compasses: &compass::Compass) -> Result<Self, String> {
        Ok(Self {
            console: chip.point("UART0", Serial)?,
            scanner: chip.point("UART1", Serial)?,
            mcu: chip.point("UART2", Serial)?,
            mcu_idle: chip.point("PG13", PointKind::Pin)?,
            scanner_motor: chip.point("PH0", PointKind::PwmPin)?,
            compasses: compasses
                .circuits
                .iter()
                .map(|c| chip.point(&format!("{}.field", c.name), Circuit))
                .collect::<Result<_, _>>()?,
            supplies: [
                chip.point("pmic.dldo1", Circuit)?,
                chip.point("pmic.dldo2", Circuit)?,
                chip.point("pmic.dldo3", Circuit)?,
                chip.point("pmic.dldo4", Circuit)?,
            ],
        })
    }

    /// The number of a DLDO supply, 1 to 4.
    pub(super) fn supply(&self, point: Point) -> u64 {
        self.supplies.iter().position(|&p| p == point).map_or(0, |at| at as u64 + 1)
    }
}

/// The S50's AXP223 as its boot loader leaves it. The regulator switches and
/// voltage selectors reproduce the idle regulator readback on one S50; the
/// input status is inferred from its power-supply read during cleaning (ACIN
/// present and usable, VBUS absent, battery present and, at zero current, the
/// direction bit Linux shows as battery online).
pub(super) fn power_controller() -> sweepersim_worker_link::circuit::Circuit {
    let registers: [(u8, u8); 20] = [
        (0x00, 0xc4),
        (0x01, 0x20),
        (0x10, 0xff), // DC5LDO, DCDC1..5 and ALDO1..2 on
        (0x12, 0x18), // DLDO1..2 on, DC1SW, DLDO3..4 and ELDO1..3 off
        (0x13, 0x80), // ALDO3 on
        (0x15, 26),   // DLDO1 and DLDO2 at 3.3 V, other D/ELDOs at 0.7 V
        (0x16, 26),
        (0x1c, 4),    // DC5LDO at 1.1 V
        (0x21, 17),   // 3.3, 1.1, 1.14, 1.1, 1.5 V
        (0x22, 25),
        (0x23, 27),
        (0x24, 25),
        (0x25, 10),
        (0x28, 26),   // ALDO1..3 at 3.3, 2.5, 3.0 V
        (0x29, 18),
        (0x2a, 23),
        // Both GPIO LDOs are disabled. Linux displays their reset selectors
        // as 3.8 V even with the outputs off.
        (0x90, 7),
        (0x91, 31),
        (0x92, 7),
        (0x93, 31),
    ];
    registers.iter().fold(sweepersim_worker_link::circuit::Circuit::new("pmic", "axp22x", &[]), |pmic, (reg, value)| {
        pmic.with(&format!("{reg:#04x}"), format_args!("{value:#04x}"))
    })
}

/// What is wired to the AP on the S50's board.
fn board_circuits(compass: &compass::Compass) -> Vec<sweepersim_worker_link::circuit::Circuit> {
    compass.circuits.iter().cloned().chain([power_controller()]).collect()
}

pub(super) struct Board {
    pub(super) image_sha256: String,
    /// The AP.
    pub(super) chip: Box<dyn LinuxChip>,
    /// Where the AP meets the rest of the board.
    pub(super) points: Points,
    /// The AP's events of one slice; kept for its storage.
    pub(super) happened: Vec<Happened>,
    /// The AP's idle line as the MCU last got it: low until the AP drives it high.
    pub(super) mcu_idle: bool,
    /// Code budget of a slice (`--ap-speed`); converts executed code to AP time.
    pub(super) slice_bytes: i64,
    /// AP counter, as committed by this loop and returned by the worker.
    pub(super) ticks: u64,
    /// Every byte the guest transmitted on UART2 and the MCU has not seen yet.
    pub(super) ap_link: ApInputs,
    /// UART0 bytes the guest transmitted in the last quantum.
    pub(super) console_out: VecDeque<u8>,
    /// Where the guest kernel keeps the application's shared maps.
    pub(super) page_cache: PageCache,
    /// The guest helper's table, if the image runs `/mapx`.
    pub(super) maps: Option<GuestMaps>,
    pub(super) map_dump: Option<MapDump>,
    pub(super) klog: Option<KlogGrep>,
    pub(super) robot_map: Option<RobotMap>,
    pub(super) robot_map_cost: PublishCost,
    /// Changes scheduled in AP ticks.
    pub(super) faults: Vec<Fault>,
    /// The floor sensors a fault may name.
    pub(super) floors: Vec<String>,
    /// Pause at the first slice at or after this AP tick.
    pub(super) pause_at: Option<u64>,
    /// The board view's values as last printed.
    pub(super) sensed: BTreeMap<std::sync::Arc<str>, f64>,
    pub(super) peer: Peer,
    pub(super) link: Link,
    pub(super) scene: Scene,
    pub(super) compass: compass::Compass,
    pub(super) console_pending: bool,
    pub(super) auto_clean: bool,
    pub(super) realtime: bool,
    pub(super) target: Option<u64>,
    pub(super) seconds: Option<f64>,
    /// Last 512 bytes the guest wrote to UART0.
    pub(super) tail: VecDeque<u8>,
    /// Current UART0 line for the observer's console.
    pub(super) echo: Vec<u8>,
    /// UART0 bytes the milestone scan has not seen yet.
    pub(super) lines: Vec<u8>,
    pub(super) milestones: u16,
    pub(super) services: bool,
    /// The boot script of a boot directory reports services and milestones;
    /// the system on an flash image is the vendor's own and reports neither.
    pub(super) scripted: bool,
    /// Outcome of the automatic Start/Clean press, once it has happened.
    pub(super) clean: Option<bool>,
    pub(super) clean_error: Option<String>,
    pub(super) stop: Option<String>,
    pub(super) quit: bool,
    pub(super) paused: Option<Instant>,
    pub(super) tap: Tap,
    pub(super) linux_tap: LinuxTap,
    pub(super) slam: Option<Slam>,
    pub(super) start: Instant,
    pub(super) pace_ticks: u64,
    pub(super) pace_wall: Instant,
    pub(super) sleep_gap_peak_us: f64,
    pub(super) parallel: bool,
    /// The MCU is running an interval whose reply has not been collected.
    pub(super) flying: bool,
    /// Intervals started beside an AP slice, and how many carried AP bytes.
    pub(super) launched: u64,
    pub(super) fed: u64,
    /// Intervals the AP waited for after it had skipped idle time.
    pub(super) caught_up: u64,
    /// Host time the AP thread spent waiting for the MCU, and the host time
    /// the MCU worked. Diagnostic only.
    pub(super) waited: Duration,
    pub(super) mcu_host: Duration,
}

impl Board {
    pub(super) fn open(config: &Config, mut recorder: Option<crate::observe::telemetry::Recorder>) -> Result<Self, String> {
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
        let options = ChipOptions { end: target, beside: config.parallel, trace_reads: trace_qmc };
        let (chip, compass, image_sha256) = if let Some(path) = config.registers.ap.as_deref() {
            if config.auto_clean { return Err("a local AP has no OEM service schedule".into()); }
            let compass = compass::Compass::new(&config.robot.model, world)?;
            if let Some(recorder) = &mut recorder { recorder.qmc_sources(&compass.circuits); }
            (R16::library(path, &board_circuits(&compass), options)?, compass, String::new())
        } else {
            Self::open_linux(config, &mut recorder, world, options)?
        };
        let peer = Peer::open_processor(&config.firmware, &config.registers, config.robot.clone(),
            &config.scene, config.trace_duty, recorder)?;
        Self::with_processors(config, Box::new(chip), peer, compass, image_sha256, target)
    }

    pub(super) fn open_linux(
        config: &Config, recorder: &mut Option<crate::observe::telemetry::Recorder>,
        world: compass::WorldField, options: ChipOptions,
    ) -> Result<(R16, compass::Compass, String), String> {
        // Identity stays beside what boots, as the worker reads it.
        let (boot, beside, flash) = match &config.boot {
            BootSource::Directory(root) => (prepare_directory(config, root)?, root.clone(), None),
            BootSource::Flash(image) => {
                if config.kernel.is_some() {
                    return Err("another kernel goes with a boot directory, not with a flash image".into());
                }
                if config.map_saving {
                    return Err("Map saving goes with a boot directory, not with a flash image".into());
                }
                let beside = image.parent().map(Path::to_path_buf).unwrap_or_default();
                (boot_flash::prepare(image)?, beside, Some(image.clone()))
            }
        };
        let image_sha256 = image_sha256(&boot.kernel);

        let program = crate::processor::allwinner_r16::locate(config.worker.as_deref())?;
        let worker = WorkerConfig {
            program,
            unicorn_lib: config.unicorn_lib.clone(),
            shim_dir: config.shim_dir.clone(),
            sid_file: beside.join("sid16.bin").is_file().then(|| beside.join("sid16.bin")),
            flash,
        };
        let init = InitRequest {
            kernel_offset: boot.kernel_offset as u64,
            kernel_len: boot.kernel.len() as u64,
            cpsr: 0x1d3,
            r1: 0x1029,
            r2: boot.r2,
            pc: RAM + boot.kernel_offset as u32,
            slice_budget: config.ap_speed.slice_bytes() as u64,
            ..InitRequest::default()
        };
        let compass = compass::Compass::new(&config.robot.model, world)?;
        if let Some(recorder) = recorder {
            recorder.qmc_sources(&compass.circuits);
        }
        let mut loads = vec![(boot.kernel_offset, boot.kernel)];
        loads.extend(boot.loads);
        let chip = R16::emulated(&worker, loads, init, &board_circuits(&compass), options)?;
        Ok((chip, compass, image_sha256))
    }

    pub(super) fn with_processors(
        config: &Config, chip: Box<dyn LinuxChip>, peer: Peer, compass: compass::Compass,
        image_sha256: String, target: Option<u64>,
    ) -> Result<Self, String> {
        let now = Instant::now();
        let points = Points::of(chip.as_ref(), &compass)?;
        Ok(Self {
            image_sha256,
            ticks: chip.counters().ticks,
            slice_bytes: config.ap_speed.slice_bytes(),
            chip,
            points,
            happened: Vec::with_capacity(4096),
            mcu_idle: false,
            ap_link: ApInputs::default(),
            console_out: VecDeque::new(),
            page_cache: PageCache::default(),
            maps: None,
            map_dump: if config.registers.ap.is_none() { MapDump::from_env() } else { None },
            klog: if config.registers.ap.is_none() { KlogGrep::from_env() } else { None },
            robot_map: None,
            floors: config.robot.floor_names(),
            robot_map_cost: PublishCost::default(),
            faults: Vec::new(),
            pause_at: None,
            sensed: BTreeMap::new(),
            peer,
            link: Link {
                wire: (config.registers.ap.is_some() || config.registers.mcu.is_some()).then_some(0),
                ..Link::default()
            },
            scene: Scene::new(),
            compass,
            console_pending: false,
            auto_clean: config.auto_clean,
            realtime: config.realtime,
            target,
            seconds: config.seconds,
            tail: VecDeque::with_capacity(512),
            echo: Vec::new(),
            lines: Vec::new(),
            milestones: 0,
            services: matches!(config.boot, BootSource::Flash(_)),
            scripted: matches!(config.boot, BootSource::Directory(_)),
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

    pub(super) fn ticks(&self) -> u64 {
        self.ticks
    }

    pub(super) fn seconds_now(&self) -> f64 {
        self.ticks() as f64 / HZ as f64
    }
}
