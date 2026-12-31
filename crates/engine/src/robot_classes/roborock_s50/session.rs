// SPDX-License-Identifier: Apache-2.0
//! The S50 as a session drives it, with its two chips emulated or register
//! libraries in their places: the halves are turned one slice at a time and what
//! they report is told as events and, for the apps, posted as readouts.

use super::{
    capabilities::{board_slots, on_slots},
    events::Reader,
    halves::Halves,
    link::Mcu,
    mcu::thread::McuThread,
    BUTTONS,
};
use crate::{
    observe::readouts::Readouts,
    processor::{allwinner_r16::AP_CLOCK, Inspect, Inspected},
    robot_classes::roborock_s50::linux::{self, BootSource, Config, Listener, Publish, Report},
    robot_classes::{
        image_lock::ImageLock, Advanced, BoardRun, ClassOptions, Happening, InputError, MapRequest,
        Observed, Processors, RunningRobot, Setup,
    },
    session::*,
    slam::AP_HZ,
    tick,
};
use std::{num::NonZeroU64, path::PathBuf, sync::Arc};
use sweepersim_error::Error;

/// What the reports of the Linux half add up to.
struct Told {
    reader: Reader,
    scene: Arc<SceneState>,
    /// The processor slots: the Linux one, then the motion one.
    slots: [String; 2],
    truth: GroundTruth,
    led: Option<f64>,
    estimate: Option<FirmwareEstimate>,
    totals: Vec<(String, u64)>,
    progress: Vec<(String, u64)>,
    /// A new truth or estimate waits to be looked at.
    show: bool,
    /// The scheduled press that could not be made, until it is told.
    refused: Option<(u64, String)>,
    /// What an app reads beside the events.
    readouts: Arc<Readouts>,
}

impl Told {
    fn report(
        &mut self,
        ap_ticks: u64,
        report: &Report,
        out: &mut Vec<Happening>,
    ) -> Result<(), Error> {
        let outcome = self.reader.read(ap_ticks, report);
        self.post(report);
        for happening in &outcome.events {
            match &happening.event {
                Event::Truth(truth) => (self.truth, self.show) = (truth.clone(), true),
                Event::Estimate(estimate) => {
                    (self.estimate, self.show) = (Some(estimate.clone()), true)
                }
                Event::Signal { id, value } if id.0.ends_with(".led.pwm_pct") => {
                    self.led = Some(*value)
                }
                _ => {}
            }
        }
        // What a half reports only while it is traced.
        let traced = matches!(
            report,
            Report::McuEvents { .. } | Report::LinuxEvents(_) | Report::Panel { .. }
        );
        if !traced || self.readouts.posted.traced_events() {
            out.extend(outcome.events);
        }
        self.refused = outcome.refused.or(self.refused.take());
        if let Some(progress) = outcome.progress {
            self.progress = progress;
        }
        for (name, value) in outcome.totals {
            match self.totals.iter_mut().find(|(n, _)| *n == name) {
                Some(entry) => entry.1 = value,
                None => self.totals.push((name, value)),
            }
        }
        Ok(())
    }

    /// Post what an app draws and the events do not carry.
    fn post(&mut self, report: &Report) {
        match report {
            Report::McuEvents { rows, epochs } => {
                self.run_began(linux::lead(*epochs));
                self.readouts.posted.pins(rows);
            }
            Report::LinuxEvents(rows) => self.readouts.posted.pins(rows),
            Report::Scan(rays) => self.readouts.posted.scan(rays),
            Report::Scanner {
                change: linux::Scanner::Data { on: false, .. },
                ..
            } => self.readouts.posted.no_scan(),
            Report::Progress(progress) => self.readouts.posted.gap(progress.sync_gap_us / 1e3),
            Report::MapRead(read) => self.readouts.posted.map(read),
            _ => {}
        }
    }

    /// Date what the MCU's clock says from where the run began on it, once the
    /// link tells.
    fn run_began(&self, lead: Option<i64>) {
        if let Some(lead) = lead {
            self.readouts.posted.run_began_at(lead);
        }
    }

    fn counters(&self) -> Vec<(String, u64)> {
        let mut all = self.progress.clone();
        for (name, value) in &self.totals {
            match all.iter_mut().find(|(n, _)| n == name) {
                Some(entry) => entry.1 = *value,
                None => all.push((name.clone(), *value)),
            }
        }
        all
    }
}

pub(super) struct Running {
    halves: Halves,
    told: Told,
    /// What happened while the halves were opened.
    opening: Vec<Happening>,
    /// The tick at which the run ends, if it does.
    end: Option<u64>,
    map_request: MapRequest,
    /// The Linux half has given its totals: the run is over.
    closed: bool,
    failed: bool,
    /// The flash image the guest writes to; freed after the worker is gone.
    _image: Option<ImageLock>,
}

/// What the MCU half runs.
struct Motion {
    firmware: PathBuf,
    /// A register library in the F103's place.
    library: Option<PathBuf>,
}

/// The two halves as `setup`'s processors and options describe them.
fn config(setup: &Setup) -> Result<(Config, Motion), Error> {
    let Processors::Images { robot, images, .. } = &setup.processors else {
        return Err(Error::fault("this class runs its processors' images"));
    };
    let [ap, mcu] = board_slots(robot);
    let filled = |slot: &str| {
        images
            .get(slot)
            .ok_or_else(|| Error::fault(format!("slot {slot} has no image")))
    };
    let library = |slot: &str| match filled(slot) {
        Ok(SlotImage::RegisterLibrary { path }) => Some(path.clone()),
        _ => None,
    };
    let (ap_library, mcu_library) = (library(&ap), library(&mcu));
    let (boot, kernel) = if ap_library.is_some() {
        // Never read: a library boots nothing.
        (BootSource::Directory(Default::default()), None)
    } else {
        match filled(&ap)?.artifacts() {
            Some(ImageArtifacts::BootDirectory { root, kernel }) => {
                (BootSource::Directory(root.clone()), kernel.clone())
            }
            Some(ImageArtifacts::FlashImage(image)) => (BootSource::Flash(image.clone()), None),
            _ => {
                return Err(Error::fault(
                    "the emulated AP boots from a boot directory or a flash image",
                ))
            }
        }
    };
    let firmware = if mcu_library.is_some() {
        Default::default()
    } else {
        match filled(&mcu)?.artifacts() {
            Some(ImageArtifacts::Raw(firmware)) => firmware.clone(),
            _ => return Err(Error::unsupported(crate::robot_classes::RAW_MCU_IMAGE_ONLY)),
        }
    };
    let options = options(setup)?;
    let linux = Config {
        robot: robot.clone(),
        library: ap_library.clone(),
        paced_link: ap_library.is_some() || mcu_library.is_some(),
        boot,
        kernel,
        scene: options.scene.clone(),
        unicorn_lib: options.unicorn.clone(),
        shim_dir: options.shim.clone(),
        worker: options.worker.clone(),
        // The first AP tick at or after it.
        end: setup
            .end
            .map(|end| AP_CLOCK.cycles(end + AP_CLOCK.tick(1) - 1)),
        press_at: setup
            .scheduled
            .first()
            .and_then(|(_, press)| match press.when {
                Landing::At(at) => Some(AP_CLOCK.cycles(tick::from_ns(at.0))),
                Landing::NextBoundary => None,
            }),
        realtime: setup.pace == Pace::RealTime,
        parallel: options.parallel,
        trace: setup.trace,
        ap_speed: options.speed,
        map_saving: options.map_saving,
        chip_id_file: options.chip_id_file.clone(),
        magnetic_field_ut: options.magnetic_field_ut,
    };
    Ok((
        linux,
        Motion {
            firmware,
            library: mcu_library,
        },
    ))
}

/// How this robot's chips are to be run.
fn options(setup: &Setup) -> Result<&BoardRun, Error> {
    match &setup.options {
        ClassOptions::EmulatedPair(options) => Ok(options),
        ClassOptions::None => Err(Error::fault(
            "the S50's chips run only as a session or a command line says",
        )),
    }
}

impl Running {
    pub(super) fn open(mut setup: Setup) -> Result<Self, Error> {
        let (config, motion) = config(&setup)?;
        let slots = board_slots(&config.robot);
        let image = match &config.boot {
            BootSource::Flash(image) => Some(ImageLock::take(image)?),
            BootSource::Directory(_) => None,
        };
        let ClassOptions::EmulatedPair(mut options) = std::mem::take(&mut setup.options) else {
            unreachable!("config read them")
        };
        let publish = Publish {
            robot_map: setup.map_request.take().flatten(),
            record_slam: options.record_slam.take(),
            board_view: options.board_view,
            battery_soc: setup.battery_soc,
        };
        // The MCU runs its own start before the link opens, as the run begins.
        setup.readouts.posted.run_began_at(linux::MCU_BOOT as i64);
        let halves = Halves::open(&config, publish, setup.telemetry.take(), |telemetry| {
            let Motion { firmware, library } = &motion;
            let robot = config.robot.clone();
            let mcu = McuThread::open(
                firmware,
                library.as_deref(),
                robot,
                &config.scene,
                telemetry,
                setup.readouts.clone(),
            )?;
            Ok(Box::new(mcu) as Box<dyn Mcu>)
        })?;
        let ticket = setup.scheduled.first().map(|(ticket, _)| *ticket);
        let [x, y, yaw] = setup.scene.start;
        let start = GroundTruth {
            at: VirtualTime(0),
            pose: Pose {
                position_m: [x, y, 0.0],
                rpy_rad: [0.0, 0.0, yaw],
            },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        };
        let mut running = Self {
            halves,
            told: Told {
                reader: Reader::new(slots.clone(), ticket),
                truth: start,
                scene: setup.scene_state.clone(),
                slots,
                led: None,
                estimate: None,
                totals: Vec::new(),
                progress: Vec::new(),
                show: false,
                refused: None,
                readouts: setup.readouts.clone(),
            },
            opening: Vec::new(),
            end: setup.end,
            map_request: setup.map_request.clone(),
            closed: false,
            failed: false,
            _image: image,
        };
        let mut opening = Vec::new();
        running.drive(&mut opening, |halves, listener| {
            halves.linux.announce(&config, listener)?;
            if motion.library.is_some() {
                listener(0, Report::Setup("PROCESSOR mcu=native-f103".into()))?;
            }
            Ok::<_, Error>(())
        })?;
        running.opening = opening;
        Ok(running)
    }

    /// Do `run` with the halves, telling what they report.
    fn drive<T>(
        &mut self,
        out: &mut Vec<Happening>,
        run: impl FnOnce(&mut Halves, &mut Listener) -> T,
    ) -> T {
        let Self { halves, told, .. } = self;
        let mut listener = |ap_ticks, report: Report| told.report(ap_ticks, &report, out);
        run(halves, &mut listener)
    }

    /// One slice of the Linux half; where it is the last one, the run's closing too.
    fn slice(&mut self, out: &mut Vec<Happening>) -> Result<(), Error> {
        let (halves, told) = (&mut self.halves, &mut self.told);
        let mut listener = |ap_ticks, report: Report| told.report(ap_ticks, &report, out);
        let mut more = halves.turn(&mut listener)?;
        // At the end the Linux half still has what is due at that tick to say.
        if more && halves.linux.ended() {
            more = halves.turn(&mut listener)?;
        }
        told.run_began(halves.linux.mcu_lead());
        if !more {
            self.close(out)?;
        }
        Ok(())
    }

    /// The last interval of the MCU, the run's totals and, at its end, how it
    /// came out.
    fn close(&mut self, out: &mut Vec<Happening>) -> Result<(), Error> {
        if std::mem::replace(&mut self.closed, true) {
            return Ok(());
        }
        let failed = self.failed;
        let landed = if failed {
            Ok(())
        } else {
            self.drive(out, |halves, listener| halves.land(listener))
        };
        let summary = self.drive(out, |halves, listener| halves.summary(listener));
        let recorded = self.halves.linux.finish_recording();
        landed.and(summary).and(recorded)
    }

    fn clock(&self) -> Clock {
        let reader = &self.told.reader;
        let ran_out = self.closed && !self.failed && self.halves.linux.ended();
        // A run that reached its end stands there, though the half ran one slice past it.
        let committed = match self.end {
            Some(end) if ran_out => VirtualTime(tick::ns(end)),
            _ => VirtualTime(tick::ns(self.halves.linux.now())),
        };
        let mcu_ticks = if self.closed {
            reader.terminal_mcu_ticks()
        } else {
            reader.mcu_ticks()
        };
        let domain = |ticks: u64, rate: u64| DomainClock {
            at: committed,
            ticks,
            ticks_per_second: NonZeroU64::new(rate).unwrap(),
        };
        let slots = &self.told.slots;
        Clock {
            committed,
            frontier: Frontier::Unpublished,
            slots: [
                (
                    SlotId(slots[0].clone()),
                    domain(AP_CLOCK.cycles(tick::at_ns(committed.0)), AP_HZ),
                ),
                (
                    SlotId(slots[1].clone()),
                    domain(mcu_ticks, tick::PER_SECOND),
                ),
            ]
            .into_iter()
            .collect(),
            physics: domain(
                crate::physics::spans_at(committed.0),
                crate::physics::SPANS_PER_SECOND,
            ),
        }
    }
}

impl RunningRobot for Running {
    /// Inputs land at the first slice at or after their time.
    fn step(&self) -> u64 {
        1
    }

    /// One slice, which the guest may make long by sleeping.
    fn advance(&mut self, _until: u64, out: &mut Vec<Happening>) -> Result<Advanced, Error> {
        if let Some(period) = self.map_request.take() {
            self.halves.linux.map_every(period);
        }
        if let Err(error) = self.slice(out) {
            self.failed = true;
            return Err(error);
        }
        let show = std::mem::take(&mut self.told.show);
        Ok(Advanced {
            now: self.halves.linux.now(),
            show,
            refused: self.told.refused.take(),
        })
    }

    fn input(
        &mut self,
        input: &Input,
        ending: bool,
        out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError> {
        match input {
            Input::Button { id, .. } if !ending => {
                let (_, key) = BUTTONS
                    .iter()
                    .find(|(name, _)| name == id)
                    .ok_or_else(|| InputError::refused("unknown button"))?;
                self.drive(out, |halves, listener| halves.key(*key, listener))
                    .map_err(InputError::Failed)?;
                Ok(None)
            }
            Input::Bus { bytes, .. } if !bytes.is_empty() => {
                let taken = self.drive(out, |halves, listener| {
                    halves.linux.type_on_console(bytes, listener)
                });
                if !taken.map_err(InputError::Failed)? {
                    let detail = "UART0 input queue full".into();
                    return Err(InputError::Refused(SessionError::InvalidArgument {
                        detail,
                    }));
                }
                Ok(None)
            }
            Input::Fault(spec) => {
                self.halves
                    .linux
                    .check_fault(spec, ending)
                    .map_err(|e| InputError::refused(e.to_string()))?;
                self.drive(out, |halves, listener| {
                    halves.disturb(spec, ending, listener)
                })
                .map_err(InputError::Failed)?;
                let lasts = spec.duration.filter(|_| !ending);
                Ok(lasts.map(|d| {
                    self.halves.linux.now()
                        + AP_CLOCK.tick(AP_CLOCK.cycles(tick::at_ns(d.0)).max(1))
                }))
            }
            _ => Err(InputError::refused("empty or unsupported input")),
        }
    }

    fn settle(&mut self, out: &mut Vec<Happening>) {
        out.append(&mut self.opening);
        if !self.closed {
            if let Err(error) =
                self.drive(out, |halves, listener| halves.linux.stand_still(listener))
            {
                out.push(Happening::at(
                    self.told.reader.now(),
                    Event::Log(error.to_string()),
                ));
            }
        }
    }

    fn trace(&mut self, on: bool) {
        self.halves.linux.set_tracing(on);
    }

    fn observe(&self) -> Observed {
        let told = &self.told;
        Observed {
            observation: Observation {
                clock: self.clock(),
                scene: told.scene.clone(),
                truth: told.truth.clone(),
                // The Linux half does not report sensor deliveries.
                sensors: Vec::new(),
                actuators: told
                    .led
                    .map(|pct| ActuatorState {
                        channel: ChannelId(on_slots("mcu.tim2.ch3", &told.slots)),
                        duty: pct / 100.0,
                    })
                    .into_iter()
                    .collect(),
                estimate: match &told.estimate {
                    Some(estimate) => EstimateState::Available(estimate.clone()),
                    None => EstimateState::Unavailable {
                        detail: "no map published".into(),
                    },
                },
            },
            signals: Vec::new(),
            counters: told.counters(),
        }
    }

    /// The motion processor only: no other is read.
    fn inspect(&mut self, slot: &SlotId, what: Inspect) -> Result<Inspected, Error> {
        if slot.0 != self.told.slots[1] {
            return Err(Error::fault(format!(
                "the processor in slot {} cannot be inspected",
                slot.0
            )));
        }
        self.halves.inspect(what)
    }

    fn finish(&mut self, out: &mut Vec<Happening>) -> Result<(), Error> {
        self.halves.linux.asked_to_quit();
        self.close(out)
    }
}
