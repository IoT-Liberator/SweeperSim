// SPDX-License-Identifier: Apache-2.0
//! The K10+ as a session drives it: its processor booted from the flash image,
//! and what the body does told as events. Virtualised, the processor runs on
//! the host's own cores and two runs of one input differ; emulated, they are
//! alike.

use super::{map, Sensed, SwitchbotK10Plus, Told, Truth};
use crate::{
    description::Robot,
    description::Role,
    physics::{disturbances::Disturbance, SPAN},
    processor::{rk3308, Inspect, Inspected},
    robot_classes::{
        image_lock::ImageLock, Advanced, Happening, InputError, Observed, Processors, RunningRobot,
        Setup, IMAGE_BUTTONS,
    },
    session::*,
    tick,
};
use std::{num::NonZeroU64, sync::Arc};
use sweepersim_chip_rockchip_rk3308 as chip;
use sweepersim_error::Error;

/// The board's memory.
const RAM_BYTES: u64 = 256 << 20;
/// The processor cores the guest is given. The RK3308 has four; with four, as
/// virtualised here, their waking of each other made the kernel's 100 us
/// infrared timer run at 220 us or more, and it then read nothing of the
/// station.
const CPUS: u32 = 1;
/// The counter of the RK3308, which its clock is told in.
const COUNTER_HZ: u64 = 24_000_000;
/// How often observers are due a look.
const SHOW_STEP: u64 = 20 * tick::PER_MS;
const CONSOLE: &str = "console";

/// Added to the kernel's command line: its messages from the start on the port
/// wired as the service console, which is the console the session shows.
pub(super) fn bootargs(robot: &Robot, slot: &str) -> Result<String, Error> {
    let port = robot
        .wires
        .get("service_console")
        .and_then(|wire| wire.at.strip_prefix(slot)?.strip_prefix(':'))
        .and_then(|place| chip::point(place)?.checked_sub(chip::SERIAL_POINTS))
        .filter(|&port| port < chip::SERIAL_PORTS)
        .ok_or_else(|| {
            Error::fault("sim:wires: service_console: expected a serial port of the processor")
        })?;
    Ok(format!(
        "earlycon=uart8250,mmio32,{:#x}",
        chip::uart_address(port)
    ))
}

pub(super) struct Running {
    machine: SwitchbotK10Plus,
    /// The robot's own grid, for an app that asks for it.
    map: map::Reading,
    /// The processor's slot, as the description calls it.
    slot: String,
    /// The channel of what goes over the radio link, in a run that shows it.
    radio_console: Option<String>,
    scene: Arc<SceneState>,
    sample_step: u64,
    next_sample: u64,
    end: Option<u64>,
    told: Vec<Told>,
    /// The flash image the guest writes to; freed after the worker is gone.
    _image: Option<ImageLock>,
}

impl Running {
    pub(super) fn open(setup: Setup) -> Result<Self, Error> {
        let Processors::Images {
            robot,
            images,
            seed,
        } = &setup.processors
        else {
            return Err(Error::fault("this class runs its processor's image"));
        };
        let slot = robot
            .slot(Role::Both)
            .ok_or_else(|| Error::fault("the robot has no processor that does both"))?
            .to_string();
        let (kernel, initrd, flash) = match images.get(&slot).and_then(SlotImage::artifacts) {
            Some(ImageArtifacts::FlashImage(flash)) => (None, None, Some(flash.clone())),
            Some(ImageArtifacts::Kernel {
                image,
                tree,
                initrd,
            }) => (Some((image.clone(), tree.clone())), initrd.clone(), None),
            _ => {
                return Err(Error::fault(format!(
                    "slot {slot} boots from a flash image, or from a kernel and its device tree"
                )))
            }
        };
        let radio_console = flash
            .as_ref()
            .and_then(|_| (super::CLASS.link)(robot))
            .map(|link| link.console);
        let image = flash.as_deref().map(ImageLock::take).transpose()?;
        let engine = rk3308::engine(setup.cpu)?;
        let chip = rk3308::Rk3308::open(rk3308::Config {
            worker: rk3308::Worker::of(engine, setup.shim_dir.as_deref())?,
            ram_bytes: RAM_BYTES,
            kernel,
            initrd,
            flash,
            bootargs: bootargs(robot, &slot)?,
            cpus: CPUS,
            circuits: robot
                .circuits
                .iter()
                .filter(|(of, _)| *of == slot)
                .map(|(_, c)| c.clone())
                .collect(),
            end: setup.end,
        })?;
        let map = map::Reading::start(
            chip.live_ram(),
            setup.map_request.clone(),
            setup.readouts.clone(),
        )?;
        let mut machine = SwitchbotK10Plus::open(
            robot.clone(),
            Box::new(chip),
            &slot,
            &setup.scene.room(),
            setup.battery_soc,
            setup.readouts.clone(),
        )?;
        machine.reseed(*seed);
        let sample_step = setup.sample_ms.max(1) * tick::PER_MS;
        Ok(Self {
            machine,
            map,
            slot,
            radio_console,
            scene: setup.scene_state,
            sample_step,
            next_sample: sample_step,
            end: setup.end,
            // Said at the start of the run: which way the processor runs.
            told: vec![Told::Notice {
                line: rk3308::notice(engine),
                ends: None,
            }],
            _image: image,
        })
    }

    fn truth(
        at: u64,
        Truth {
            pose: [x, y, yaw],
            z_roll_pitch: [z, roll, pitch],
        }: Truth,
    ) -> GroundTruth {
        GroundTruth {
            at: VirtualTime(tick::ns(at)),
            pose: Pose {
                position_m: [x, y, z],
                rpy_rad: [roll, pitch, yaw],
            },
            linear_velocity_m_s: None,
            angular_velocity_rad_s: None,
            wheels: Vec::new(),
            contacts: Vec::new(),
        }
    }

    fn console(&self) -> ChannelId {
        ChannelId(format!("{}.{CONSOLE}", self.slot))
    }

    /// Tell what the processor said; the first reason it gave to end the run.
    fn tell(&mut self, out: &mut Vec<Happening>) -> Option<String> {
        let now = self.machine.now();
        let channel = self.console();
        let slot = SlotId(self.slot.clone());
        let mut ends = None;
        for told in self.told.drain(..) {
            let (at, event) = match told {
                Told::Console { at, line } => (
                    at,
                    Event::ConsoleLine {
                        channel: channel.clone(),
                        bytes: line,
                    },
                ),
                Told::Notice { line, ends: why } => {
                    ends = ends.or(why);
                    (now, Event::Log(line))
                }
                Told::Radio { at, line } => match &self.radio_console {
                    Some(id) => (
                        at,
                        Event::ConsoleLine {
                            channel: ChannelId(id.clone()),
                            bytes: line.into_bytes(),
                        },
                    ),
                    None => continue,
                },
            };
            out.push(Happening::at(VirtualTime(tick::ns(at)), event).of(&slot));
        }
        ends
    }

    fn clock(&self) -> Clock {
        let now = self.machine.now();
        let at = VirtualTime(tick::ns(now));
        let domain = |ticks, rate| DomainClock {
            at,
            ticks,
            ticks_per_second: NonZeroU64::new(rate).unwrap(),
        };
        let cycles =
            (u128::from(now) * u128::from(COUNTER_HZ) / u128::from(tick::PER_SECOND)) as u64;
        Clock {
            committed: at,
            frontier: Frontier::Coherent,
            slots: [(SlotId(self.slot.clone()), domain(cycles, COUNTER_HZ))].into(),
            physics: domain(now / SPAN, tick::PER_SECOND / SPAN),
        }
    }

    /// The pack and the station, by the names the tools know them by.
    fn signals(&self) -> Vec<(String, f64)> {
        let Some(power) = self.machine.power() else {
            return Vec::new();
        };
        [
            ("battery.soc", power.soc),
            ("dock.present", f64::from(u8::from(power.contact))),
            ("charger.gate", f64::from(u8::from(power.enabled))),
            ("charger.charging", f64::from(u8::from(power.charging))),
        ]
        .map(|(name, value)| (name.to_string(), value))
        .into()
    }
}

fn sensor(name: String, at: VirtualTime, value: SensorValue) -> SensorObservation {
    SensorObservation {
        sensor: SensorId(name),
        delivered: Stamp { time: at, order: 0 },
        value,
    }
}

/// What the body's sensors show at `at`; `floors` names the floor sensors in
/// the order of their bits.
pub(super) fn observations(
    body: Sensed,
    floors: &[String],
    at: VirtualTime,
) -> Vec<SensorObservation> {
    let imu = SensorValue::Imu {
        frame: "imu".into(),
        accel_m_s2: body.accel,
        gyro_rad_s: body.gyro,
    };
    let mut list = vec![sensor("imu".into(), at, imu)];
    for (i, side) in ["left", "right"].into_iter().enumerate() {
        let pulses = SensorValue::EncoderCount {
            pulses: body.pulses[i],
            rim_speed_m_s: body.rim[i],
        };
        list.push(sensor(format!("wheel.{side}.pulses"), at, pulses));
        list.push(sensor(
            format!("bumper.{side}"),
            at,
            SensorValue::Bumper(body.bumpers[i]),
        ));
    }
    for (i, name) in floors.iter().enumerate() {
        list.push(sensor(
            format!("{name}.drop"),
            at,
            SensorValue::Cliff(body.cliff & (1 << i) != 0),
        ));
    }
    list
}

impl RunningRobot for Running {
    fn step(&self) -> u64 {
        tick::PER_MS
    }

    fn advance(&mut self, until: u64, out: &mut Vec<Happening>) -> Result<Advanced, Error> {
        let from = self.machine.now();
        let stop = ((from / tick::PER_MS + 1) * tick::PER_MS).min(until);
        let before = self.machine.sensed();
        while self.machine.now() < stop {
            let ran = self.machine.run(stop, &mut self.told);
            if let Some(why) = self.tell(out) {
                return Err(Error::fault(why));
            }
            ran?;
        }
        let now = self.machine.now();
        let at = VirtualTime(tick::ns(now));
        self.map.at(now, at.0, self.machine.truth().pose);
        let body = self.machine.sensed();
        for (i, side) in ["left", "right"].into_iter().enumerate() {
            if body.bumpers[i] != before.bumpers[i] {
                let value = sensor(
                    format!("bumper.{side}"),
                    at,
                    SensorValue::Bumper(body.bumpers[i]),
                );
                out.push(Happening::at(at, Event::Sensor(value)));
            }
        }
        for (i, name) in self.machine.floor_names().iter().enumerate() {
            if (body.cliff ^ before.cliff) & (1 << i) != 0 {
                let missing = SensorValue::Cliff(body.cliff & (1 << i) != 0);
                out.push(Happening::at(
                    at,
                    Event::Sensor(sensor(format!("{name}.drop"), at, missing)),
                ));
            }
        }
        if now >= self.next_sample && self.end.is_none_or(|end| now <= end) {
            self.next_sample = (now / self.sample_step + 1) * self.sample_step;
            out.push(Happening::at(
                at,
                Event::Truth(Self::truth(now, self.machine.truth())),
            ));
            for (side, duty) in ["left", "right"].into_iter().zip(self.machine.duty()) {
                let id = SignalId(format!("wheel.{side}.duty"));
                out.push(Happening::at(at, Event::Signal { id, value: duty }));
            }
        }
        Ok(Advanced {
            now,
            show: from / SHOW_STEP != now / SHOW_STEP,
            refused: None,
        })
    }

    fn input(
        &mut self,
        input: &Input,
        ending: bool,
        out: &mut Vec<Happening>,
    ) -> Result<Option<u64>, InputError> {
        // Nothing an input does here fails the robot: it is taken or refused.
        let mut take = || -> Result<Option<u64>, Error> {
            match input {
                Input::Button { id, hold } if !ending => {
                    let key = IMAGE_BUTTONS
                        .iter()
                        .position(|b| b == id)
                        .ok_or_else(|| Error::fault("unknown button"))?;
                    let ms = tick::from_ns(hold.0).div_ceil(tick::PER_MS).max(1);
                    self.machine.press(key, ms);
                    Ok(Some(self.machine.now() + ms * tick::PER_MS))
                }
                Input::Command { id } if !ending => {
                    let channel = self
                        .radio_console
                        .clone()
                        .ok_or_else(|| Error::fault("this run takes no commands"))?;
                    let line = self.machine.command(id)?;
                    let at = VirtualTime(tick::ns(self.machine.now()));
                    let sent = Event::ConsoleLine {
                        channel: ChannelId(channel),
                        bytes: line.into_bytes(),
                    };
                    out.push(Happening::at(at, sent).of(&SlotId(self.slot.clone())));
                    Ok(None)
                }
                Input::Fault(spec) => {
                    let floors = self.machine.floor_names();
                    let change =
                        Disturbance::from_spec(spec, ending, &[self.slot.clone()], &floors)?;
                    self.machine.disturb(change)?;
                    let lasts = spec.duration.filter(|_| !ending);
                    Ok(lasts.map(|d| {
                        self.machine.now() + tick::from_ns(d.0).next_multiple_of(tick::PER_MS)
                    }))
                }
                _ => Err(Error::fault("only buttons, commands and faults")),
            }
        };
        take().map_err(|e| InputError::refused(e.to_string()))
    }

    /// Nothing here is produced only on request.
    fn trace(&mut self, _on: bool) {}

    fn observe(&self) -> Observed {
        let now = self.machine.now();
        let at = VirtualTime(tick::ns(now));
        let duty = self.machine.duty();
        Observed {
            observation: Observation {
                clock: self.clock(),
                scene: self.scene.clone(),
                truth: Self::truth(now, self.machine.truth()),
                sensors: observations(self.machine.sensed(), &self.machine.floor_names(), at),
                actuators: ["left", "right"]
                    .into_iter()
                    .zip(duty)
                    .map(|(side, duty)| ActuatorState {
                        channel: ChannelId(format!("wheel.{side}.duty")),
                        duty,
                    })
                    .collect(),
                estimate: EstimateState::Unavailable {
                    detail: "the robot's own estimate is not read".into(),
                },
            },
            signals: self.signals(),
            counters: vec![("slices".into(), self.machine.slices())],
        }
    }

    fn inspect(&mut self, _slot: &SlotId, what: Inspect) -> Result<Inspected, Error> {
        let chip = self.machine.chip();
        Ok(match what {
            Inspect::Registers => Inspected::Registers(
                chip.registers()
                    .into_iter()
                    .map(|(name, value)| (name.into(), value))
                    .collect(),
            ),
            Inspect::Memory { from, bytes } => {
                Inspected::Memory(chip.read(from, bytes as usize)?.into_owned())
            }
        })
    }

    fn finish(&mut self, out: &mut Vec<Happening>) -> Result<(), Error> {
        if let Some(line) = self.machine.unfinished_line() {
            let at = VirtualTime(tick::ns(self.machine.now()));
            let line = Event::ConsoleLine {
                channel: self.console(),
                bytes: line,
            };
            out.push(Happening::at(at, line).of(&SlotId(self.slot.clone())));
        }
        let at = VirtualTime(tick::ns(self.machine.now()));
        out.push(
            Happening::at(at, Event::Log(self.machine.account())).of(&SlotId(self.slot.clone())),
        );
        Ok(())
    }
}
