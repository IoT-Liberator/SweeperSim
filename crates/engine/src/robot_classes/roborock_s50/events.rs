// SPDX-License-Identifier: Apache-2.0
//! What a session makes of a run's reports: its events, its counters and
//! its clock. An event is stamped with the half's virtual time of the moment it
//! happened: what the MCU did, with the moment of its own tick, which can lie
//! before events already published.

use super::capabilities::{on_slots, slot_of};
use crate::{
    processor::allwinner_r16::AP_CLOCK,
    robot_classes::roborock_s50::linux::{moment, report_line, Maps, Report, Scanner},
    robot_classes::{
        roborock_s50::{BUTTONS, PIN_CHANNELS},
        Happening,
    },
    session::{
        ChannelId, ChannelValue, Domain, Event, FaultKind, FirmwareEstimate, GroundTruth,
        InjectionId, LocalTicks, Pose, RawEstimate, SignalId, SlotId, StampTiming, VirtualTime,
    },
    tick,
};
use std::num::NonZeroU64;

#[derive(Debug, Default, PartialEq)]
pub(crate) struct Outcome {
    pub events: Vec<Happening>,
    /// Counters that change while the run goes on, paced by the wall clock.
    pub progress: Option<Vec<(String, u64)>>,
    /// Counters of the run's closing reports.
    pub totals: Vec<(String, u64)>,
    /// The scheduled press could not be made: the session's ticket and why.
    pub refused: Option<(u64, String)>,
}

pub(crate) struct Reader {
    now: u64,
    mcu_ticks: u64,
    committed_mcu: Option<u64>,
    /// The slot names of the two processors.
    slots: [String; 2],
    /// The session's ticket of the press the Linux half makes by itself.
    scheduled: Option<u64>,
}

fn ns_of_ap(ticks: u64) -> u64 {
    tick::ns(AP_CLOCK.tick(ticks))
}

/// The value as it reads with `decimals` digits after the point, which is what
/// the scanner's and the lamp's signals carry.
fn rounded(value: f64, decimals: usize) -> f64 {
    format!("{value:.decimals$}").parse().expect("a number")
}

impl Reader {
    pub(crate) fn new(slots: [String; 2], scheduled: Option<u64>) -> Self {
        Self {
            now: 0,
            mcu_ticks: 0,
            committed_mcu: None,
            slots,
            scheduled,
        }
    }

    /// The half's virtual time as of its latest report.
    pub(super) fn now(&self) -> VirtualTime {
        VirtualTime(self.now)
    }

    pub(super) fn mcu_ticks(&self) -> u64 {
        self.mcu_ticks
    }

    /// Only the terminal status uses the final link frontier. It is not
    /// a timestamp for an earlier sensor, pulse or pose observation.
    pub(super) fn terminal_mcu_ticks(&self) -> u64 {
        self.committed_mcu.unwrap_or(self.mcu_ticks)
    }

    fn channel(&self, id: &str) -> ChannelId {
        ChannelId(on_slots(id, &self.slots))
    }

    fn mcu_local(&self, ticks: u64) -> Option<LocalTicks> {
        Some(LocalTicks {
            domain: Domain::Slot(SlotId(self.slots[1].clone())),
            ticks,
            ticks_per_second: tick::PER_SECOND,
        })
    }

    fn event(&self, event: Event) -> Happening {
        Happening::at(self.now(), event)
    }

    /// `event`, as what the processor that `id` is on did; none for an id of
    /// the body.
    fn on(&self, id: &str, event: Event) -> Happening {
        Happening {
            slot: slot_of(id, &self.slots),
            ..self.event(event)
        }
    }

    fn log(&self, report: &Report) -> Happening {
        self.event(Event::Log(report_line(report)))
    }

    /// `typed`, at the half's moment `at` (simulator ticks). Where that is
    /// unknown, it happened at some time and no later: not before the start.
    fn dated(typed: Happening, at: Option<u64>) -> Happening {
        match at {
            Some(at) => Happening {
                time: VirtualTime(tick::ns(at)),
                ..typed
            },
            None => Happening {
                time: VirtualTime(0),
                timing: StampTiming::NotBefore,
                ..typed
            },
        }
    }

    fn signal(&self, id: &str, value: f64) -> Happening {
        self.on(
            id,
            Event::Signal {
                id: SignalId(on_slots(id, &self.slots)),
                value,
            },
        )
    }

    fn counter(&self, name: &str, value: u64) -> (String, u64) {
        (on_slots(name, &self.slots), value)
    }

    /// Take in a report that the half made at AP tick `ap_ticks`.
    pub(crate) fn read(&mut self, ap_ticks: u64, report: &Report) -> Outcome {
        self.now = self.now.max(ns_of_ap(ap_ticks));
        let mut out = Outcome::default();
        match report {
            // The session tells what it applied itself.
            Report::Disturbance { .. } => {}
            Report::Sense { values, at, .. } => {
                out.events.extend(
                    values
                        .iter()
                        .map(|(name, value)| Self::dated(self.signal(name, *value), *at)),
                );
            }
            Report::Progress(p) => {
                let mut counters: Vec<_> = [
                    ("ap.irq", p.irq),
                    ("ap.svc", p.svc),
                    ("ap.tx", p.uart2_tx),
                    ("ap.mcu", p.mcu_rx),
                    ("ap.tlv7", p.tlv7),
                    // The sweepersim-unicorn-worker boundary: quanta and full-ring round
                    // trips follow virtual time; the waits are host time.
                    ("ap.worker.quanta", p.quanta),
                    ("ap.worker.saturated", p.saturated),
                ]
                .into_iter()
                .map(|(name, value)| self.counter(name, value))
                .collect();
                for (what, seconds) in [("worker_wait", p.wait_s), ("worker_busy", p.worker_s)] {
                    let name = format!("host_ns.{}.{what}", self.slots[0]);
                    counters.push((name, (seconds * 1e9).round() as u64));
                }
                out.progress = Some(counters);
            }
            Report::Console(text) => {
                if text.contains("Kernel panic") || text.contains("Oops:") {
                    out.events.push(self.on(
                        "ap.",
                        Event::Fault {
                            slot: slot_of("ap.", &self.slots),
                            kind: FaultKind::KernelPanic,
                            detail: text.clone(),
                        },
                    ));
                }
                let line = Event::ConsoleLine {
                    channel: self.channel("ap.uart0.tx"),
                    bytes: text.as_bytes().to_vec(),
                };
                out.events.push(self.on("ap.uart0.tx", line));
            }
            Report::McuConsole { text, at } => {
                let line = Event::ConsoleLine {
                    channel: self.channel("mcu.usart1.tx"),
                    bytes: text.as_bytes().to_vec(),
                };
                let line = self.on("mcu.usart1.tx", line);
                out.events.push(Self::dated(line, *at));
            }
            Report::Pose {
                pose: [x, y, yaw],
                rays,
            } => {
                out.events.push(self.event(Event::Truth(GroundTruth {
                    at: self.now(),
                    pose: Pose {
                        position_m: [*x, *y, 0.0],
                        rpy_rad: [0.0, 0.0, *yaw],
                    },
                    linear_velocity_m_s: None,
                    angular_velocity_rad_s: None,
                    wheels: Vec::new(),
                    contacts: Vec::new(),
                })));
                out.events.push(self.signal("lidar.rays", *rays as f64));
            }
            Report::Scanner { change, .. } => {
                let signals: &[(&str, f64)] = &match *change {
                    Scanner::Data { on, rpm } => vec![
                        ("lidar.data", f64::from(u8::from(on))),
                        ("lidar.rpm", rounded(rpm, 1)),
                    ],
                    Scanner::MotorOn { drive } => {
                        vec![("lidar.motor", 1.), ("lidar.drive", rounded(drive, 3))]
                    }
                    Scanner::MotorOff { rpm } => {
                        vec![("lidar.motor", 0.), ("lidar.rpm", rounded(rpm, 1))]
                    }
                    Scanner::Speed {
                        rpm,
                        drive,
                        sent,
                        skipped,
                    } => vec![
                        ("lidar.rpm", rounded(rpm, 2)),
                        ("lidar.drive", rounded(drive, 4)),
                        ("lidar.sent", sent as f64),
                        ("lidar.skipped", skipped as f64),
                    ],
                };
                out.events
                    .extend(signals.iter().map(|&(id, value)| self.signal(id, value)));
            }
            Report::Lamp { pct, mcu_ticks, at } => {
                self.mcu_ticks = self.mcu_ticks.max(*mcu_ticks);
                let mut typed = self.signal("mcu.led.pwm_pct", rounded(*pct, 1));
                typed.local = self.mcu_local(*mcu_ticks);
                out.events.push(Self::dated(typed, *at));
            }
            Report::McuEvents { rows, epochs } => out.events = self.mcu_events(rows, *epochs),
            Report::McuReset {
                source, ticks, at, ..
            } => {
                let kind = if matches!(*source, "IWDG" | "WWDG") {
                    FaultKind::WatchdogReset
                } else {
                    FaultKind::ProcessorReset
                };
                let fault = Event::Fault {
                    slot: slot_of("mcu.", &self.slots),
                    kind,
                    detail: report_line(report),
                };
                let mut typed = self.on("mcu.", fault);
                typed.local = self.mcu_local(*ticks);
                out.events.push(Self::dated(typed, *at));
            }
            Report::Maps(maps) => out.events.extend(self.estimate(maps)),
            Report::CleanPressed { outcome, .. } => {
                out.events.push(self.log(report));
                if let Some(ticket) = self.scheduled.take().and_then(NonZeroU64::new) {
                    match outcome {
                        Ok(_) => out
                            .events
                            .push(self.event(Event::InjectionApplied(InjectionId(ticket)))),
                        Err(why) => out.refused = Some((ticket.get(), why.to_string())),
                    }
                }
            }
            Report::Key { key, acknowledged } => {
                out.events.push(self.log(report));
                if let Some((button, _)) = BUTTONS.iter().find(|(_, of)| of == key) {
                    out.events.push(self.event(Event::Key {
                        button: (*button).into(),
                        acknowledged: *acknowledged,
                    }));
                }
            }
            Report::CpuTotals { irq, svc, .. } => {
                out.totals = vec![self.counter("ap.irq", *irq), self.counter("ap.svc", *svc)];
            }
            Report::LinkTotals(link) => {
                out.totals = [
                    ("link.ap_tx", link.ap_tx),
                    ("link.mcu_tx", link.mcu_tx),
                    ("link.pending", link.pending as u64),
                    ("link.ap_pending", link.ap_pending as u64),
                    ("link.prelink", link.prelink),
                    ("link.version_crc", link.version_crc),
                    ("link.tlv7", link.tlv7),
                    ("link.resets", link.resets),
                    ("link.rx_inactive", link.rx_inactive),
                ]
                .map(|(name, value)| (name.to_string(), value))
                .to_vec();
                out.events.push(self.log(report));
            }
            Report::ClockTotals(clocks) => {
                self.committed_mcu = clocks.epochs.map(|(_, _, committed)| committed);
                out.events.push(self.log(report));
            }
            Report::Coupling {
                slices,
                with_ap_bytes,
                caught_up,
                ..
            } => {
                out.totals = [
                    ("sync.slices", slices),
                    ("sync.with_ap_bytes", with_ap_bytes),
                    ("sync.caught_up", caught_up),
                ]
                .map(|(name, &value)| (name.to_string(), value))
                .to_vec();
            }
            // The processor's own word about itself.
            Report::Notice(_) => {
                let log = self.log(report);
                out.events.push(Happening {
                    slot: slot_of("ap.", &self.slots),
                    ..log
                });
            }
            Report::McuNotice(_) => {
                let log = self.log(report);
                out.events.push(Happening {
                    slot: slot_of("mcu.", &self.slots),
                    ..log
                });
            }
            Report::Setup(_)
            | Report::Milestone(_)
            | Report::McuReadyAfterReset { .. }
            | Report::Panel { .. }
            | Report::LinuxEvents(_)
            | Report::Scan(_)
            | Report::StartUnresolved
            | Report::ServicesUp { .. }
            | Report::RobotMap(_)
            | Report::ScannerTotals { .. }
            | Report::ExploreOk
            | Report::ExploreUnresolved(_)
            | Report::Worker(_)
            | Report::Uart0Queued { .. }
            | Report::Uart0Drained
            | Report::Refused { .. } => out.events.push(self.log(report)),
            // Posted to an app as it stands.
            Report::MapRead(_) => {}
        }
        out
    }

    /// The bench's channel numbers. An event's moment is its MCU tick, carried
    /// to the half's clock once the link is open.
    fn mcu_events(&mut self, rows: &[[u64; 4]], epochs: Option<(u64, u64)>) -> Vec<Happening> {
        let mut typed = Vec::new();
        for &[at, number, a, b] in rows {
            let value = match number {
                1..=3 => ChannelValue::Bytes(vec![a as u8]),
                4 => ChannelValue::SpiWords {
                    bits: 8,
                    mosi: a as u32,
                    miso: b as u32,
                },
                5 => ChannelValue::Digital(a != 0),
                6 | 7 => ChannelValue::Encoder { high: a != 0 },
                _ => continue,
            };
            let id = PIN_CHANNELS[number as usize - 1];
            self.mcu_ticks = self.mcu_ticks.max(at);
            let mut event = self.on(
                id,
                Event::Channel {
                    id: self.channel(id),
                    value,
                },
            );
            event.local = self.mcu_local(at);
            typed.push(Self::dated(event, moment(epochs, at)));
        }
        typed
    }

    fn estimate(&self, maps: &Maps) -> Option<Happening> {
        let raw: Vec<_> = maps
            .files
            .iter()
            .filter_map(|file| {
                let (bytes, _, hash) = file.found?;
                Some(RawEstimate {
                    name: file.name.into(),
                    bytes: bytes as u64,
                    digest: format!("fnv1a64:{hash:016x}"),
                    file: file.dumped.clone(),
                })
            })
            .collect();
        (!raw.is_empty()).then(|| {
            self.event(Event::Estimate(FirmwareEstimate {
                sampled_at: self.now(),
                frame: "oem-map".into(),
                pose: None,
                path: None,
                raw,
            }))
        })
    }
}

#[cfg(test)]
mod tests;
