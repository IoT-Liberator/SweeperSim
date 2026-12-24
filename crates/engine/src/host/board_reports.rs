// SPDX-License-Identifier: Apache-2.0
//! What a session makes of the board's reports: its events, the answers to its
//! commands, its counters and its clock. An event is stamped with the board's
//! virtual time of the moment it happened: what the MCU did, with the moment of
//! its own tick, which can lie before events already published.

use crate::{
    allwinner_r16::{apps_line, moment, Inspected, Maps, Report, Scanner, AP_CLOCK},
    session::{
        ChannelId, ChannelValue, Domain, Event, FaultKind, FirmwareEstimate, GroundTruth, LocalTicks, Pose,
        RawEstimate, SignalId, SlotId, StampTiming, VirtualTime,
    },
    tick,
};
use std::path::PathBuf;

/// A typed event of a report.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Typed {
    pub time: VirtualTime,
    pub timing: StampTiming,
    pub local: Option<LocalTicks>,
    pub event: Event,
}

/// Replies to the adapter's own commands.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Ack {
    Paused,
    Resumed,
    Trace(bool),
    Key { key: char, acknowledged: bool },
    /// The console input with this ticket is on its way.
    Uart0Queued(u64),
    /// The scheduled fault with this ticket has taken effect.
    Fault(u64, VirtualTime),
    /// The answer to an inspection, or why it was refused.
    Inspect(Result<Inspected, String>),
    /// The console input with this ticket was not taken, and why.
    Uart0Refused(u64, String),
}

#[derive(Debug, Default, PartialEq)]
pub(crate) struct Outcome {
    pub events: Vec<Typed>,
    pub ack: Option<Ack>,
    /// Counters that change while the run goes on, paced by the wall clock.
    pub progress: Option<Vec<(String, u64)>>,
    /// Counters of the run's closing reports.
    pub totals: Vec<(String, u64)>,
    /// The scheduled Start/Clean press: `Ok` when the key reached the
    /// board, `Err` with the board's reason when the press failed.
    pub scheduled_press: Option<Result<(), String>>,
    /// The report is part of the apps' text.
    pub project: bool,
}

pub(crate) struct Reader {
    now: u64,
    mcu_ticks: u64,
    committed_mcu: Option<u64>,
    map_dir: Option<PathBuf>,
    /// The slot names of the board's two processors.
    slots: [String; 2],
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
    pub(crate) fn new(map_dir: Option<PathBuf>, slots: [String; 2]) -> Self {
        Self { now: 0, mcu_ticks: 0, committed_mcu: None, map_dir, slots }
    }

    /// The board's virtual time as of its latest report.
    pub(crate) fn now(&self) -> VirtualTime {
        VirtualTime(self.now)
    }

    pub(crate) fn mcu_ticks(&self) -> u64 {
        self.mcu_ticks
    }

    /// Only the terminal status uses the final link frontier. It is not
    /// a timestamp for an earlier sensor, pulse or pose observation.
    pub(crate) fn terminal_mcu_ticks(&self) -> u64 {
        self.committed_mcu.unwrap_or(self.mcu_ticks)
    }

    fn channel(&self, id: &str) -> ChannelId {
        ChannelId(super::on_slots(id, &self.slots))
    }

    fn mcu_local(&self, ticks: u64) -> Option<LocalTicks> {
        Some(LocalTicks { domain: Domain::Slot(SlotId(self.slots[1].clone())), ticks, ticks_per_second: tick::PER_SECOND })
    }

    fn event(&self, event: Event) -> Typed {
        Typed { time: self.now(), timing: StampTiming::Exact, local: None, event }
    }

    fn log(&self, report: &Report) -> Typed {
        self.event(Event::Log(apps_line(report)))
    }

    /// `typed`, at the board's moment `at` (simulator ticks). Where that is
    /// unknown, it happened at some time and no later: not before the start.
    fn dated(typed: Typed, at: Option<u64>) -> Typed {
        match at {
            Some(at) => Typed { time: VirtualTime(tick::ns(at)), ..typed },
            None => Typed { time: VirtualTime(0), timing: StampTiming::NotBefore, ..typed },
        }
    }

    fn signal(&self, id: &str, value: f64) -> Typed {
        self.event(Event::Signal { id: SignalId(super::on_slots(id, &self.slots)), value })
    }

    fn counter(&self, name: &str, value: u64) -> (String, u64) {
        (super::on_slots(name, &self.slots), value)
    }

    /// Take in a report that the board made at AP tick `ap_ticks`.
    pub(crate) fn read(&mut self, ap_ticks: u64, report: &Report) -> Outcome {
        self.now = self.now.max(ns_of_ap(ap_ticks));
        let mut out = Outcome { project: true, ..Outcome::default() };
        match report {
            Report::Paused(on) => {
                out.project = false;
                out.ack = Some(if *on { Ack::Paused } else { Ack::Resumed });
            }
            Report::Tracing(on) => {
                out.project = false;
                out.ack = Some(Ack::Trace(*on));
            }
            Report::Key { key, acknowledged } => {
                out.ack = Some(Ack::Key { key: *key, acknowledged: *acknowledged });
                out.events.push(self.log(report));
            }
            Report::Uart0Queued { ticket, .. } => {
                out.ack = Some(Ack::Uart0Queued(*ticket));
                out.events.push(self.log(report));
            }
            Report::FaultApplied { id, at_ns } => {
                out.project = false;
                out.ack = Some(Ack::Fault(*id, VirtualTime(*at_ns)));
            }
            Report::Disturbance { record, at_ns } => {
                let mut typed = self.event(Event::Log(record.clone()));
                typed.time = VirtualTime(*at_ns);
                out.events.push(typed);
            }
            Report::Sense { values, at, .. } => {
                out.project = false;
                out.events.extend(values.iter().map(|(name, value)| Self::dated(self.signal(name, *value), *at)));
            }
            Report::Inspected(answer) => {
                out.project = false;
                out.ack = Some(Ack::Inspect(answer.clone()));
            }
            Report::Deadline { .. } => out.project = false,
            Report::Refused { ticket, why } => {
                out.ack = ticket.map(|ticket| Ack::Uart0Refused(ticket, why.clone()));
                out.events.push(self.log(report));
            }
            Report::Progress(p) => {
                let mut counters: Vec<_> = [
                    ("ap.irq", p.irq), ("ap.svc", p.svc), ("ap.tx", p.uart2_tx), ("ap.mcu", p.mcu_rx), ("ap.tlv7", p.tlv7),
                    // The sweepersim-unicorn-worker boundary: quanta and full-ring round
                    // trips follow virtual time; the waits are host time.
                    ("ap.worker.quanta", p.quanta), ("ap.worker.saturated", p.saturated),
                ]
                .into_iter()
                .map(|(name, value)| self.counter(name, value))
                .collect();
                for (name, seconds) in [("host_ns.ap.worker_wait", p.wait_s), ("host_ns.ap.worker_busy", p.worker_s)] {
                    counters.push((name.into(), (seconds * 1e9).round() as u64));
                }
                out.progress = Some(counters);
            }
            Report::Console(text) => {
                if text.contains("Kernel panic") || text.contains("Oops:") {
                    out.events.push(self.event(Event::Fault {
                        slot: Some(SlotId(self.slots[0].clone())),
                        kind: FaultKind::KernelPanic,
                        detail: text.clone(),
                    }));
                }
                out.events.push(self.event(Event::ConsoleLine { channel: self.channel("ap.uart0.tx"), bytes: text.as_bytes().to_vec() }));
            }
            Report::McuConsole { text, at } => {
                let line = self.event(Event::ConsoleLine { channel: self.channel("mcu.usart1.tx"), bytes: text.as_bytes().to_vec() });
                out.events.push(Self::dated(line, *at));
            }
            Report::Pose { pose: [x, y, yaw], rays } => {
                out.events.push(self.event(Event::Truth(GroundTruth {
                    at: self.now(),
                    pose: Pose { position_m: [*x, *y, 0.0], rpy_rad: [0.0, 0.0, *yaw] },
                    linear_velocity_m_s: None,
                    angular_velocity_rad_s: None,
                    wheels: Vec::new(),
                    contacts: Vec::new(),
                })));
                out.events.push(self.signal("lidar.rays", *rays as f64));
            }
            Report::Scanner { change, .. } => {
                let signals: &[(&str, f64)] = &match *change {
                    Scanner::Data { on, rpm } => vec![("lidar.data", f64::from(u8::from(on))), ("lidar.rpm", rounded(rpm, 1))],
                    Scanner::MotorOn { drive } => vec![("lidar.motor", 1.), ("lidar.drive", rounded(drive, 3))],
                    Scanner::MotorOff { rpm } => vec![("lidar.motor", 0.), ("lidar.rpm", rounded(rpm, 1))],
                    Scanner::Speed { rpm, drive, sent, skipped } => vec![
                        ("lidar.rpm", rounded(rpm, 2)), ("lidar.drive", rounded(drive, 4)),
                        ("lidar.sent", sent as f64), ("lidar.skipped", skipped as f64),
                    ],
                };
                out.events.extend(signals.iter().map(|&(id, value)| self.signal(id, value)));
            }
            Report::Lamp { pct, mcu_ticks, at } => {
                self.mcu_ticks = self.mcu_ticks.max(*mcu_ticks);
                let mut typed = self.signal("mcu.led.pwm_pct", rounded(*pct, 1));
                typed.local = self.mcu_local(*mcu_ticks);
                out.events.push(Self::dated(typed, *at));
            }
            Report::McuEvents { rows, epochs } => out.events = self.mcu_events(rows, *epochs),
            Report::McuReset { source, ticks, at, .. } => {
                let kind = if matches!(*source, "IWDG" | "WWDG") { FaultKind::WatchdogReset } else { FaultKind::ProcessorReset };
                let mut typed = self.event(Event::Fault { slot: Some(SlotId(self.slots[1].clone())), kind, detail: apps_line(report) });
                typed.local = self.mcu_local(*ticks);
                out.events.push(Self::dated(typed, *at));
            }
            Report::Maps(maps) => out.events.extend(self.estimate(maps)),
            Report::CleanPressed { outcome, .. } => {
                out.scheduled_press = Some(outcome.as_ref().map(|_| ()).map_err(Clone::clone));
                out.events.push(self.log(report));
            }
            Report::CpuTotals { irq, svc, .. } => {
                out.totals = vec![self.counter("ap.irq", *irq), self.counter("ap.svc", *svc)];
            }
            Report::LinkTotals(link) => {
                out.totals = [
                    ("link.ap_tx", link.ap_tx), ("link.mcu_tx", link.mcu_tx), ("link.pending", link.pending as u64),
                    ("link.ap_pending", link.ap_pending as u64), ("link.prelink", link.prelink),
                    ("link.version_crc", link.version_crc), ("link.tlv7", link.tlv7), ("link.resets", link.resets),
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
            Report::Coupling { slices, with_ap_bytes, caught_up, .. } => {
                out.totals = [("sync.slices", slices), ("sync.with_ap_bytes", with_ap_bytes), ("sync.caught_up", caught_up)]
                    .map(|(name, &value)| (name.to_string(), value))
                    .to_vec();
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
            | Report::KernelMessage(_)
            | Report::Notice(_)
            | Report::ScannerTotals { .. }
            | Report::ExploreOk
            | Report::ExploreUnresolved(_)
            | Report::Worker(_)
            | Report::Uart0Drained
            | Report::RobotMapEvery(_) => out.events.push(self.log(report)),
        }
        out
    }

    /// The bench's channel numbers. An event's moment is its MCU tick, carried
    /// to the board's clock once the link is open.
    fn mcu_events(&mut self, rows: &[[u64; 4]], epochs: Option<(u64, u64)>) -> Vec<Typed> {
        let mut typed = Vec::new();
        for &[at, number, a, b] in rows {
            let (id, value) = match number {
                1 => ("mcu.usart1.tx", ChannelValue::Bytes(vec![a as u8])),
                2 => ("mcu.usart2.tx", ChannelValue::Bytes(vec![a as u8])),
                3 => ("mcu.usart2.rx", ChannelValue::Bytes(vec![a as u8])),
                4 => ("mcu.spi2", ChannelValue::SpiWords { bits: 8, mosi: a as u32, miso: b as u32 }),
                5 => ("mcu.imu.drdy", ChannelValue::Digital(a != 0)),
                6 => ("mcu.encoder.left", ChannelValue::Encoder { high: a != 0 }),
                7 => ("mcu.encoder.right", ChannelValue::Encoder { high: a != 0 }),
                _ => continue,
            };
            self.mcu_ticks = self.mcu_ticks.max(at);
            let mut event = self.event(Event::Channel { id: self.channel(id), value });
            event.local = self.mcu_local(at);
            typed.push(Self::dated(event, moment(epochs, at)));
        }
        typed
    }

    fn estimate(&self, maps: &Maps) -> Option<Typed> {
        let raw: Vec<_> = maps.files.iter().filter_map(|file| {
            let (bytes, _, hash) = file.found?;
            let path = self.map_dir.as_deref().map(|dir| dir.join(format!("{}-{:07.1}.bin", file.name, maps.at)));
            Some(RawEstimate { name: file.name.into(), bytes: bytes as u64, digest: format!("fnv1a64:{hash:016x}"), file: path })
        }).collect();
        (!raw.is_empty()).then(|| {
            self.event(Event::Estimate(FirmwareEstimate {
                sampled_at: self.now(),
                frame: "oem-map".into(),
                pose: None,
                path: None,
                map: None,
                raw,
            }))
        })
    }
}

#[cfg(test)]
mod tests;
