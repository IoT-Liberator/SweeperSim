// SPDX-License-Identifier: Apache-2.0
//! Typed reading of the emulated board's text stream (`allwinner_r16::run_publishing` output).
//!
//! The board does not stamp most of its lines with virtual time, so the
//! parser keeps two clocks. `floor` is a lower bound of the board's time
//! built only from lines whose position in the stream is a function of
//! virtual time (pose periods, turntable and map lines with their own `t=`,
//! the scheduled button press, the final totals); event stamps use it, so
//! two runs of the same inputs publish the same stamps. `latest` also uses
//! the wall-paced `CORE` progress lines and serves status and metrics only.

use crate::{allwinner_r16::AP_CLOCK, tick};
use crate::session::{
    ChannelId, ChannelValue, Domain, Event, FaultKind, FirmwareEstimate, GroundTruth,
    LocalTicks, Pose, RawEstimate, SignalId, SlotId, StampTiming, VirtualTime,
};
use std::path::{Path, PathBuf};

const NS: f64 = 1e9;
/// Ground-truth pose period of the board's observer (4,800,000 AP ticks).
const POSE_PERIOD_NS: u64 = 200_000_000;

/// Shared wire decoder for MCU_EVENTS and LINUX_EVENTS. No floating point
/// intermediates: timestamps are exact through the full 64-bit time base.
pub(crate) fn trace_rows(list: &str) -> Option<Vec<[u64; 4]>> {
    let mut list = list.trim().strip_prefix('[')?.strip_suffix(']')?.trim();
    let mut rows = Vec::new();
    if list.is_empty() { return Some(rows); }
    loop {
        let (row, rest) = list.strip_prefix('[')?.split_once(']')?;
        let mut fields = row.split(',');
        let mut values = [0; 4];
        for v in &mut values {
            let digits = fields.next()?.trim();
            if !digits.as_bytes().iter().all(u8::is_ascii_digit) { return None; }
            *v = digits.parse().ok()?;
        }
        if fields.next().is_some() { return None; }
        rows.push(values);
        if rest.trim().is_empty() { return Some(rows); }
        list = rest.trim_start().strip_prefix(',')?.trim_start();
    }
}

/// A typed event read from one line.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Typed {
    pub time: VirtualTime,
    pub timing: StampTiming,
    pub local: Option<LocalTicks>,
    pub event: Event,
}

/// Replies to the adapter's own control commands.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Ack {
    Paused,
    Resumed,
    Trace(bool),
    Key { key: char, acknowledged: bool },
    Uart0Queued(usize),
    /// The scheduled fault with this ticket has taken effect.
    Fault(u64, VirtualTime),
    /// The answer to an inspection, or why it was refused.
    Inspect(Result<String, String>),
    Error(String),
}

/// Wall-paced progress from a `CORE` line. Diagnostic only.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct Progress {
    pub virtual_ns: u64,
    pub counters: Vec<(String, u64)>,
}

#[derive(Debug, Default, PartialEq)]
pub(crate) struct Outcome {
    pub events: Vec<Typed>,
    pub ack: Option<Ack>,
    pub progress: Option<Progress>,
    /// Counters from the run's closing lines.
    pub totals: Vec<(String, u64)>,
    /// Virtual time the board reports at its end, rounded to the printed digits.
    pub final_ns: Option<u64>,
    /// The scheduled Start/Clean press: `Ok` when the key reached the
    /// board, `Err` with the board's reason when the press failed.
    pub scheduled_press: Option<Result<(), String>>,
    /// The line belongs in the legacy text projection.
    pub project: bool,
}

pub(crate) struct LineParser {
    floor: u64,
    latest: u64,
    poses: u64,
    mcu_ticks: u64,
    committed_mcu: Option<u64>,
    map_dir: Option<PathBuf>,
    /// The slot names of the board's two processors.
    slots: [String; 2],
}

fn field<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    line.split_ascii_whitespace()
        .find_map(|word| word.strip_prefix(key)?.strip_prefix('='))
}

fn seconds(text: &str) -> Option<u64> {
    let value: f64 = text.trim_end_matches('s').parse().ok()?;
    (value.is_finite() && value >= 0.0).then(|| (value * NS).round() as u64)
}

/// Lower bound of a time printed with `decimals` digits after the point.
fn printed(text: &str, decimals: u32) -> Option<u64> {
    let half = 10u64.pow(9 - decimals) / 2;
    seconds(text).map(|ns| ns.saturating_sub(half))
}

impl LineParser {
    fn channel(&self, id: &str) -> ChannelId {
        ChannelId(super::on_slots(id, &self.slots))
    }

    fn mcu_local(&self, ticks: u64) -> Option<LocalTicks> {
        Some(LocalTicks { domain: Domain::Slot(SlotId(self.slots[1].clone())), ticks, ticks_per_second: tick::PER_SECOND })
    }

    pub(crate) fn new(map_dir: Option<PathBuf>, slots: [String; 2]) -> Self {
        Self { floor: 0, latest: 0, poses: 0, mcu_ticks: 0, committed_mcu: None, map_dir, slots }
    }

    /// Deterministic lower bound of the board's virtual time.
    pub(crate) fn floor(&self) -> VirtualTime {
        VirtualTime(self.floor)
    }

    /// Newest virtual time seen on any line, including progress lines.
    pub(crate) fn latest(&self) -> VirtualTime {
        VirtualTime(self.latest.max(self.floor))
    }

    pub(crate) fn mcu_ticks(&self) -> u64 {
        self.mcu_ticks
    }

    /// Only the terminal status uses the final link frontier. It is not
    /// a timestamp for an earlier sensor, pulse or pose observation.
    pub(crate) fn terminal_mcu_ticks(&self) -> u64 {
        self.committed_mcu.unwrap_or(self.mcu_ticks)
    }

    fn raise(&mut self, ns: u64) {
        self.floor = self.floor.max(ns);
        self.latest = self.latest.max(ns);
    }

    fn event(&self, event: Event) -> Typed {
        Typed { time: VirtualTime(self.floor), timing: StampTiming::NotBefore, local: None, event }
    }

    fn signal(&self, id: &str, value: f64) -> Typed {
        self.event(Event::Signal { id: SignalId(super::on_slots(id, &self.slots)), value })
    }

    pub(crate) fn parse(&mut self, line: &str) -> Outcome {
        let mut out = Outcome { project: true, ..Outcome::default() };
        let (head, rest) = line.split_once(' ').unwrap_or((line, ""));
        match head {
            "CONTROL_PAUSE" => {
                out.project = false;
                out.ack = Some(if rest == "on" { Ack::Paused } else { Ack::Resumed });
            }
            "CONTROL_TRACE" => {
                out.project = false;
                out.ack = Some(Ack::Trace(rest == "on"));
            }
            "CONTROL_KEY" => {
                let key = field(line, "key").and_then(|k| k.chars().next()).unwrap_or('?');
                let acknowledged = field(line, "ack") == Some("true");
                out.ack = Some(Ack::Key { key, acknowledged });
                out.events.push(self.event(Event::Log(line.into())));
            }
            "CONTROL_UART0" => {
                if let Some(count) = field(line, "queued").and_then(|n| n.parse().ok()) {
                    out.ack = Some(Ack::Uart0Queued(count));
                }
                out.events.push(self.event(Event::Log(line.into())));
            }
            "CONTROL_FAULT" => {
                out.project = false;
                let at = field(line, "at_ns").and_then(|n| n.parse().ok()).unwrap_or(0);
                out.ack = field(line, "id").and_then(|n| n.parse().ok()).map(|id| Ack::Fault(id, VirtualTime(at)));
            }
            "DISTURBANCE" => {
                let (words, at) = line.rsplit_once(" at_ns=").unwrap_or((line, ""));
                let mut typed = self.event(Event::Log(words.into()));
                typed.time = typed.time.max(VirtualTime(at.parse().unwrap_or(0)));
                out.events.push(typed);
            }
            "SENSE" => {
                out.project = false;
                let at = VirtualTime(field(line, "at_ns").and_then(|n| n.parse().ok()).unwrap_or(0));
                for word in rest.split_ascii_whitespace() {
                    if let Some((name, value)) = word.split_once('=').filter(|(name, _)| name.starts_with("sense.")) {
                        if let Ok(value) = value.parse() {
                            let mut typed = self.signal(name, value);
                            typed.time = typed.time.max(at);
                            out.events.push(typed);
                        }
                    }
                }
            }
            "CONTROL_INSPECT" => {
                out.project = false;
                out.ack = Some(Ack::Inspect(match rest.split_once(' ') {
                    Some(("ok", answer)) => Ok(answer.into()),
                    _ => Err(rest.trim_start_matches("error ").into()),
                }));
            }
            "CONTROL_DEADLINE" => {
                out.project = false;
                if let Some(ticks) = field(line, "ticks").and_then(|n| n.parse::<u64>().ok()) {
                    // AP ticks.
                    // Status only: event stamps must not depend on where an
                    // observer paused.
                    self.latest = self.latest.max(tick::ns(AP_CLOCK.tick(ticks)));
                }
            }
            "CONTROL_ERROR" => {
                out.ack = Some(Ack::Error(rest.into()));
                out.events.push(self.event(Event::Log(line.into())));
            }
            "CORE" => {
                if let Some(ns) = field(line, "virtual").and_then(|v| printed(v, 3)) {
                    self.latest = self.latest.max(ns);
                    let mut counters = Vec::new();
                    for key in ["irq", "svc", "tx", "mcu", "tlv7"] {
                        if let Some(value) = field(line, key).and_then(|v| v.parse().ok()) {
                            counters.push((super::on_slots(&format!("ap.{key}"), &self.slots), value));
                        }
                    }
                    // The sweepersim-unicorn-worker boundary: quanta and full-ring round
                    // trips follow virtual time; the waits are host time.
                    for (key, name) in [("ipc_quanta", "ap.worker.quanta"), ("ipc_saturated", "ap.worker.saturated")] {
                        if let Some(value) = field(line, key).and_then(|v| v.parse().ok()) {
                            counters.push((super::on_slots(name, &self.slots), value));
                        }
                    }
                    for (key, name) in [("ipc_wait", "host_ns.ap.worker_wait"), ("ipc_worker", "host_ns.ap.worker_busy")] {
                        if let Some(ns) = field(line, key).and_then(seconds) {
                            counters.push((name.into(), ns));
                        }
                    }
                    out.progress = Some(Progress { virtual_ns: ns, counters });
                }
            }
            "UART0" => {
                if rest.contains("Kernel panic") || rest.contains("Oops:") {
                    out.events.push(self.event(Event::Fault {
                        slot: Some(SlotId(self.slots[0].clone())),
                        kind: FaultKind::KernelPanic,
                        detail: rest.into(),
                    }));
                }
                out.events.push(self.event(Event::ConsoleLine { channel: self.channel("ap.uart0.tx"), bytes: rest.as_bytes().to_vec() }));
            }
            "STM32" => {
                out.events.push(self.event(Event::ConsoleLine { channel: self.channel("mcu.usart1.tx"), bytes: rest.as_bytes().to_vec() }));
            }
            "POSE" => {
                // The n-th pose line belongs to the n-th or a later period.
                self.poses += 1;
                self.raise(self.poses * POSE_PERIOD_NS);
                let number = |key| field(line, key).and_then(|v| v.parse::<f64>().ok());
                if let (Some(x), Some(y), Some(yaw)) = (number("x"), number("y"), number("yaw")) {
                    out.events.push(self.event(Event::Truth(GroundTruth {
                        at: VirtualTime(self.floor),
                        pose: Pose { position_m: [x, y, 0.0], rpy_rad: [0.0, 0.0, yaw] },
                        linear_velocity_m_s: None,
                        angular_velocity_rad_s: None,
                        wheels: Vec::new(),
                        contacts: Vec::new(),
                    })));
                }
                if let Some(rays) = number("rays") {
                    out.events.push(self.signal("lidar.rays", rays));
                }
            }
            "LDS_DATA" | "LDS_MOTOR" | "LDS_SPEED" => {
                if let Some(ns) = field(line, "t").and_then(|v| printed(v, 3)) {
                    self.raise(ns);
                }
                let on = rest.starts_with("on");
                match head {
                    "LDS_DATA" => out.events.push(self.signal("lidar.data", f64::from(u8::from(on)))),
                    "LDS_MOTOR" => out.events.push(self.signal("lidar.motor", f64::from(u8::from(on)))),
                    _ => {}
                }
                for key in ["rpm", "drive", "sent", "skipped"] {
                    if let Some(value) = field(line, key).and_then(|v| v.parse::<f64>().ok()) {
                        out.events.push(self.signal(&format!("lidar.{key}"), value));
                    }
                }
            }
            "LED_PWM" => {
                let ticks = field(line, "tick").and_then(|v| v.parse::<u64>().ok());
                if let Some(ticks) = ticks {
                    self.mcu_ticks = self.mcu_ticks.max(ticks);
                }
                if let Some(pct) = field(line, "tim2_ch3_pct").and_then(|v| v.parse::<f64>().ok()) {
                    let mut typed = self.signal("mcu.led.pwm_pct", pct);
                    typed.local = ticks.and_then(|ticks| self.mcu_local(ticks));
                    out.events.push(typed);
                }
            }
            "MCU_EVENTS" => out.events.extend(self.mcu_events(rest)),
            "MCU_RESET" => {
                let source = rest.split_ascii_whitespace().next().unwrap_or("");
                let kind = if matches!(source, "IWDG" | "WWDG") { FaultKind::WatchdogReset } else { FaultKind::ProcessorReset };
                let mut typed = self.event(Event::Fault { slot: Some(SlotId(self.slots[1].clone())), kind, detail: line.into() });
                typed.local = field(line, "t_mcu").and_then(seconds).map(|ns| ns * 72 / 1000).and_then(|ticks| self.mcu_local(ticks));
                out.events.push(typed);
            }
            "MAP" => out.events.extend(self.map(line)),
            "EXPLORE_BUTTON" => {
                if let Some(ns) = field(line, "t_abs").and_then(|v| printed(v, 6)) {
                    self.raise(ns);
                }
                let error = line.split_once("btn_error=").map_or("None", |(_, e)| e);
                out.scheduled_press = Some(if error == "None" { Ok(()) } else { Err(error.into()) });
                out.events.push(self.event(Event::Log(line.into())));
            }
            "EXPLORE_SERVICES_OK" => {
                if let Some(ns) = field(line, "t_abs").and_then(|v| printed(v, 3)) {
                    self.raise(ns);
                }
                out.events.push(self.event(Event::Log(line.into())));
            }
            "CPU" => {
                // Closing totals: virtual time to the printed digits, wall
                // time diagnostic.
                if let Some(text) = field(line, "virtual") {
                    if let Some(ns) = printed(text, 3) {
                        self.raise(ns);
                    }
                    out.final_ns = seconds(text);
                }
                for (key, name) in [("IRQ", "ap.irq"), ("SVC", "ap.svc")] {
                    if let Some(value) = field(line, key).and_then(|v| v.parse().ok()) {
                        out.totals.push((name.into(), value));
                    }
                }
            }
            "UART2" => {
                for word in rest.split_ascii_whitespace() {
                    if let Some((key, value)) = word.split_once('=') {
                        if let Ok(value) = value.parse() {
                            out.totals.push((format!("link.{}", key.to_ascii_lowercase()), value));
                        }
                    }
                }
                out.events.push(self.event(Event::Log(line.into())));
            }
            "CLOCK" => {
                // Internal flat CLOCK line written by Board::summary. The
                // link may be unopened (null), or absent on an old stream.
                self.committed_mcu = rest.split_once("\"mcu_committed_ticks\"")
                    .and_then(|(_, tail)| tail.trim_start().strip_prefix(':'))
                    .and_then(|tail| tail.split([',', '}']).next()?.trim().parse().ok());
                out.events.push(self.event(Event::Log(line.into())));
            }
            "SYNC" => {
                for key in ["slices", "with_ap_bytes", "caught_up"] {
                    if let Some(value) = field(line, key).and_then(|v| v.parse().ok()) {
                        out.totals.push((format!("sync.{key}"), value));
                    }
                }
            }
            _ => out.events.push(self.event(Event::Log(line.into()))),
        }
        out
    }

    /// `[tick, channel, a, b]` tuples with the MCU bench's channel numbers.
    fn mcu_events(&mut self, list: &str) -> Vec<Typed> {
        let mut typed = Vec::new();
        for [tick, number, a, b] in trace_rows(list).unwrap_or_default() {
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
            self.mcu_ticks = self.mcu_ticks.max(tick);
            let mut event = self.event(Event::Channel { id: self.channel(id), value });
            event.local = self.mcu_local(tick);
            typed.push(event);
        }
        typed
    }

    /// `MAP t=T NAME=SIZE@INODE:HASH:SOURCE ... busy=B idle=I host_us=H`.
    fn map(&mut self, line: &str) -> Vec<Typed> {
        let Some(at) = field(line, "t") else { return Vec::new() };
        let Some(ns) = printed(at, 3) else { return Vec::new() };
        self.raise(ns);
        let value: f64 = at.parse().unwrap_or(0.0);
        let mut raw = Vec::new();
        for word in line.split_ascii_whitespace().skip(2) {
            let Some((name, entry)) = word.split_once('=') else { continue };
            if matches!(name, "busy" | "idle" | "host_us") {
                continue;
            }
            let mut parts = entry.splitn(3, ':');
            let (Some(size), Some(hash)) = (parts.next(), parts.next()) else { continue };
            let Some((bytes, _inode)) = size.split_once('@') else { continue };
            let Ok(bytes) = bytes.parse() else { continue };
            let file = self.map_dir.as_deref().map(|dir: &Path| dir.join(format!("{name}-{value:07.1}.bin")));
            raw.push(RawEstimate { name: name.into(), bytes, digest: format!("fnv1a64:{hash}"), file });
        }
        if raw.is_empty() {
            return Vec::new();
        }
        vec![self.event(Event::Estimate(FirmwareEstimate {
            sampled_at: VirtualTime(ns),
            frame: "oem-map".into(),
            pose: None,
            path: None,
            map: None,
            raw,
        }))]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_replies_are_acknowledged_and_kept_out_of_the_projection() {
        let mut p = LineParser::new(None, ["ap".into(), "mcu".into()]);
        let paused = p.parse("CONTROL_PAUSE on");
        assert_eq!((paused.ack, paused.project), (Some(Ack::Paused), false));
        assert_eq!(p.parse("CONTROL_PAUSE off").ack, Some(Ack::Resumed));
        let key = p.parse("CONTROL_KEY key=A ack=true");
        assert_eq!(key.ack, Some(Ack::Key { key: 'A', acknowledged: true }));
        assert!(key.project);
        assert_eq!(p.parse("CONTROL_UART0 queued=3").ack, Some(Ack::Uart0Queued(3)));
    }

    #[test]
    fn terminal_mcu_ticks_do_not_retime_observations() {
        let mut p = LineParser::new(None, ["ap".into(), "mcu".into()]);
        let before = p.parse("MCU_EVENTS [[266472000,6,1,0]]");
        assert_eq!(p.terminal_mcu_ticks(), 266472000);
        let at = p.latest();
        for old in [r#"CLOCK {}"#, r#"CLOCK {"mcu_committed_ticks": null}"#] {
            p.parse(old);
            assert_eq!(p.terminal_mcu_ticks(), 266472000);
        }
        let clock = p.parse(r#"CLOCK {"mcu_committed_ticks": 269928000, "sync_gap_us": 500}"#);
        assert!(clock.project && matches!(clock.events[0].event, Event::Log(_)));
        assert_eq!(p.terminal_mcu_ticks(), 269928000);
        assert_eq!(p.mcu_ticks(), 266472000);
        assert_eq!(before.events[0].local.as_ref().unwrap().ticks, 266472000);
        assert_eq!(p.latest(), at);
    }

    #[test]
    fn the_worker_boundary_reaches_the_counters() {
        let mut p = LineParser::new(None, ["ap".into(), "mcu".into()]);
        let core = p.parse("CORE pc=C0011950 virtual=59.382 wall=38.99 irq=27725 svc=107567 tx=28654 mcu=44315 tlv7=203 sync_gap_us=1045.958 sync_peak_us=99500.250 idle=27.447 busy=7.659 ipc_quanta=61813 ipc_wait=12.507 ipc_worker=11.567 ipc_saturated=0");
        let counters = core.progress.unwrap().counters;
        for expected in [
            ("ap.worker.quanta", 61_813),
            ("ap.worker.saturated", 0),
            ("host_ns.ap.worker_wait", 12_507_000_000),
            ("host_ns.ap.worker_busy", 11_567_000_000),
        ] {
            assert!(counters.contains(&(expected.0.into(), expected.1)), "{expected:?} in {counters:?}");
        }
    }

    #[test]
    fn stamps_come_only_from_lines_placed_by_virtual_time() {
        let mut p = LineParser::new(None, ["ap".into(), "mcu".into()]);
        let core = p.parse("CORE pc=C0011950 virtual=59.382 wall=38.99 irq=27725 svc=107567 tx=28654 mcu=44315 tlv7=203 sync_gap_us=1045.958 sync_peak_us=99500.250 idle=27.447 busy=7.659");
        assert!(core.events.is_empty());
        assert_eq!(core.progress.unwrap().counters[0], ("ap.irq".into(), 27725));
        assert_eq!(p.floor(), VirtualTime(0));
        assert_eq!(p.latest(), VirtualTime(59_381_500_000));
        let press = p.parse("EXPLORE_BUTTON t_abs=0.100698 acked=True btn_field={'anyPressed': True, 'keyCount': 1, 'lastKey': 'KeyA'} btn_error=None");
        assert_eq!(press.scheduled_press, Some(Ok(())));
        assert_eq!(p.floor(), VirtualTime(100_697_500));
        let failed = p.parse("EXPLORE_BUTTON t_abs=0.100698 acked=False btn_field=None btn_error=link closed early");
        assert_eq!(failed.scheduled_press, Some(Err("link closed early".into())));
        let pose = p.parse("POSE x=11.4300 y=3.3200 yaw=1.3397 rays=0");
        assert_eq!(p.floor(), VirtualTime(200_000_000));
        let Event::Truth(truth) = &pose.events[0].event else { panic!() };
        assert_eq!(truth.pose.position_m, [11.43, 3.32, 0.0]);
        assert_eq!(pose.events[0].timing, StampTiming::NotBefore);
        p.parse("LDS_DATA off t=0.417 rpm=0.0");
        assert_eq!(p.floor(), VirtualTime(416_500_000));
        let line = p.parse("UART0 [    0.000000] Linux version 3.4.39");
        assert_eq!(line.events[0].event, Event::ConsoleLine {
            channel: ChannelId("ap.uart0.tx".into()),
            bytes: b"[    0.000000] Linux version 3.4.39".to_vec(),
        });
        assert_eq!(line.events[0].time, VirtualTime(416_500_000));
        let last = p.parse("CPU IRQ=28016 SVC=108242 virtual=60.000s wall=39.323s");
        assert_eq!(last.final_ns, Some(60_000_000_000));
        assert_eq!(p.floor(), VirtualTime(59_999_500_000));
    }

    #[test]
    fn mcu_trace_and_maps_become_channel_events_and_raw_estimates() {
        let mut p = LineParser::new(Some("/dumps".into()), ["ap".into(), "mcu".into()]);
        let trace = p.parse("MCU_EVENTS [[180036000,2,170,0],[180036100,4,1,255],[180040000,7,1,0]]");
        assert_eq!(trace.events.len(), 3);
        assert_eq!(trace.events[1].event, Event::Channel {
            id: ChannelId("mcu.spi2".into()),
            value: ChannelValue::SpiWords { bits: 8, mosi: 1, miso: 255 },
        });
        assert_eq!(trace.events[0].local.as_ref().unwrap().ticks, 180_036_000);
        let map = p.parse("MAP t=30.000 GridMap=1024@77:00ff00ff00ff00ff:walk:4/4 ChargerPose=-:walk-none busy=1.000000 idle=2.000000 host_us=17");
        let Event::Estimate(estimate) = &map.events[0].event else { panic!() };
        assert_eq!(estimate.raw.len(), 1);
        assert_eq!(estimate.raw[0].bytes, 1024);
        assert_eq!(estimate.raw[0].file.as_deref(), Some(Path::new("/dumps/GridMap-00030.0.bin")));
        assert_eq!(p.floor(), VirtualTime(29_999_500_000));
    }
}
