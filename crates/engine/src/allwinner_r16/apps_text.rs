// SPDX-License-Identifier: Apache-2.0
//! The lines of text the desktop apps and the board's command line read: one
//! for each [`Report`].

use super::{python_bool, robot_map_period, Command, Report, Scanner, MCU_BOOT};
use crate::{
    processor::{Inspect, Inspected},
    session::{FaultSpec, FaultTarget, FaultValue, VirtualDuration},
    tick,
};
use std::fmt::Write as _;

/// The command a line of the apps says; `None` for an empty line.
pub(crate) fn command(line: &str) -> Option<Result<Command, String>> {
    let words: Vec<&str> = line.split_ascii_whitespace().collect();
    let command = match words.as_slice() {
        [] => return None,
        ["quit"] => Command::Quit,
        ["trace", state @ ("on" | "off")] => Command::Trace(*state == "on"),
        ["pause"] => Command::Pause,
        ["resume"] => Command::Resume,
        ["key", key @ ("A" | "B" | "C")] => Command::Key(char::from(key.as_bytes()[0])),
        ["robot-map", value] => match robot_map_period(value) {
            Ok(period) => Command::RobotMap(period),
            Err(error) => return Some(Err(format!("expected {error}"))),
        },
        ["fault", words @ ..] => match fault(words) {
            Some(command) => command,
            None => return Some(Err(FAULT_USAGE.into())),
        },
        ["pause-at", ns] => match ns.parse() {
            Ok(ns) => Command::PauseAt { ns },
            Err(_) => return Some(Err("expected pause-at NS".into())),
        },
        ["inspect", query @ ..] => match inspection(query) {
            Ok(query) => Command::Inspect(query),
            Err(why) => return Some(Err(why)),
        },
        ["uart0", data @ ..] => match hex_bytes(data) {
            Some(bytes) => Command::Uart0 { ticket: 0, bytes },
            None => return Some(Err("expected uart0 HEXBYTES".into())),
        },
        _ => {
            return Some(Err("expected key A/B/C, uart0 HEXBYTES, trace on/off, robot-map SECONDS|off, \
                 fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N], pause, pause-at NS, inspect QUERY, resume or quit"
                .into()))
        }
    };
    Some(Ok(command))
}

/// The commands of a source of lines.
pub(crate) fn commands(mut lines: impl FnMut() -> Option<String>) -> impl FnMut() -> Option<Result<Command, String>> {
    move || loop {
        if let Some(said) = command(&lines()?) {
            return Some(said);
        }
    }
}

pub(crate) const FAULT_USAGE: &str = "expected fault ID AT_NS|- DUR_NS|- KIND TARGET on|off [NAME=N]";

fn fault(words: &[&str]) -> Option<Command> {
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
    Some(Command::Fault { id: id.parse().ok()?, at_ns: optional(at)?, spec })
}

fn inspection(words: &[&str]) -> Result<Inspect, String> {
    match words {
        ["regs"] => Ok(Inspect::Registers),
        ["mem", from, bytes] => match (from.parse(), bytes.parse()) {
            (Ok(from), Ok(bytes)) => Ok(Inspect::Memory { from, bytes }),
            _ => Err("expected mem ADDRESS BYTES".into()),
        },
        _ => Err("expected regs or mem ADDRESS BYTES".into()),
    }
}

fn hex_bytes(words: &[&str]) -> Option<Vec<u8>> {
    let digits: String = words.concat();
    if digits.is_empty() || digits.len() % 2 != 0 || !digits.bytes().all(|b| b.is_ascii_hexdigit()) {
        return None;
    }
    (0..digits.len()).step_by(2).map(|i| u8::from_str_radix(&digits[i..i + 2], 16).ok()).collect()
}

fn answer(inspected: &Inspected) -> String {
    match inspected {
        Inspected::Registers(registers) => {
            registers.iter().map(|(n, v)| format!("{n}={v}")).collect::<Vec<_>>().join(",")
        }
        Inspected::Memory(values) => values.iter().map(|b| format!("{b:02x}")).collect(),
    }
}

/// The rows of an `MCU_EVENTS` or `LINUX_EVENTS` line. No floating point
/// intermediates: timestamps are exact through the full 64-bit time base.
pub(crate) fn event_rows(list: &str) -> Option<Vec<[u64; 4]>> {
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

fn events(head: &str, rows: &[[u64; 4]]) -> String {
    let mut line = String::with_capacity(16 + rows.len() * 22);
    line.push_str(head);
    line.push_str(" [");
    for (i, [tick, channel, a, b]) in rows.iter().enumerate() {
        if i > 0 {
            line.push(',');
        }
        write!(line, "[{tick},{channel},{a},{b}]").unwrap();
    }
    line.push(']');
    line
}

fn mcu_seconds(ticks: u64) -> f64 {
    ticks as f64 / tick::PER_SECOND as f64
}

/// The line that says `report`, without its end.
pub(crate) fn line(report: &Report) -> String {
    match report {
        Report::Setup(line)
        | Report::Milestone(line)
        | Report::RobotMap(line)
        | Report::Notice(line) => line.clone(),
        Report::Console(text) => format!("UART0 {text}"),
        Report::McuConsole { text, .. } => format!("STM32 {text}"),
        Report::McuReset { source, ticks, count, .. } => {
            format!("MCU_RESET {source} t_mcu={:.6}s count={count}", mcu_seconds(*ticks))
        }
        Report::McuReadyAfterReset { ticks, inactive } => {
            format!("MCU_READY_AFTER_RESET t_mcu={:.6}s UART2_RX_inactive={inactive}", mcu_seconds(*ticks))
        }
        Report::Panel { pct, mcu_ticks } => {
            let [a, b, c, d] = pct.map(|v| v.map_or_else(|| "-".into(), |n| format!("{n:.1}")));
            format!("PANEL_HIGH_PCT PB10={a} PB3={b} PC7={c} PB11={d} tick={mcu_ticks}")
        }
        Report::Lamp { pct, mcu_ticks, .. } => format!("LED_PWM tim2_ch3_pct={pct:.1} tick={mcu_ticks}"),
        Report::McuEvents { rows, .. } => events("MCU_EVENTS", rows),
        Report::LinuxEvents(rows) => events("LINUX_EVENTS", rows),
        Report::Scanner { at, change } => match *change {
            Scanner::Data { on, rpm } => {
                let state = if on { "on" } else { "off" };
                format!("LDS_DATA {state} t={at:.3} rpm={rpm:.1}")
            }
            Scanner::MotorOn { drive } => format!("LDS_MOTOR on t={at:.3} drive={drive:.3}"),
            Scanner::MotorOff { rpm } => format!("LDS_MOTOR off t={at:.3} rpm={rpm:.1}"),
            Scanner::Speed { rpm, drive, sent, skipped } => {
                format!("LDS_SPEED t={at:.3} rpm={rpm:.2} drive={drive:.4} sent={sent} skipped={skipped}")
            }
        },
        Report::Scan(rays) => {
            let mut text = String::from("SCAN_RAYS [");
            for (i, ray) in rays.iter().enumerate() {
                if i != 0 {
                    text.push(',');
                }
                let _ = write!(
                    text,
                    "[{},{},{:.8},{:.8},{:.8},{:.8},{}]",
                    ray.tick, ray.bin, ray.origin[0], ray.origin[1], ray.end[0], ray.end[1], ray.distance
                );
            }
            text.push(']');
            text
        }
        Report::Sense { mcu_ticks, values, .. } => {
            let mut line = format!("SENSE at_ns={}", tick::ns(*mcu_ticks));
            for (name, value) in values {
                let _ = write!(line, " {name}={value}");
            }
            line
        }
        Report::Pose { pose: [x, y, yaw], rays } => format!("POSE x={x:.4} y={y:.4} yaw={yaw:.4} rays={rays}"),
        Report::Disturbance { record, at_ns } => format!("{record} at_ns={at_ns}"),
        // The field layout is the one that run checks hash.
        Report::CleanPressed { at, outcome: Ok(keys) } => {
            let last = keys.last.map_or("None".into(), |key| format!("'{key}'"));
            format!(
                "EXPLORE_BUTTON t_abs={at:.6} acked={} btn_field={{'anyPressed': {}, \
                 'keyCount': {}, 'lastKey': {last}}} btn_error=None",
                python_bool(keys.acknowledged),
                python_bool(keys.any_pressed),
                keys.count,
            )
        }
        Report::CleanPressed { at, outcome: Err(error) } => {
            format!("EXPLORE_BUTTON t_abs={at:.6} acked=False btn_field=None btn_error={error}")
        }
        Report::StartUnresolved => "START_UNRESOLVED".into(),
        Report::ServicesUp { at } => format!("EXPLORE_SERVICES_OK t_abs={at:.3}s"),
        Report::Progress(p) => format!(
            "CORE pc={:08X} virtual={:.3} wall={:.2} irq={} svc={} tx={} mcu={} tlv7={} \
             sync_gap_us={:.3} sync_peak_us={:.3} idle={:.3} busy={:.3} \
             ipc_quanta={} ipc_wait={:.3} ipc_worker={:.3} ipc_saturated={}",
            p.pc,
            p.ap_ticks as f64 / super::HZ as f64,
            p.wall_s,
            p.irq,
            p.svc,
            p.uart2_tx,
            p.mcu_rx,
            p.tlv7,
            p.sync_gap_us,
            p.sync_peak_us,
            p.idle_s,
            p.busy_s,
            p.quanta,
            p.wait_s,
            p.worker_s,
            p.saturated,
        ),
        Report::Maps(maps) => {
            let mut line = format!("MAP t={:.3}", maps.at);
            for file in &maps.files {
                let _ = match file.found {
                    Some((bytes, inode, hash)) => {
                        write!(line, " {}={bytes}@{inode}:{hash:016x}:{}", file.name, file.source)
                    }
                    None => write!(line, " {}=-:{}", file.name, file.source),
                };
            }
            let _ = write!(line, " busy={:.6} idle={:.6} host_us={}", maps.busy_s, maps.idle_s, maps.host_us);
            line
        }
        Report::KernelMessage(text) => format!("KLOG {text}"),
        Report::ScannerTotals { sent, skipped, rays } => format!("LIDAR_FINAL sent={sent} skipped={skipped} rays={rays}"),
        Report::ExploreOk => "R16_OK explore".into(),
        Report::ExploreUnresolved(error) => {
            let error = error.as_deref().map_or("None".into(), |e| format!("'{e}'"));
            format!("R16_UNRESOLVED explore btn_error={error}")
        }
        Report::CpuTotals { irq, svc, virtual_s, wall_s } => {
            format!("CPU IRQ={irq} SVC={svc} virtual={virtual_s:.3}s wall={wall_s:.3}s")
        }
        Report::LinkTotals(link) => format!(
            "UART2 AP_TX={} MCU_TX={} pending={} AP_pending={} prelink={} version_CRC={} \
             TLV7={} resets={} RX_inactive={}",
            link.ap_tx,
            link.mcu_tx,
            link.pending,
            link.ap_pending,
            link.prelink,
            link.version_crc,
            link.tlv7,
            link.resets,
            link.rx_inactive,
        ),
        Report::ClockTotals(clocks) => {
            let of = |ticks: Option<u64>| ticks.map_or("null".into(), |t| t.to_string());
            let mut line = format!(
                "CLOCK {{\"pace\": \"{}\", \"ap_epoch_ticks\": {}, \"mcu_epoch_ticks\": {}, \
                 \"mcu_committed_ticks\": {}, \"sync_gap_us\": {}, \"sync_peak_us\": {}, \
                 \"startup\": \"MCU runs {MCU_BOOT} ticks (nominally 2.5 s) before link; elapsed \
                 clocks start at the first AP link instant and actual MCU boot reply.\", \
                 \"maximum\": \"Peak absolute elapsed-clock gap sampled at AP commits and peer \
                 advances, including batching and WFI; prelink time excluded. Diagnostic only.\"",
                if clocks.realtime { "realtime" } else { "legacy" },
                of(clocks.epochs.map(|e| e.0)),
                of(clocks.epochs.map(|e| e.1)),
                of(clocks.epochs.map(|e| e.2)),
                clocks.sync_gap_us,
                clocks.sync_peak_us,
            );
            if clocks.realtime {
                let _ = write!(line, ", \"sleep_gap_peak_us\": {}", clocks.sleep_gap_peak_us);
            }
            line.push('}');
            line
        }
        Report::Worker(w) => {
            let per_quantum = |total: std::time::Duration| total.as_secs_f64() * 1e6 / w.quanta.max(1) as f64;
            format!(
                "IPC {} quanta={} host_wait={:.3}s worker={:.3}s wait_per_quantum_us={:.2} \
                 overhead_per_quantum_us={:.2} saturated={}",
                w.describe,
                w.quanta,
                w.wait.as_secs_f64(),
                w.worker.as_secs_f64(),
                per_quantum(w.wait),
                per_quantum(w.wait.saturating_sub(w.worker)),
                w.saturated,
            )
        }
        Report::Coupling { slices, with_ap_bytes, caught_up, ap_waited_s, mcu_host_s } => format!(
            "SYNC parallel slices={slices} with_ap_bytes={with_ap_bytes} caught_up={caught_up} \
             ap_waited={ap_waited_s:.3}s mcu_host={mcu_host_s:.3}s"
        ),
        Report::Paused(on) => format!("CONTROL_PAUSE {}", if *on { "on" } else { "off" }),
        Report::Tracing(on) => format!("CONTROL_TRACE {}", if *on { "on" } else { "off" }),
        Report::Key { key, acknowledged } => format!("CONTROL_KEY key={key} ack={acknowledged}"),
        Report::Uart0Queued { count, .. } => format!("CONTROL_UART0 queued={count}"),
        Report::Uart0Drained => "CONTROL_UART0 drained".into(),
        Report::RobotMapEvery(Some(seconds)) => format!("CONTROL_ROBOT_MAP every={seconds:.3}"),
        Report::RobotMapEvery(None) => "CONTROL_ROBOT_MAP off".into(),
        Report::FaultApplied { id, at_ns } => format!("CONTROL_FAULT id={id} at_ns={at_ns}"),
        Report::Deadline { ap_ticks } => format!("CONTROL_DEADLINE ticks={ap_ticks}"),
        Report::Inspected(Ok(inspected)) => format!("CONTROL_INSPECT ok {}", answer(inspected)),
        Report::Inspected(Err(why)) => format!("CONTROL_INSPECT error {why}"),
        Report::Refused { why, .. } => format!("CONTROL_ERROR {why}"),
    }
}

/// Write `report` as its line, in one write: the reader may be a callback into
/// another runtime.
pub(crate) fn write(out: &mut dyn std::io::Write, report: &Report) -> Result<(), String> {
    let mut text = line(report);
    text.push('\n');
    out.write_all(text.as_bytes()).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests;
