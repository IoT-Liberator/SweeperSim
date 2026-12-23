// SPDX-License-Identifier: Apache-2.0
//! Line protocol for the SwiftUI child process. The caller owns the clock.
//! Input: state | step N | drive MPS RAD_S | lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH] | lds-bumper PER_MS | bin in|out | button PER_MS | key A|B|C PER_MS | version | quit.
//! External mode: rx HEX | step-rx TICKS HEX (enqueue at the current tick, then step).
//! Optional USART1 bench terminal in either mode: service-rx HEX.
//! Experiment: step-rx-timed AP_TICKS AP_OFFSET HEX [AP_OFFSET HEX ...].
//! Offsets are relative to the step start, in 24 MHz AP ticks, inclusive of the end.
//! Output: one JSON line per request except quit.
//! "lds-bumper PER_MS" asserts PD0 (LDS bumper contact, active-low) for PER_MS virtual milliseconds.
//! "button PER_MS" presses KeyA (PD7, Start/Clean) for PER_MS virtual milliseconds.
//! "key A|B|C PER_MS" presses the named panel key for PER_MS virtual milliseconds.
//! Once stopped the board remains inspectable until EOF or quit.
use crate::robot::Robot;
use std::sync::Arc;
use crate::{Bench, Options};
use s50_stm32::peripherals::bosch;
use std::fmt::Write as _;
use std::io::{self, BufRead, Write};

pub(crate) fn quoted(value: &str, out: &mut String) {
    out.push('"');
    for c in value.chars() {
        match c {
            '"' | '\\' => {
                out.push('\\');
                out.push(c);
            }
            c if c.is_control() => write!(out, "\\u{:04x}", c as u32).unwrap(),
            _ => out.push(c),
        }
    }
    out.push('"');
}

fn snapshot(
    bench: &Bench,
    loaded: bool,
    error: Option<&str>,
    worker_snapshot: Option<&crate::physics::Snapshot>,
    out: &mut String,
) {
    let (regs, vtor, hclk, data) = if loaded {
        (
            bench.mcu.live_regs(),
            bench.mcu.periph_read(0xe000_ed08, 4),
            bench.mcu.rcc_clocks_hz()[1],
            bosch::stats(bench.mcu.sys()).data_bytes,
        )
    } else {
        (vec![0; 23], 0, 0, 0)
    };
    out.clear();
    write!(out, "{{\"ticks\":{},\"regs\":[", bench.ticks).unwrap();
    for (i, reg) in regs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "{reg}").unwrap();
    }
    // SR, BRR, CR1/2/3 for USART1 and USART2, then SR, CR1/2 for SPI2.
    out.push_str("],\"peripherals\":[");
    let mut first = true;
    for (port, offsets) in [
        (0x4001_3800, &[0, 8, 12, 16, 20][..]),
        (0x4000_4400, &[0, 8, 12, 16, 20][..]),
        (0x4000_3800, &[8, 0, 4][..]),
    ] {
        for &offset in offsets {
            if !first {
                out.push(',');
            }
            first = false;
            if let Some(value) = loaded.then(|| bench.mcu.periph_peek(port + offset)).flatten() {
                write!(out, "{value}").unwrap();
            } else {
                out.push_str("null");
            }
        }
    }
    // TIM2 CH3 LED PWM: non-consuming peek of CCR3 (0x3C) and ARR (0x2C).
    // TIM2 base = 0x4000_0000. Only valid when board is loaded; no pin attribution.
    let led_pwm_pct: Option<f64> = if loaded {
        let arr = bench.mcu.periph_peek(0x4000_002c).unwrap_or(0);
        let ccr3 = bench.mcu.periph_peek(0x4000_003c).unwrap_or(0);
        if arr > 0 {
            Some((f64::from(ccr3) / f64::from(arr + 1) * 100.0).clamp(0.0, 100.0))
        } else {
            None
        }
    } else {
        None
    };
    write!(out, "],\"vtor\":{vtor},\"hclk\":{hclk},\"ready\":{},\"version\":{},\"replies\":{},\"dataBytes\":{data},\"edges\":{},",
        bench.ready.is_some(), bench.version, bench.replies, bench.edges).unwrap();
    match led_pwm_pct {
        Some(pct) => write!(out, "\"ledPwmPct\":{pct:.1},").unwrap(),
        None => out.push_str("\"ledPwmPct\":null,"),
    }
    let panel = if loaded { crate::sensors::panel_leds::high_pct(&bench.mcu) } else { [None; 4] };
    out.push_str("\"panelHighPct\":[");
    for (i, pct) in panel.into_iter().enumerate() {
        if i > 0 { out.push(','); }
        match pct {
            Some(pct) => write!(out, "{pct:.1}").unwrap(),
            None => out.push_str("null"),
        }
    }
    write!(out, "],\"serviceInactiveRX\":{},\"events\":[", bench.service.inactive).unwrap();
    for (i, [tick, channel, a, b]) in bench.events.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "[{tick},{channel},{a},{b}]").unwrap();
    }
    out.push(']');
    if !bench.resets.is_empty() || bench.rx_inactive != 0 {
        write!(out, r#","inactiveRX":{},"resets":["#, bench.rx_inactive).unwrap();
        for (i, (tick, cause)) in bench.resets.iter().enumerate() {
            if i != 0 {
                out.push(',');
            }
            write!(out, r#"[{tick},"{cause}"]"#).unwrap();
        }
        out.push(']');
    }
    if let Some(m) = &bench.motion {
        m.describe(out);
        m.inputs.describe(&bench.robot.cliff, out);
        if let (Some(_), Some(snap)) = (&bench.lidar, worker_snapshot) {
            out.push_str(&snap.lidar_json);
            write!(out, ",\"contact\":{}", snap.contact).unwrap();
        }
    }
    out.push_str(",\"error\":");
    if let Some(message) = error {
        quoted(message, out);
    } else {
        out.push_str("null");
    }
    // ldsBumper: PD0 spring-suspended top-turret contact (active-low).
    // Compression and the timed command are independent sources.
    write!(
        out,
        ",\"ldsBumper\":{{\"pressed\":{},\"count\":{},\"releaseAt\":{}}}",
        bench.button.cap(),
        bench.button.count,
        bench.button.release_at.map_or_else(|| "null".to_string(), |t| t.to_string()),
    )
    .unwrap();
    // button: panel key summary (KeyA=PD7 Start, KeyB=PB4 Home, KeyC=PE14 Spot).
    // "button PER_MS" and "key A|B|C PER_MS" drive active-low momentary presses.
    write!(
        out,
        ",\"button\":{{\"anyPressed\":{},\"keyCount\":{},\"lastKey\":{}}}",
        bench.button.any_key_pressed(),
        bench.button.key_count,
        bench.button.last_key.map_or("null".to_string(), |n| format!("\"{}\"", n)),
    )
    .unwrap();
    out.push_str("}\n");
}

enum Command {
    State,
    Version,
    Rx(Vec<u8>),
    ServiceRx(Vec<u8>),
    Step(u64, Option<Vec<u8>>),
    TimedStep(TimedStep),
    Drive(f32, f32),
    Lidar(usize, usize, f64, [f64; 3], String, Option<[f64; 4]>, crate::scene::geometry_files::GroundSpec),
    /// A command refused with its own reason.
    Bad(String),
    /// lds-bumper PER_MS — assert the PD0 LDS bumper contact for PER_MS virtual milliseconds.
    LdsBumper(u64),
    Bin { removed: bool },
    /// button PER_MS — press KeyA (PD7, Start/Clean) for PER_MS virtual milliseconds.
    Button(u64),
    /// key A|B|C PER_MS — press named panel key for PER_MS virtual milliseconds.
    Key(usize, u64),
    Quit,
}

fn parse_hex(data: &str) -> Option<Vec<u8>> {
    if !data.is_ascii() || data.len() % 2 != 0 {
        return None;
    }
    (0..data.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&data[i..i + 2], 16).ok())
        .collect()
}

struct TimedStep {
    ticks: u64,
    groups: Vec<(u64, Vec<u8>)>,
}

impl TimedStep {
    fn parse<'a>(args: &mut impl Iterator<Item = &'a str>) -> Option<Self> {
        // Convert the entire request from 24 MHz AP time to 72 MHz MCU
        // time before touching the board. Never sort the source FIFO.
        let ticks = args.next()?.parse::<u64>().ok()?.checked_mul(3)?;
        let mut groups: Vec<(u64, Vec<u8>)> = Vec::new();
        while let Some(offset) = args.next() {
            let offset = offset.parse::<u64>().ok()?.checked_mul(3)?;
            let hex = args.next()?;
            if offset > ticks || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
                return None;
            }
            let bytes = parse_hex(hex)?;
            if let Some((previous, burst)) = groups.last_mut() {
                if offset < *previous {
                    return None;
                }
                if offset == *previous {
                    burst.extend(bytes);
                    continue;
                }
            }
            groups.push((offset, bytes));
        }
        (!groups.is_empty()).then_some(Self { ticks, groups })
    }

    fn run(
        self,
        bench: &mut Bench,
        end: u64,
        mut advance: impl FnMut(&mut Bench, u64) -> Result<(), String>,
    ) -> Result<(), String> {
        let start = bench.ticks;
        for (offset, bytes) in self.groups {
            // The checked step end bounds every offset. Only release bytes
            // once the MCU has reached their source slice. Bench owns serial
            // spacing and any outstanding RX deadline from earlier input.
            let at = start + offset;
            while bench.ticks < at {
                advance(bench, at)?;
            }
            bench.enqueue(bench.ticks, bytes);
        }
        while bench.ticks < end {
            advance(bench, end)?;
        }
        Ok(())
    }
}

fn parse(line: &str) -> Option<Command> {
    // A scene's geometry words follow everything else (see `ground`).
    let (line, ground) = match line.split_ascii_whitespace().next() {
        Some("lidar") => match crate::scene::geometry_files::GroundSpec::split(line) {
            Ok(split) => split,
            Err(e) => return Some(Command::Bad(e)),
        },
        _ => (line, Default::default()),
    };
    let mut args = line.split_ascii_whitespace();
    let command = match args.next()? {
        "state" => Command::State,
        "version" => Command::Version,
        "rx" => Command::Rx(parse_hex(args.next()?)?),
        "service-rx" => Command::ServiceRx(parse_hex(args.next()?)?),
        "step" => Command::Step(args.next()?.parse().ok()?, None),
        "step-rx" => Command::Step(args.next()?.parse().ok()?, Some(parse_hex(args.next()?)?)),
        "step-rx-timed" => Command::TimedStep(TimedStep::parse(&mut args)?),
        "lidar" => Command::Lidar(
            args.next()?.parse().ok()?,
            args.next()?.parse().ok()?,
            args.next()?.parse().ok()?,
            [
                args.next()?.parse().ok()?,
                args.next()?.parse().ok()?,
                args.next()?.parse().ok()?,
            ],
            args.next()?.into(),
            if let Some(first) = args.next() {
                let edge: [f64; 4] = [
                    first.parse().ok()?,
                    args.next()?.parse().ok()?,
                    args.next()?.parse().ok()?,
                    args.next()?.parse().ok()?,
                ];
                if !edge.iter().all(|n| n.is_finite()) {
                    return None;
                }
                Some(edge)
            } else {
                None
            },
            ground,
        ),
        "drive" => {
            let v: f32 = args.next()?.parse().ok()?;
            let w: f32 = args.next()?.parse().ok()?;
            if !v.is_finite() || !w.is_finite() {
                return None;
            }
            Command::Drive(v, w)
        }
        "bin" => Command::Bin { removed: match args.next()? {
            "in" => false,
            "out" => true,
            _ => return None,
        }},
        "lds-bumper" => Command::LdsBumper(args.next()?.parse().ok()?),
        "button" => Command::Button(args.next()?.parse().ok()?),
        "key" => {
            let name = args.next()?;
            let idx = match name {
                "A" | "a" => 0,
                "B" | "b" => 1,
                "C" | "c" => 2,
                _ => return None,
            };
            Command::Key(idx, args.next()?.parse().ok()?)
        }
        "quit" => Command::Quit,
        _ => return None,
    };
    args.next().is_none().then_some(command)
}

pub(crate) fn serve(opts: &Options, robot: Arc<Robot>) -> io::Result<()> {
    // Bench::load may read a firmware frame from stdin before the first command.
    let commands = std::iter::once_with(|| io::stdin().lock().lines()).flatten();
    serve_stream(opts, robot, None, commands, &mut io::stdout().lock())
}

pub(crate) fn serve_stream(
    opts: &Options,
    robot: Arc<Robot>,
    firmware: Option<&[u8]>,
    commands: impl Iterator<Item = io::Result<String>>,
    out: &mut dyn Write,
) -> io::Result<()> {
    let boot = match firmware {
        Some(data) => Bench::boot(opts, data, robot.clone()),
        None => Bench::load(opts, robot.clone()),
    };
    let (mut bench, mut halted) = match boot {
        Ok(bench) => (bench, None),
        Err(e) => (Bench::for_robot(robot), Some(e)),
    };
    bench.standalone_bench = true;
    let loaded = halted.is_none();
    if opts.external && loaded {
        bench.drive(0.0, 0.0);
    }
    let mut response = String::new();
    for line in commands {
        let cmd = parse(&line?);
        if matches!(cmd, Some(Command::Quit)) {
            break;
        }
        bench.events.clear();
        bench.resets.clear();
        if let (Some(_), Some(phy)) = (&bench.lidar, &bench.physics) {
            phy.send(crate::physics::Request::LidarClearDelta);
        }
        if let Some(m) = &mut bench.motion {
            m.reports.clear();
            m.inputs.changes.clear();
        }
        let mut command_error = None;
        if halted.is_none() {
            match cmd {
                Some(Command::State) => {}
                Some(Command::Drive(v, w)) if !opts.external => bench.drive(v, w),
                Some(Command::Rx(bytes)) if opts.external => bench.enqueue(bench.ticks,bytes),
                Some(Command::ServiceRx(bytes)) => {
                    command_error = bench.service.enqueue(&bench.mcu, bench.ticks, bytes).err();
                }
                Some(Command::Lidar(w,h,cell,at,grid,edge,ground)) => {
                    // The scene's placement is where the chassis stands now,
                    // also when the user has already driven on the empty plane.
                    if let Err(e) = bench.attach_scene((w, h, cell), &grid, at, edge, &ground) {
                        command_error = Some(e);
                    }
                }
                Some(Command::Bad(e)) => command_error = Some(e),
                Some(Command::Bin { removed }) => {
                    if bench.robot.switches.is_some() {
                        bench.set_bin_removed(removed);
                    } else {
                        command_error = Some("robot has no bin switch".into());
                    }
                }
                Some(Command::LdsBumper(ms)) => bench.button.press(&bench.mcu, bench.ticks, ms),
                Some(Command::Button(ms)) => bench.button.press_key(&bench.mcu, 0, bench.ticks, ms),
                Some(Command::Key(idx, ms)) => bench.button.press_key(&bench.mcu, idx, bench.ticks, ms),
                Some(Command::Version) if !opts.external => bench.queue_version(bench.ticks),
                Some(Command::TimedStep(step)) if opts.external => {
                    if let Some(end) = bench.ticks.checked_add(step.ticks) {
                        // All releases share one event and lidar delta epoch.
                        if let Err(e) = step.run(&mut bench, end, |bench, until| {
                            bench.advance_batch(opts, until).map(|_| ())
                        }) {
                            halted = Some(e);
                        }
                    } else {
                        command_error = Some("tick count overflow".into());
                    }
                }
                Some(Command::Step(n, rx)) if rx.is_none() || opts.external => {
                    if let Some(end) = bench.ticks.checked_add(n) {
                        // Keep enqueue and advance in one event and lidar delta epoch.
                        if let Some(bytes) = rx {
                            bench.enqueue(bench.ticks, bytes);
                        }
                        while bench.ticks < end {
                            if let Err(e) = bench.advance_batch(opts, end) {
                                halted = Some(e);
                                break;
                            }
                        }
                    } else {
                        command_error = Some("tick count overflow".into());
                    }
                }
                _ => {
                    command_error = Some("expected state, step N, drive MPS RAD_S, lidar W H CELL X Y YAW GRID, lds-bumper PER_MS, bin in|out, button PER_MS, key A|B|C PER_MS, service-rx HEX, version or quit".into())
                }
            }
        }
        // A sweep is independent of CPU initialization. Flush through the
        // inclusive client deadline without introducing MCU IRQs or extra
        // board-step boundaries. The robot is reported as it is at this
        // tick, inside the physics span that is under way.
        let worker_snapshot = match (&mut bench.motion, &bench.physics) {
            (Some(m), Some(phy)) => {
                match phy.send(crate::physics::Request::LidarFlushSnapshot(bench.ticks)) {
                    crate::physics::Reply::Snapshot(snap) => {
                        m.observe(&snap);
                        Some(snap)
                    }
                    _ => unreachable!(),
                }
            }
            _ => None,
        };
        snapshot(
            &bench,
            loaded,
            halted.as_deref().or(command_error.as_deref()),
            worker_snapshot.as_ref(),
            &mut response,
        );
        out.write_all(response.as_bytes())?;
        out.flush()?;
    }
    Ok(())
}

#[cfg(test)]
mod tests;
