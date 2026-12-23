// SPDX-License-Identifier: Apache-2.0
//! Line protocol for the SwiftUI child process. The caller owns the clock.
//! Input: state | step N | drive MPS RAD_S | lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH] | lds-bumper MS | bin in|out | button MS | key A|B|C MS | version | quit.
//! External mode: rx HEX | step-rx TICKS HEX (enqueue at the current tick, then step).
//! Optional USART1 bench terminal in either mode: service-rx HEX.
//! Experiment: step-rx-timed AP_TICKS AP_OFFSET HEX [AP_OFFSET HEX ...].
//! Offsets are relative to the step start, in 24 MHz AP ticks, inclusive of the end.
//! Output: one JSON line per request except quit.
//! "lds-bumper MS" asserts PD0 (LDS bumper contact, active-low) for MS virtual milliseconds.
//! "button MS" presses KeyA (PD7, Start/Clean) for MS virtual milliseconds.
//! "key A|B|C MS" presses the named panel key for MS virtual milliseconds.
//! Once stopped the board remains inspectable until EOF or quit.
use super::{bosch, Bench, Options};
use std::fmt::Write as _;
use std::io::{self, BufRead, Write};

pub(super) fn quoted(value: &str, out: &mut String) {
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
    worker_snapshot: Option<&super::physics::Snapshot>,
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
    let panel = if loaded { crate::panel::high_pct(&bench.mcu) } else { [None; 4] };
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
        m.inputs.describe(out);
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
    // "button MS" and "key A|B|C MS" drive active-low momentary presses.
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
    Lidar(usize, usize, f64, [f64; 3], String, Option<[f64; 4]>, crate::ground::GroundSpec),
    /// A command refused with its own reason.
    Bad(String),
    /// lds-bumper MS — assert the PD0 LDS bumper contact for MS virtual milliseconds.
    LdsBumper(u64),
    Bin { removed: bool },
    /// button MS — press KeyA (PD7, Start/Clean) for MS virtual milliseconds.
    Button(u64),
    /// key A|B|C MS — press named panel key for MS virtual milliseconds.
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
        Some("lidar") => match crate::ground::GroundSpec::split(line) {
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

pub(super) fn serve(opts: &Options) -> io::Result<()> {
    // Bench::load may read a firmware frame from stdin before the first command.
    let commands = std::iter::once_with(|| io::stdin().lock().lines()).flatten();
    serve_stream(opts, None, commands, &mut io::stdout().lock())
}

pub(super) fn serve_stream(
    opts: &Options,
    firmware: Option<&[u8]>,
    commands: impl Iterator<Item = io::Result<String>>,
    out: &mut dyn Write,
) -> io::Result<()> {
    let boot = match firmware {
        Some(data) => Bench::boot(opts, data),
        None => Bench::load(opts),
    };
    let (mut bench, mut halted) = match boot {
        Ok(bench) => (bench, None),
        Err(e) => (Bench::default(), Some(e)),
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
            phy.send(super::physics::Request::LidarClearDelta);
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
                    if crate::robot::active().switches.is_some() {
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
                    command_error = Some("expected state, step N, drive MPS RAD_S, lidar W H CELL X Y YAW GRID, lds-bumper MS, bin in|out, button MS, key A|B|C MS, service-rx HEX, version or quit".into())
                }
            }
        }
        // A sweep is independent of CPU initialization. Flush through the
        // inclusive client deadline without introducing MCU IRQs or extra
        // board-step boundaries. The robot is reported as it is at this
        // tick, inside the physics span that is under way.
        let worker_snapshot = match (&mut bench.motion, &bench.physics) {
            (Some(m), Some(phy)) => {
                match phy.send(super::physics::Request::LidarFlushSnapshot(bench.ticks)) {
                    super::physics::Reply::Snapshot(snap) => {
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
mod tests {
    use super::*;

    #[test]
    fn service_input_is_an_explicit_separate_bench_command() {
        assert!(parse("service-rx 12AB").is_some());
        for bad in ["service-rx", "service-rx 1", "service-rx XY", "service-rx 00 01"] {
            assert!(parse(bad).is_none());
        }
    }

    #[test]
    fn panel_loader_blink_is_independent_of_the_raw_compare_observer() {
        let mut b = Bench::default();
        b.mcu.init();
        b.mcu.rustcpu_init(0x2001_0000, crate::FLASH, crate::FLASH_SIZE, 64 * 1024);
        let m = &b.mcu;
        m.periph_write(0x4002_1018, 4, 9);
        m.periph_write(0x4002_101c, 4, 1);
        m.periph_write(0x4001_0c04, 4, 0x4444_4344);
        m.periph_write(0x4000_002c, 4, 99);
        m.periph_write(0x4000_003c, 4, 75);
        let mut line = String::new();
        for state in [0,1,0] {
            m.periph_write(0x4001_0c0c, 4, state << 10);
            snapshot(&b, true, None, None, &mut line);
            assert!(line.contains(r#""ledPwmPct":75.0"#));
            assert!(line.contains(&format!(r#""panelHighPct":[{}.0,null,null,null]"#, state * 100)));
        }
    }

    #[test]
    fn bin_state_is_explicit_and_persistent() {
        let mut b = Bench::default();
        b.mcu.init();
        b.button.restore(&b.mcu);
        assert!(!b.mcu.gpio_read_input(2, 13));
        for (command, expected) in [("bin out", true), ("bin out", true), ("bin in", false)] {
            let Some(Command::Bin { removed }) = parse(command) else { panic!("bin command") };
            b.set_bin_removed(removed);
            assert_eq!(b.mcu.gpio_read_input(2, 13), expected);
        }
        for bad in ["bin", "bin near", "bin in out"] { assert!(parse(bad).is_none()); }
    }

    #[test]
    fn step_rx_preserves_byte_order_and_enqueue_time() {
        let Some(Command::Step(n, Some(bytes))) = parse("step-rx 36000 00aBff") else {
            panic!("expected step-rx");
        };
        assert_eq!(n, 36000);
        let mut bench = Bench::default();
        bench.ticks = 123;
        bench.enqueue(bench.ticks, bytes);
        assert_eq!(bench.next_rx, Some(123));
        assert_eq!(bench.ticks, 123);
        assert_eq!(bench.rx.iter().copied().collect::<Vec<_>>(), [0, 0xab, 0xff]);
        // Legacy rx discards its reply; RX events currently arise only in inject.
        assert!(bench.events.is_empty());
        assert!(parse("step-rx 1 abc").is_none());
        assert!(parse("step-rx 1 zz").is_none());
        assert!(parse("step-rx 1 00 extra").is_none());
        assert!(parse("step-rx 1").is_none());
    }

    #[test]
    fn timed_rx_validates_the_whole_fifo_before_release() {
        for line in [
            "step-rx-timed 10",
            "step-rx-timed 10 0 01 5",
            "step-rx-timed 10 0 01 5 abc",
            "step-rx-timed 10 0 01 5 zz",
            "step-rx-timed 10 0 01 5 +a",
            "step-rx-timed 10 5 01 5 02 4 03",
            "step-rx-timed 10 5 01 5 02 11 03",
            "step-rx-timed 10 0 01 18446744073709551615 02",
            "step-rx-timed 18446744073709551615 0 01",
        ] {
            assert!(parse(line).is_none(), "{line}");
        }
    }

    #[test]
    fn timed_rx_releases_at_mapped_ap_ticks_in_fifo_order() {
        let Some(Command::TimedStep(step)) =
            parse("step-rx-timed 48000 12000 00ab 12000 ff 36000 12 48000 34")
        else {
            panic!("expected timed step");
        };
        assert_eq!(step.ticks, 144000);
        assert_eq!(step.groups.len(), 3);
        let mut bench = Bench::default();
        bench.ticks = 123;
        let end = bench.ticks + step.ticks;
        let mut boundaries = Vec::new();
        // Observe the real enqueue path without running firmware. Leave RX
        // undrained so later releases must retain the first serial deadline.
        step.run(&mut bench, end, |bench, until| {
            boundaries.push((bench.ticks, until, bench.next_rx, bench.rx.len()));
            bench.ticks = until;
            Ok(())
        })
        .unwrap();
        assert_eq!(
            boundaries,
            [
                (123, 36123, None, 0),
                (36123, 108123, Some(36123), 3),
                (108123, 144123, Some(36123), 4),
            ]
        );
        assert_eq!(bench.ticks, end);
        assert_eq!(bench.next_rx, Some(36123));
        assert_eq!(
            bench.rx.iter().copied().collect::<Vec<_>>(),
            [0, 0xab, 0xff, 0x12, 0x34]
        );
    }

    #[test]
    fn timed_rx_preserves_prior_backlog_and_scheduled_spacing() {
        let Some(Command::TimedStep(step)) =
            parse("step-rx-timed 20 0 a0 0 a1a2 10 b0 10 b1 20 c0")
        else {
            panic!("expected timed step");
        };
        let mut bench = Bench::default();
        bench.ticks = 100;
        bench.enqueue(100, vec![0x01, 0x02]);
        // A prior serial transfer has already reserved the next RX slot.
        bench.next_rx = Some(500);
        let end = bench.ticks + step.ticks;
        step.run(&mut bench, end, |bench, until| {
            assert_eq!(bench.next_rx, Some(500));
            assert_eq!(bench.rx.len(), if until == 130 { 5 } else { 7 });
            bench.ticks = until;
            Ok(())
        })
        .unwrap();
        assert_eq!(bench.ticks, 160);
        assert_eq!(bench.next_rx, Some(500));
        assert_eq!(
            bench.rx.iter().copied().collect::<Vec<_>>(),
            [0x01, 0x02, 0xa0, 0xa1, 0xa2, 0xb0, 0xb1, 0xc0]
        );
    }

    #[test]
    fn a_scene_command_carries_its_geometry_words() {
        let Some(Command::Lidar(w, h, cell, at, grid, edge, ground)) = parse("lidar 2 1 0.5 0.25 0.25 1.5 .. 0 1 2 1 mesh=/a%20b/c.mesh")
        else {
            panic!("expected lidar");
        };
        assert_eq!((w, h, cell, at, grid.as_str(), edge), (2, 1, 0.5, [0.25, 0.25, 1.5], "..", Some([0.0, 1.0, 2.0, 1.0])));
        assert_eq!(ground.mesh.unwrap(), std::path::Path::new("/a b/c.mesh"));
        let Some(Command::Lidar(.., ground)) = parse("lidar 1 1 1 0 0 0 .") else { panic!("expected lidar") };
        assert!(ground.is_empty());
        let Some(Command::Bad(reason)) = parse("lidar 1 1 1 0 0 0 . mesh=a mesh=b") else { panic!("expected a refusal") };
        assert!(reason.contains("twice"), "{reason}");
        // Words with = in other commands are not geometry.
        assert!(parse("drive 0.1 mesh=a").is_none());
    }
}
