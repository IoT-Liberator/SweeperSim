// SPDX-License-Identifier: Apache-2.0
//! The line protocol of the MCU alone: the apps' C function and `sweepersim-bench --live`
//! drive its session with it. The caller owns the clock.
//! Input: state | step N | drive MPS RAD_S | lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH] | lds-bumper PER_MS | bin in|out | button PER_MS | key A|B|C PER_MS | version | quit.
//! External mode: rx HEX | step-rx TICKS HEX (enqueue at the current tick, then step).
//! Optional USART1 bench terminal in either mode: service-rx HEX.
//! Experiment: step-rx-timed AP_TICKS AP_OFFSET HEX [AP_OFFSET HEX ...].
//! Offsets are relative to the step start, in 24 MHz AP ticks, inclusive of the end.
//! Output: one JSON line per request except quit.
//! "lds-bumper PER_MS" closes the LDS bumper contact for PER_MS virtual milliseconds.
//! "button PER_MS" presses KeyA (Start/Clean) for PER_MS virtual milliseconds.
//! "key A|B|C PER_MS" presses the named panel key for PER_MS virtual milliseconds.
//! Once stopped the board remains inspectable until EOF or quit.
use crate::{
    host::{drive, Command as Loop, Commands, Manner},
    library_runner::engine::SceneSpec,
    processor::stm32f103::serial_base,
    robot::Robot,
    robot_classes::{
        roborock_s50::{Bench, Desk, Options, CLASS},
        ClassOptions, Processors, Setup,
    },
    session::{ImageArtifacts, Pace, SceneConfig, SceneState, SlotImage, StartPose, VirtualTime},
    tick, McuHalf,
};
use crate::session::RunUntil;
use std::{
    collections::VecDeque,
    fmt::Write as _,
    io::{self, Write},
    path::PathBuf,
    sync::{mpsc::TryRecvError, Arc},
};

/// The reply to a line that means nothing here.
pub(crate) const EXPECTED: &str = "expected state, step N, drive MPS RAD_S, lidar W H CELL X Y YAW GRID, lds-bumper PER_MS, bin in|out, button PER_MS, key A|B|C PER_MS, service-rx HEX, version or quit";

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

/// SR, BRR and CR1 to CR3 of the service console's and the link's serial
/// ports, then SR, CR1 and CR2 of the IMU's SPI: each by name, with its value
/// while the chip is loaded and can be read without changing it.
pub(crate) fn peripheral_words(bench: &McuHalf, loaded: bool) -> Vec<(String, Option<u32>)> {
    const SERIAL: [(&str, u32); 5] = [("sr", 0), ("brr", 8), ("cr1", 12), ("cr2", 16), ("cr3", 20)];
    const SPI: [(&str, u32); 3] = [("sr", 8), ("cr1", 0), ("cr2", 4)];
    let port = |number| (format!("usart{number}"), serial_base(number), &SERIAL[..]);
    [port(bench.pinout.service_console.number), port(bench.pinout.application_link.number), ("spi2".into(), 0x4000_3800, &SPI[..])]
        .into_iter()
        .flat_map(|(name, base, registers)| {
            registers.iter().map(move |&(register, offset)| {
                let value = loaded.then(|| bench.chip.mcu.periph_peek(base + offset)).flatten();
                (format!("{name}.{register}"), value)
            })
        })
        .collect()
}

pub(crate) fn snapshot(
    bench: &McuHalf,
    loaded: bool,
    error: Option<&str>,
    worker_snapshot: Option<&crate::physics::Snapshot>,
    out: &mut String,
) {
    let (regs, vtor, hclk, data) = if loaded {
        (
            bench.chip.mcu.live_regs(),
            bench.chip.mcu.periph_read(0xe000_ed08, 4),
            bench.chip.mcu.rcc_clocks_hz()[1],
            bench.imu_data_bytes(),
        )
    } else {
        (vec![0; 23], 0, 0, 0)
    };
    let edges = bench.imu_edges();
    out.clear();
    write!(out, "{{\"ticks\":{},\"regs\":[", bench.ticks).unwrap();
    for (i, reg) in regs.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        write!(out, "{reg}").unwrap();
    }
    out.push_str("],\"peripherals\":[");
    for (i, (_, value)) in peripheral_words(bench, loaded).into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        match value {
            Some(value) => write!(out, "{value}").unwrap(),
            None => out.push_str("null"),
        }
    }
    // The first lamp's compare value. Only valid when the board is loaded.
    let led_pwm_pct = loaded.then(|| crate::s50_wiring::lamps::first_compare_pct(&bench.chip, &bench.pinout)).flatten();
    write!(out, "],\"vtor\":{vtor},\"hclk\":{hclk},\"ready\":{},\"version\":{},\"replies\":{},\"dataBytes\":{data},\"edges\":{},",
        bench.ready.is_some(), bench.version, bench.replies, edges).unwrap();
    match led_pwm_pct {
        Some(pct) => write!(out, "\"ledPwmPct\":{pct:.1},").unwrap(),
        None => out.push_str("\"ledPwmPct\":null,"),
    }
    let panel = if loaded { crate::s50_wiring::lamps::high_pct(&bench.chip, &bench.pinout) } else { [None; 4] };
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
        m.describe(&bench.world, out);
        m.inputs.describe(&bench.robot.cliff, out);
        if let (true, Some(snap)) = (bench.world.has_room(), worker_snapshot) {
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
    // ldsBumper: the spring-suspended top-turret contact.
    // Compression and the timed command are independent sources.
    write!(
        out,
        ",\"ldsBumper\":{{\"pressed\":{},\"count\":{},\"releaseAt\":{}}}",
        bench.world.switches.cap(),
        bench.world.switches.count,
        bench.world.switches.release_at.map_or_else(|| "null".to_string(), |t| t.to_string()),
    )
    .unwrap();
    // button: panel key summary (KeyA Start, KeyB Home, KeyC Spot).
    // "button PER_MS" and "key A|B|C PER_MS" drive momentary presses.
    write!(
        out,
        ",\"button\":{{\"anyPressed\":{},\"keyCount\":{},\"lastKey\":{}}}",
        bench.world.switches.any_key_pressed(),
        bench.world.switches.key_count,
        bench.world.switches.last_key.map_or("null".to_string(), |n| format!("\"{}\"", n)),
    )
    .unwrap();
    out.push_str("}\n");
}

pub(crate) enum Command {
    State,
    Version,
    Rx(Vec<u8>),
    ServiceRx(Vec<u8>),
    Step(u64, Option<Vec<u8>>),
    TimedStep(TimedStep),
    Drive(f32, f32),
    Lidar(usize, usize, f64, [f64; 3], String, Option<[f64; 4]>, crate::scene::geometry_files::GroundSpec),
    /// A command refused with its own reason.
    Refused(String),
    /// lds-bumper PER_MS — close the LDS bumper contact for PER_MS virtual milliseconds.
    LdsBumper(u64),
    Bin { removed: bool },
    /// button PER_MS — press KeyA (Start/Clean) for PER_MS virtual milliseconds.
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

pub(crate) struct TimedStep {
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

    /// Each group of bytes with its tick, for a run that starts at `start`.
    pub(crate) fn releases(self, start: u64) -> VecDeque<(u64, Vec<u8>)> {
        self.groups.into_iter().map(|(offset, bytes)| (start + offset, bytes)).collect()
    }
}

fn parse(line: &str) -> Option<Command> {
    // A scene's geometry words follow everything else (see `ground`).
    let (line, ground) = match line.split_ascii_whitespace().next() {
        Some("lidar") => match crate::scene::geometry_files::GroundSpec::split(line) {
            Ok(split) => split,
            Err(e) => return Some(Command::Refused(e)),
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

/// How the lines' chip is run.
pub(crate) struct Chip {
    /// A raw flash image; `-` reads it from standard input, behind its length.
    pub image: PathBuf,
    pub ram_kib: u32,
    pub external: bool,
    pub trace: bool,
}

/// Lines as the commands of a session's loop. A line runs the chip for as long
/// as it says, none for a line that only asks or changes something.
struct Reader<I> {
    lines: I,
    desk: Desk,
}

impl<I: Iterator<Item = io::Result<String>>> Commands for Reader<I> {
    /// A line is read when the run stands still.
    fn try_next(&mut self, _now: VirtualTime) -> Result<Loop, TryRecvError> {
        Err(TryRecvError::Empty)
    }

    fn wait(&mut self, now: VirtualTime) -> Option<Loop> {
        if self.desk.failed().is_some() {
            return Some(Loop::Stop);
        }
        let line = match self.lines.next()? {
            Ok(line) => line,
            Err(error) => {
                self.desk.fail(error.to_string());
                return None;
            }
        };
        let mut command = parse(&line).unwrap_or_else(|| Command::Refused(EXPECTED.into()));
        let ticks = match &command {
            Command::Quit => return Some(Loop::Stop),
            Command::Step(ticks, _) => *ticks,
            Command::TimedStep(step) => step.ticks,
            _ => 0,
        };
        let now = tick::from_ns(now.0);
        // Past this, the session's nanoseconds no longer name the tick.
        let end = match now.checked_add(ticks).filter(|&end| end <= tick::from_ns(u64::MAX / 2)) {
            Some(end) => end,
            None => {
                command = Command::Refused("tick count overflow".into());
                now
            }
        };
        self.desk.leave(command);
        Some(Loop::Run(RunUntil { deadline: Some(VirtualTime(tick::ns(end))), ..RunUntil::default() }))
    }
}

/// Run the MCU of `robot` alone as `lines` say, replying to `out`, until `quit`.
pub(crate) fn run(
    chip: Chip,
    robot: Arc<Robot>,
    lines: impl Iterator<Item = io::Result<String>>,
    out: impl Write + Send + 'static,
) -> Result<(), String> {
    let desk = Desk::default();
    let [_, slot] = crate::host::board_slots(&robot);
    let images = [(slot, SlotImage::Custom { artifacts: ImageArtifacts::Raw(chip.image) })].into();
    let config = SceneConfig { asset: Default::default(), start: StartPose::Dock };
    let bench = Bench {
        ram_kib: chip.ram_kib,
        external: chip.external,
        trace: chip.trace,
        desk: Some(desk.clone()),
    };
    let setup = Setup {
        processors: Processors::Images { robot, images, seed: 0 },
        // The lines bring their own.
        scene: SceneSpec::parse("lidar 1 1 1 0 0 0 .")?,
        end: None,
        sample_ms: 200,
        scene_state: Arc::new(SceneState { revision: 0, config, objects: Vec::new() }),
        readouts: crate::observe::readouts::open_application(true),
        battery_soc: None,
        trace: false,
        observer: Some(Box::new(out)),
        telemetry: None,
        pace: Pace::Maximum,
        scheduled: Vec::new(),
        options: ClassOptions::RoborockS50(Options { bench: Some(bench), ..Default::default() }),
    };
    let manner = Manner { backend: "emulated", self_paced: false, live_inputs: false };
    drive(setup, &CLASS, manner, Reader { lines, desk: desk.clone() })?;
    desk.failed().map_or(Ok(()), Err)
}

#[cfg(test)]
mod tests;
