// SPDX-License-Identifier: Apache-2.0
//! Native AP peer. The caller owns virtual time; the MCU worker owns all
//! board state and its existing, separately joined physics worker.

use crate::physics::{Reply, Request};
use crate::{lidar::Table, Bench, Options};
use sim_ipc_proto::{ring, Event};
use std::path::Path;
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::{self, JoinHandle};
use std::time::Instant;

pub use crate::lidar::Ray as RaySample;

#[derive(Debug, Default)]
pub struct Frame {
    pub ticks: u64,
    pub events: Vec<[u64; 4]>,
    pub resets: Vec<(u64, &'static str)>,
    /// Decoded TLV 7 reports since the MCU first booted.
    pub received: u64,
    /// Version replies (TLV 1, 64 bytes) since the MCU first booted.
    pub replies: u64,
    /// AP bytes that arrived while the MCU receiver was disabled.
    pub rx_inactive: u64,
    /// Axle pose in the same scene coordinates as the ray endpoints.
    pub pose: Option<[f64; 3]>,
    /// Height of the axle point above the floor, and chassis roll and
    /// pitch. The AP projects the scene magnetic field using this attitude.
    pub z_roll_pitch: Option<[f64; 3]>,
    pub rays: Vec<RaySample>,
    pub ready: bool,
    pub led_pwm_pct: Option<f64>,
    pub panel_pct: Option<[Option<f64>; 4]>,
    /// Panel keys: one currently held, presses so far, name of the last one.
    pub key_pressed: bool,
    pub key_count: u32,
    pub last_key: Option<&'static str>,
    /// The board view, when the run publishes it and it is due.
    pub sense: Option<Vec<(&'static str, &'static str, f64)>>,
    pub inspected: Option<Result<String, String>>,
    /// Host time the worker spent on the request. Diagnostic only: nothing
    /// the guest can observe may depend on it.
    pub host_ns: u64,
}

/// AP outputs headed to the board. Retain the IPC order, even when several
/// UART and GPIO writes share a timestamp in a single AP slice.
#[derive(Default)]
pub struct ApInputs {
    events: Vec<Event>,
    pub uart: usize,
    from_ap: u64,
}

impl ApInputs {
    pub fn push(&mut self, mut event: Event, phase: u64) {
        match (event.kind, event.port) {
            (ring::UART_TX, 2) => self.uart += 1,
            (ring::MCU_IDLE, 13) => {}
            _ => return,
        }
        // The parallel link transports writes one slice later. Keep the
        // offset of each AP timer read within that slice (48 AP ticks).
        event.tick += phase;
        self.events.push(event);
    }

    pub fn is_empty(&self) -> bool {
        self.events.is_empty()
    }

    pub fn has_edges(&self) -> bool {
        self.uart != self.events.len()
    }

    pub fn take(&mut self, from_ap: u64) -> Self {
        let mut batch = std::mem::take(self);
        batch.from_ap = from_ap;
        batch
    }

    fn advance(self, bench: &mut Bench, opts: &Options, ticks: u64) -> Result<(), String> {
        let end = bench.ticks.checked_add(ticks).ok_or("tick count overflow")?;
        if self.has_edges() {
            let start = bench.ticks;
            // Advancing to a GPIO deadline may drain the FIFO in the
            // middle of a character. The next byte still needs the wire.
            let mut free = bench.next_rx.unwrap_or(start) + bench.rx.len() as u64 * crate::CHAR_TICKS;
            for event in self.events {
                // Both clocks start at link-up. A pre-link latch is already
                // present then. A shortened slice can end at a panel press.
                let offset = event.tick.saturating_sub(self.from_ap) * 3;
                let at = start + offset.min(ticks);
                while bench.ticks < at {
                    bench.advance_batch(opts, at)?;
                }
                if event.kind == ring::MCU_IDLE {
                    bench.ap_idle = Some(event.value != 0);
                    bench.mcu.gpio_set_input(0, 12, event.value != 0);
                } else {
                    free = free.max(bench.ticks);
                    bench.enqueue(free, [event.value as u8]);
                    free += crate::CHAR_TICKS;
                }
            }
        } else if !self.is_empty() {
            // Keep the validated UART-only coupling: start of interval,
            // respecting any character deadline already on the wire.
            bench.enqueue(bench.ticks, self.events.into_iter().map(|e| e.value as u8));
        }
        while bench.ticks < end {
            bench.advance_batch(opts, end)?;
        }
        Ok(())
    }
}

enum Command {
    Step { ticks: u64, rx: ApInputs, table: Table },
    Button { index: usize, ms: u32 },
    Inspect(String),
}

enum Message {
    Board(Command),
    Compass(Event),
    Disturb(crate::disturb::Disturbance),
    Configure { battery_soc: Option<f64>, sense: bool },
}

pub struct Peer {
    tx: Option<SyncSender<Message>>,
    rx: Receiver<Result<Frame, String>>,
    join: Option<JoinHandle<()>>,
}

impl Peer {
    /// Boot and attach the scene without advancing the MCU clock. The AP
    /// explicitly supplies the initial 180,000,000-tick boot interval.
    pub fn open_processor(
        firmware: &Path, nodes: &crate::nodes::Selection, robot: crate::robot::BoardRobot,
        scene: &str, trace_duty: bool,
        recorder: Option<crate::telemetry::Recorder>,
    ) -> Result<Self, String> {
        let processor = nodes.mcu.clone();
        let custom_serial = nodes.custom_serial;
        let opts = Options {
            external: true,
            image: firmware.to_owned(),
            ram_kib: 64,
            end: 0,
            imu: true,
            trace: false,
            trace_duty,
            live: true,
        };
        let scene = scene.to_owned();
        // One request is outstanding at most. Room for it and for its reply
        // means neither side waits for the other to reach the channel: the
        // caller can start an interval and go on, and the worker can leave
        // a reply nobody has collected yet.
        let (tx, commands) = mpsc::sync_channel(1);
        let (replies, rx) = mpsc::sync_channel(1);
        let (startup, started) = mpsc::sync_channel(0);
        let join = thread::Builder::new()
            .name("s50-stm32".into())
            .spawn(move || {
                let mut bench = match initialize(&opts, processor.as_deref(), &scene, robot) {
                    Ok(bench) => bench,
                    Err(error) => {
                        let _ = startup.send(Err(error));
                        return;
                    }
                };
                bench.custom_serial = custom_serial;
                if let Some(record) = recorder {
                    bench.physics.as_ref().unwrap().send(crate::physics::Request::Record);
                    bench.recording = Some(record);
                }
                if startup.send(Ok(())).is_err() {
                    return;
                }
                drop(startup);
                let mut sense_at = None;
                while let Ok(message) = commands.recv() {
                    let command = match message {
                        Message::Disturb(d) => {
                            bench.disturb(d);
                            continue;
                        }
                        Message::Configure { battery_soc, sense } => {
                            if let Some(soc) = battery_soc {
                                bench.set_battery_soc(soc);
                            }
                            sense_at = sense.then_some(0);
                            continue;
                        }
                        Message::Board(command) => command,
                        Message::Compass(event) => {
                            if let Some(r) = &mut bench.recording {
                                r.qmc_read(bench.ticks, event);
                            }
                            continue;
                        }
                    };
                    let began = Instant::now();
                    let mut result = execute(&mut bench, &opts, command);
                    if let Ok(frame) = &mut result {
                        frame.host_ns = began.elapsed().as_nanos() as u64;
                        if sense_at.is_some_and(|at| bench.ticks >= at) {
                            sense_at = Some(bench.ticks.saturating_add(50 * crate::MS));
                            frame.sense = Some(bench.board_signals());
                        }
                    }
                    let halted = result.is_err();
                    if replies.send(result).is_err() || halted {
                        break;
                    }
                }
            })
            .map_err(|e| format!("failed to spawn s50-stm32: {e}"))?;
        // Establish ownership before waiting so initialization failures also join.
        let peer = Self {
            tx: Some(tx),
            rx,
            join: Some(join),
        };
        started
            .recv()
            .map_err(|_| "s50-stm32 stopped during initialization".to_string())??;
        Ok(peer)
    }

    pub(super) fn inspect(&mut self, query: String) -> Result<Frame, String> {
        self.request(Command::Inspect(query))
    }

    pub fn step(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<Frame, String> {
        self.request(Command::Step { ticks, rx, table })
    }

    pub fn button(&mut self, key: char, ms: u32) -> Result<Frame, String> {
        let index = match key.to_ascii_uppercase() {
            'A' => 0,
            'B' => 1,
            'C' => 2,
            _ => return Err("expected panel key A, B or C".into()),
        };
        self.request(Command::Button { index, ms })
    }

    /// Start an interval and return at once. The MCU runs it on its own
    /// thread; `finish` must collect the reply before the next request.
    pub fn begin(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<(), String> {
        self.send(Command::Step { ticks, rx, table })
    }

    /// Wait for the interval `begin` started.
    pub fn finish(&mut self) -> Result<Frame, String> {
        self.rx
            .recv()
            .map_err(|_| "s50-stm32 stopped before replying".to_string())?
    }

    /// A one-way record on the same ordered channel. It advances neither
    /// board, does not consume a frame reply and drains even on final stop.
    pub(super) fn compass(&mut self, event: Event) -> Result<(), String> {
        self.dispatch(Message::Compass(event))
    }

    /// One-way, on the same ordered channel as the board's intervals.
    pub(super) fn disturb(&mut self, d: crate::disturb::Disturbance) -> Result<(), String> {
        self.dispatch(Message::Disturb(d))
    }

    pub(super) fn configure(&mut self, battery_soc: Option<f64>, sense: bool) -> Result<(), String> {
        self.dispatch(Message::Configure { battery_soc, sense })
    }

    fn send(&mut self, command: Command) -> Result<(), String> {
        self.dispatch(Message::Board(command))
    }

    fn dispatch(&mut self, message: Message) -> Result<(), String> {
        self.tx
            .as_ref()
            .ok_or("s50-stm32 closed")?
            .send(message)
            .map_err(|_| "s50-stm32 stopped".to_string())
    }

    fn request(&mut self, command: Command) -> Result<Frame, String> {
        self.send(command)?;
        self.finish()
    }
}

impl Drop for Peer {
    fn drop(&mut self) {
        // Disconnecting wakes the idle worker. One still finishing an
        // interval leaves its reply in the channel and then sees the same.
        drop(self.tx.take());
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

pub(crate) struct Scene<'a> {
    pub width: usize,
    pub height: usize,
    pub cell: f64,
    pub at: [f64; 3],
    pub grid: &'a str,
    pub edge: Option<[f64; 4]>,
}

impl<'a> Scene<'a> {
    pub(crate) fn parse(line: &'a str) -> Option<Self> {
        let mut args = line.split_ascii_whitespace();
        if args.next()? != "lidar" {
            return None;
        }
        let width = args.next()?.parse().ok()?;
        let height = args.next()?.parse().ok()?;
        let cell = args.next()?.parse().ok()?;
        let at = [
            args.next()?.parse().ok()?,
            args.next()?.parse().ok()?,
            args.next()?.parse().ok()?,
        ];
        let grid = args.next()?;
        let edge = if let Some(first) = args.next() {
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
        };
        args.next().is_none().then_some(Self {
            width,
            height,
            cell,
            at,
            grid,
            edge,
        })
    }
}

fn initialize(opts: &Options, processor: Option<&Path>, line: &str, robot: crate::robot::BoardRobot) -> Result<Bench, String> {
    let (line, ground) = crate::ground::GroundSpec::split(line)?;
    let scene = Scene::parse(line).ok_or("expected lidar W H CELL X Y YAW GRID [X1 Y1 X2 Y2] [mesh=PATH] [surface=PATH]")?;
    let mut bench = if let Some(path) = processor {
        use crate::nodes::{Node, MCU, S50};
        let mut b = Bench::for_robot(robot);
        b.trace_duty = opts.trace_duty;
        // Trusted native code selected by this slot, no image or CPU.
        b.processor = Some(unsafe { Node::load(path, S50, MCU)? });
        b.start_mcu(opts, &[], 0, 0);
        b
    } else {
        let bytes = std::fs::read(&opts.image).map_err(|e| format!("{}: {e}", opts.image.display()))?;
        Bench::boot_for(opts, &bytes, robot)?
    };
    bench.drive(0.0, 0.0);
    bench.attach_scene((scene.width, scene.height, scene.cell), scene.grid, scene.at, scene.edge, &ground)?;
    // Match the initial live lidar snapshot, consuming no simulated time.
    let phy = bench.physics.as_ref().ok_or("missing physics worker")?;
    phy.send(Request::Observe(bench.ticks));
    Ok(bench)
}

/// Read the emulated microcontroller without changing it: `regs`, or
/// `mem ADDRESS BYTES` of flash, SRAM or the peripheral window.
fn inspect(bench: &Bench, query: &str) -> Result<String, String> {
    if bench.processor.is_some() {
        return Err("no processor is emulated in this slot".into());
    }
    let words: Vec<&str> = query.split_ascii_whitespace().collect();
    match words[..] {
        ["regs"] => {
            const NAMES: [&str; 20] = ["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
                "sp", "lr", "pc", "xpsr", "primask", "control", "ipsr"];
            let registers = bench.mcu.rustcpu_regs();
            Ok(NAMES.iter().zip(registers).map(|(n, v)| format!("{n}={v}")).collect::<Vec<_>>().join(","))
        }
        ["mem", address, bytes] => {
            let (Ok(address), Ok(bytes)) = (address.parse::<u32>(), bytes.parse::<u32>()) else {
                return Err("expected mem ADDRESS BYTES".into());
            };
            let end = u64::from(address) + u64::from(bytes);
            let inside = |low: u64, size: u64| u64::from(address) >= low && end <= low + size;
            let memory = inside(0x0800_0000, 256 << 10) || inside(0x2000_0000, 64 << 10);
            let registers = inside(0x4000_0000, 0x2_0000) || inside(0x4002_1000, 0x400);
            if bytes == 0 || bytes > 4096 || !(memory || registers) {
                return Err("readable: up to 4096 bytes of flash, SRAM or peripheral registers".into());
            }
            let values = if memory {
                bench.mcu.rustcpu_mem_read(address, bytes)
            } else {
                (address..address + bytes)
                    .map(|a| {
                        let word = bench.mcu.periph_peek(a & !3).ok_or_else(|| format!("no readable register at {a:#010x}"))?;
                        Ok((word >> (8 * (a & 3))) as u8)
                    })
                    .collect::<Result<Vec<u8>, String>>()?
            };
            Ok(values.iter().map(|b| format!("{b:02x}")).collect())
        }
        _ => Err("expected regs or mem ADDRESS BYTES".into()),
    }
}

fn execute(bench: &mut Bench, opts: &Options, command: Command) -> Result<Frame, String> {
    // A read changes nothing, not even the per-interval bookkeeping.
    if let Command::Inspect(query) = &command {
        return Ok(Frame { ticks: bench.ticks, inspected: Some(inspect(bench, query)), ..Frame::default() });
    }
    if let Some(motion) = &mut bench.motion {
        motion.reports.clear();
        motion.inputs.changes.clear();
    }
    match command {
        Command::Inspect(_) => {}
        Command::Step { ticks, rx, table } => {
            if bench.table != Some(table) {
                // The scanner follows the table from the start of this
                // interval; a change inside it counts from here.
                if let Some(phy) = bench.physics.as_ref() {
                    phy.send(Request::SetTable { at: bench.ticks, table });
                }
                bench.table = Some(table);
            }
            rx.advance(bench, opts, ticks)?;
        }
        Command::Button { index, ms } => {
            bench.button.press_key(&bench.mcu, index, bench.ticks, u64::from(ms));
        }
    }

    // Physics samples during motion. Flush the remainder at the inclusive
    // frame deadline without adding an MCU batch or recasting previous rays.
    let phy = bench.physics.as_ref().ok_or("missing physics worker")?;
    let Reply::Observation { pose, z_roll_pitch, rays } = phy.send(Request::Observe(bench.ticks)) else {
        return Err("unexpected physics observation reply".into());
    };
    let arr = bench.mcu.periph_peek(0x4000_002c).unwrap_or(0);
    let led_pwm_pct = (arr > 0).then(|| {
        let ccr3 = bench.mcu.periph_peek(0x4000_003c).unwrap_or(0);
        (f64::from(ccr3) / (f64::from(arr) + 1.0) * 100.0).clamp(0.0, 100.0)
    });
    // Sample at an existing batch boundary. This observer is independent
    // of TIM2 initialization, so GPIO use in the loader remains visible.
    let panel_pct = (bench.ticks >= bench.next_panel).then(|| {
        bench.next_panel = bench.ticks.saturating_add(100 * crate::MS);
        crate::panel::high_pct(&bench.mcu)
    });
    Ok(Frame {
        ticks: bench.ticks,
        events: std::mem::take(&mut bench.events),
        resets: std::mem::take(&mut bench.resets),
        received: bench.motion.as_ref().map_or(0, |m| m.received),
        replies: bench.replies,
        rx_inactive: bench.rx_inactive as u64,
        pose,
        z_roll_pitch,
        rays,
        ready: bench.ready.is_some(),
        led_pwm_pct,
        panel_pct,
        key_pressed: bench.button.any_key_pressed(),
        key_count: bench.button.key_count,
        last_key: bench.button.last_key,
        sense: None,
        inspected: None,
        host_ns: 0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_board() -> (Bench, Options) {
        let opts = Options {
            external: true,
            image: Default::default(),
            ram_kib: 64,
            end: 0,
            imu: false,
            trace: false,
            trace_duty: false,
            live: true,
        };
        // A hand-assembled Thumb loop that samples GPIOA_IDR into r1.
        let mut program = 0x2001_0000u32.to_le_bytes().to_vec();
        program.extend_from_slice(&(crate::FLASH + 9).to_le_bytes());
        for op in [0x4801u16, 0x6801, 0xe7fd, 0xbf00] { // ldr r0, =IDR; ldr r1, [r0]; b -6; nop
            program.extend_from_slice(&op.to_le_bytes());
        }
        program.extend_from_slice(&0x4001_0808u32.to_le_bytes());
        (Bench::boot(&opts, &program).unwrap(), opts)
    }

    #[test]
    fn pg13_same_tick_pulse_latches_exti_and_held_level_survives_reset() {
        let (mut bench, opts) = synthetic_board();
        const EXTI: u32 = 0x4001_0400;
        const LINE: u32 = 1 << 12;
        bench.mcu.periph_write(EXTI, 4, LINE);
        bench.mcu.periph_write(EXTI + 12, 4, LINE); // falling only
        let mut ap = ApInputs::default();
        for high in [true, false, true] {
            ap.push(Event::mcu_idle(400, high), 0);
        }
        assert!(ap.has_edges());
        assert_eq!(ap.uart, 0);
        ap.take(400).advance(&mut bench, &opts, 0).unwrap();
        assert_eq!(bench.ticks, 0);
        assert!(bench.mcu.gpio_read_input(0, 12));
        assert_ne!(bench.mcu.periph_read(EXTI + 20, 4) & LINE, 0);
        bench.system_reset(&opts, "SYSRESETREQ").unwrap();
        assert!(bench.mcu.gpio_read_input(0, 12));
        assert_eq!(bench.mcu.periph_read(EXTI + 20, 4) & LINE, 0);
        ap.push(Event::mcu_idle(400, false), 0);
        ap.take(400).advance(&mut bench, &opts, 0).unwrap();
        assert!(!bench.mcu.gpio_read_input(0, 12));
    }

    #[test]
    fn pg13_preserves_timer_offsets_and_uart_order_in_both_transport_phases() {
        for phase in [0, 12_000, 30] {
            let (mut bench, opts) = synthetic_board();
            let mut ap = ApInputs::default();
            // The first timer read adds 48 AP ticks. A second one separates
            // the two writes, much less time than a serial character.
            ap.push(Event::uart_tx(12_048, 2, 41), phase);
            ap.push(Event::mcu_idle(12_048, true), phase);
            ap.push(Event::uart_tx(12_096, 2, 42), phase);
            ap.push(Event::mcu_idle(12_096, false), phase);
            ap.push(Event::uart_tx(12_096, 1, 43), phase);
            assert_eq!(ap.uart, 2);
            ap.take(12_000 + phase).advance(&mut bench, &opts, 1200).unwrap();
            assert!(ap.is_empty());
            assert_eq!(bench.events, [[144, 3, 41, 0], [144 + crate::CHAR_TICKS, 3, 42, 0]]);
            assert!(!bench.mcu.gpio_read_input(0, 12));
        }
    }

    #[test]
    fn pg13_at_the_parallel_boundary_preserves_the_interior_high_interval() {
        let (mut bench, opts) = synthetic_board();
        let mut ap = ApInputs::default();
        ap.push(Event::mcu_idle(12_048, true), 12_000);
        ap.push(Event::mcu_idle(12_096, false), 12_000);
        ap.take(24_000).advance(&mut bench, &opts, 288).unwrap();
        // Just before the boundary the CPU saw high. At it, the input
        // is low, before the MCU executes another instruction.
        assert_ne!(bench.mcu.rustcpu_regs()[1] & (1 << 12), 0);
        assert!(!bench.mcu.gpio_read_input(0, 12));
        assert_eq!(bench.ticks, 288);
    }

    #[test]
    fn pg13_uart_only_keeps_existing_interval_start_and_backlog_deadline() {
        let (mut bench, opts) = synthetic_board();
        bench.enqueue(36, [40]);
        let mut ap = ApInputs::default();
        ap.push(Event::uart_tx(12_048, 2, 41), 12_000);
        ap.push(Event::uart_tx(12_096, 2, 42), 12_000);
        assert!(!ap.has_edges());
        ap.take(24_000).advance(&mut bench, &opts, 1440).unwrap();
        assert_eq!(bench.events, [[36, 3, 40, 0], [661, 3, 41, 0], [1286, 3, 42, 0]]);
    }

    #[test]
    fn scene_accepts_optional_finite_edge_only() {
        let line = "lidar 2 1 0.5 0.25 0.25 0 .#";
        let scene = Scene::parse(line).unwrap();
        assert_eq!((scene.width, scene.height), (2, 1));
        assert_eq!(scene.grid, ".#");
        assert_eq!(scene.edge, None);
        assert_eq!(
            Scene::parse(&format!("{line} 0 1 2 3")).unwrap().edge,
            Some([0.0, 1.0, 2.0, 3.0])
        );
        for suffix in [" 0", " 0 1 2 NaN", " 0 1 2 3 extra"] {
            assert!(Scene::parse(&format!("{line}{suffix}")).is_none());
        }
        assert!(Scene::parse("step 123").is_none());
    }
}
