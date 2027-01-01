// SPDX-License-Identifier: Apache-2.0
//! The MCU half on a thread of its own. The caller owns virtual time; this
//! thread owns all board state and its separately joined physics worker.

use crate::library_runner::stuck_library;
use crate::processor::allwinner_r16::AP_CLOCK;
use crate::processor::{Inspect, Inspected};
use crate::robot_classes::roborock_s50::link::{ApInputs, FromAp, FromMcu, Mcu};
use crate::{
    observe::readouts::Readouts,
    processor::{Processor, Value},
    scene::command::SceneSpec,
    sensors::lidar::Table,
    McuHalf, Options,
};
use std::path::Path;
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::thread::{self, JoinHandle};
use std::time::Instant;
use sweepersim_error::{Context, Error};

enum Command {
    Step {
        ticks: u64,
        rx: ApInputs,
        table: Table,
    },
    Button {
        index: usize,
        ms: u32,
    },
    Inspect(Inspect),
}

enum Message {
    Board(Command),
    /// A compass read the AP completed: its AP tick, bus, address and record.
    Compass(u64, u8, u8, Vec<u8>),
    Disturb(crate::physics::disturbances::Disturbance),
    Configure {
        battery_soc: Option<f64>,
        sense: bool,
    },
}

pub struct McuThread {
    tx: Option<SyncSender<Message>>,
    rx: Receiver<Result<FromMcu, Error>>,
    join: Option<JoinHandle<()>>,
}

impl McuThread {
    /// Boot and attach the scene without advancing the MCU clock. The AP
    /// explicitly supplies the initial 180,000,000-tick boot interval.
    pub fn open(
        firmware: &Path,
        library: Option<&Path>,
        robot: std::sync::Arc<crate::description::Robot>,
        scene: &str,
        recorder: Option<crate::observe::telemetry::Recorder>,
        readouts: std::sync::Arc<Readouts>,
    ) -> Result<Self, Error> {
        let library = library.map(Path::to_owned);
        let opts = Options {
            external: true,
            image: firmware.to_owned(),
            ram_kib: crate::processor::stm32f103::RAM_KIB,
        };
        let scene = scene.to_owned();
        // One request is outstanding at most. Room for it and for its reply
        // means neither side waits for the other to reach the channel: the
        // caller can start an interval and go on, and the worker can leave
        // a reply nobody has collected yet.
        let (tx, commands) = mpsc::sync_channel(1);
        let (replies, rx) = mpsc::sync_channel(1);
        let (startup, started) = mpsc::sync_channel(0);
        let watch = crate::waits::current();
        let builder = thread::Builder::new().name("sweepersim-stm32".into());
        let join = stuck_library::spawn_beside_load(builder, move || {
            crate::waits::follow(watch);
            let mut bench = match initialize(&opts, library.as_deref(), &scene, robot, readouts) {
                Ok(bench) => bench,
                Err(error) => {
                    let _ = startup.send(Err(error));
                    return;
                }
            };
            if let Some(record) = recorder {
                bench.world.record();
                bench.recording = Some(record);
            }
            if startup.send(Ok(())).is_err() {
                return;
            }
            drop(startup);
            let mut sense_at = None;
            while let Ok(message) = crate::waits::next_work(&commands) {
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
                    Message::Compass(at, bus, address, record) => {
                        if let Some(r) = &mut bench.recording {
                            r.qmc_read(bench.ticks, at, bus, address, &record);
                        }
                        continue;
                    }
                };
                let began = Instant::now();
                let mut result = execute(&mut bench, &opts, command);
                if let Ok(frame) = &mut result {
                    frame.host_ns = began.elapsed().as_nanos() as u64;
                    if sense_at.is_some_and(|at| bench.ticks >= at) {
                        sense_at =
                            Some(bench.ticks.saturating_add(
                                crate::robot_classes::roborock_s50::mcu::SENSE_PERIOD,
                            ));
                        frame.sense = Some(bench.board_signals());
                    }
                }
                let halted = result.is_err();
                if replies.send(result).is_err() || halted {
                    break;
                }
            }
        })
        .context("failed to spawn sweepersim-stm32")?;
        // Establish ownership before waiting so initialization failures also join.
        let peer = Self {
            tx: Some(tx),
            rx,
            join: Some(join),
        };
        started
            .recv()
            .map_err(|_| Error::fault("sweepersim-stm32 stopped during initialization"))??;
        Ok(peer)
    }

    fn send(&mut self, command: Command) -> Result<(), Error> {
        self.dispatch(Message::Board(command))
    }

    fn dispatch(&mut self, message: Message) -> Result<(), Error> {
        self.tx
            .as_ref()
            .ok_or_else(|| Error::fault("sweepersim-stm32 closed"))?
            .send(message)
            .map_err(|_| Error::fault("sweepersim-stm32 stopped"))
    }

    fn request(&mut self, command: Command) -> Result<FromMcu, Error> {
        self.send(command)?;
        self.finish()
    }
}

impl Mcu for McuThread {
    fn step(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<FromMcu, Error> {
        self.request(Command::Step { ticks, rx, table })
    }

    fn begin(&mut self, ticks: u64, rx: ApInputs, table: Table) -> Result<(), Error> {
        self.send(Command::Step { ticks, rx, table })
    }

    fn finish(&mut self) -> Result<FromMcu, Error> {
        self.rx
            .recv()
            .map_err(|_| Error::fault("sweepersim-stm32 stopped before replying"))?
    }

    fn button(&mut self, key: char, ms: u32) -> Result<FromMcu, Error> {
        let index = match key.to_ascii_uppercase() {
            'A' => 0,
            'B' => 1,
            'C' => 2,
            _ => return Err(Error::fault("expected panel key A, B or C")),
        };
        self.request(Command::Button { index, ms })
    }

    fn compass(&mut self, at: u64, bus: u8, address: u8, record: Vec<u8>) -> Result<(), Error> {
        self.dispatch(Message::Compass(at, bus, address, record))
    }

    fn disturb(&mut self, change: crate::physics::disturbances::Disturbance) -> Result<(), Error> {
        self.dispatch(Message::Disturb(change))
    }

    fn configure(&mut self, battery_soc: Option<f64>, sense: bool) -> Result<(), Error> {
        self.dispatch(Message::Configure { battery_soc, sense })
    }

    fn inspect(&mut self, query: Inspect) -> Result<FromMcu, Error> {
        self.request(Command::Inspect(query))
    }
}

impl Drop for McuThread {
    fn drop(&mut self) {
        // Disconnecting wakes the idle worker. One still finishing an
        // interval leaves its reply in the channel and then sees the same.
        drop(self.tx.take());
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Run the MCU for `ticks`, giving it what the AP wrote at its moments.
fn advance(rx: ApInputs, bench: &mut McuHalf, opts: &Options, ticks: u64) -> Result<(), Error> {
    let end = bench
        .ticks
        .checked_add(ticks)
        .ok_or_else(|| Error::fault("tick count overflow"))?;
    if rx.has_edges() {
        let start = bench.ticks;
        // Advancing to a GPIO deadline may drain the FIFO in the
        // middle of a character. The next byte still needs the wire.
        let mut free = bench.next_rx.unwrap_or(start) + bench.rx.len() as u64 * crate::CHAR_TICKS;
        for (tick, event) in rx.events {
            // Both clocks start at link-up. A pre-link latch is already
            // present then. A shortened slice can end at a panel press.
            let offset = AP_CLOCK
                .tick(tick)
                .saturating_sub(AP_CLOCK.tick(rx.from_ap));
            let at = start + offset.min(ticks);
            while bench.ticks < at {
                bench.advance_batch(opts, at)?;
            }
            match event {
                FromAp::Idle(high) => {
                    bench.ap_idle = Some(high);
                    bench
                        .chip
                        .set(bench.pinout.application_idle, Value::Level(high));
                }
                FromAp::Byte(byte) => {
                    free = free.max(bench.ticks);
                    bench.enqueue(free, [byte]);
                    free += crate::CHAR_TICKS;
                }
            }
        }
    } else if !rx.is_empty() {
        // Keep the validated UART-only coupling: start of interval,
        // respecting any character deadline already on the wire.
        let bytes = rx.events.into_iter().filter_map(|(_, event)| match event {
            FromAp::Byte(byte) => Some(byte),
            FromAp::Idle(_) => None,
        });
        bench.enqueue(bench.ticks, bytes);
    }
    while bench.ticks < end {
        bench.advance_batch(opts, end)?;
    }
    Ok(())
}

fn initialize(
    opts: &Options,
    processor: Option<&Path>,
    line: &str,
    robot: std::sync::Arc<crate::description::Robot>,
    readouts: std::sync::Arc<Readouts>,
) -> Result<McuHalf, Error> {
    let scene = SceneSpec::parse(line)?;
    let mut bench = if let Some(path) = processor {
        use crate::library_runner::register_library::{RegisterLibrary, MCU, S50};
        let mut b = McuHalf::for_robot(robot)?;
        // Trusted native code selected by this slot, no image or CPU.
        // SAFETY: the path is the library the user chose for this slot, native code
        // that runs with the user's trust.
        b.chip.library = Some(unsafe { RegisterLibrary::load(path, S50, MCU)? });
        b.start_mcu(opts, &[])?;
        b
    } else {
        let bytes = std::fs::read(&opts.image).context(opts.image.display())?;
        McuHalf::boot(opts, &bytes, robot)?
    };
    bench.world.publish_to(readouts);
    bench.drive(0.0, 0.0);
    bench.attach_scene(
        (scene.width, scene.height, scene.cell),
        &scene.grid,
        scene.start,
        scene.edge,
        &scene.ground,
    )?;
    // Match the initial live lidar snapshot, consuming no simulated time.
    bench.world.observe(bench.ticks);
    Ok(bench)
}

fn named(registers: Vec<(&str, u64)>) -> Vec<(String, u64)> {
    registers
        .into_iter()
        .map(|(name, value)| (name.to_string(), value))
        .collect()
}

/// Read the emulated microcontroller without changing it.
pub(crate) fn inspect(chip: &dyn Processor, query: Inspect) -> Result<Inspected, Error> {
    let registers = chip.registers();
    if registers.is_empty() {
        return Err(Error::fault("no processor is emulated in this slot"));
    }
    match query {
        Inspect::Registers => Ok(Inspected::Registers(named(registers))),
        Inspect::Memory { from, bytes } => Ok(Inspected::Memory(
            chip.read(from, bytes as usize)?.into_owned(),
        )),
    }
}

fn execute(bench: &mut McuHalf, opts: &Options, command: Command) -> Result<FromMcu, Error> {
    // A read changes nothing, not even the per-interval bookkeeping.
    if let Command::Inspect(query) = &command {
        return Ok(FromMcu {
            ticks: bench.ticks,
            inspected: Some(inspect(&bench.chip, *query)),
            ..FromMcu::default()
        });
    }
    if let Some(motion) = &mut bench.motion {
        motion.reports.clear();
    }
    match command {
        Command::Inspect(_) => {}
        Command::Step { ticks, rx, table } => {
            // The scanner follows the table from the start of this interval; a
            // change inside it counts from here.
            bench.world.turn_scanner(bench.ticks, table);
            advance(rx, bench, opts, ticks)?;
        }
        Command::Button { index, ms } => {
            bench.press_key(index, u64::from(ms));
        }
    }

    // Physics samples during motion. Flush the remainder at the inclusive
    // frame deadline without adding an MCU batch or recasting previous rays.
    let (pose, z_roll_pitch, rays) = bench.world.observe(bench.ticks);
    let led_pwm_pct = crate::robot_classes::roborock_s50::wiring::lamps::first_compare_pct(
        &bench.chip,
        &bench.pinout,
    );
    // Sample at an existing batch boundary. This observer is independent
    // of TIM2 initialization, so GPIO use in the loader remains visible.
    let panel_pct = (bench.ticks >= bench.next_panel).then(|| {
        bench.next_panel = bench.ticks.saturating_add(100 * crate::tick::PER_MS);
        crate::robot_classes::roborock_s50::wiring::lamps::high_pct(&bench.chip, &bench.pinout)
    });
    Ok(FromMcu {
        ticks: bench.ticks,
        events: std::mem::take(&mut bench.events),
        resets: std::mem::take(&mut bench.resets),
        notices: std::mem::take(&mut bench.notices),
        received: bench.motion.as_ref().map_or(0, |m| m.received),
        replies: bench.replies,
        rx_inactive: bench.rx_inactive as u64,
        pose,
        z_roll_pitch,
        rays,
        ready: bench.ready.is_some(),
        led_pwm_pct,
        panel_pct,
        key_pressed: bench.world.switches.any_key_pressed(),
        key_count: bench.world.switches.key_count,
        last_key: bench.world.switches.last_key,
        sense: None,
        inspected: None,
        host_ns: 0,
    })
}

#[cfg(test)]
mod tests;
