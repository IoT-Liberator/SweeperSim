// SPDX-License-Identifier: Apache-2.0
//! The S50's motion half: its emulated MCU with the circuits wired to it and the
//! body it drives, and the loop that runs it. No device access.

#[cfg(test)]
mod firmware_tests {
    mod clean;
    mod switch;
    mod wheel;
}
pub(crate) mod closed_loop;
pub(crate) mod service_console;
pub(crate) mod switch_inputs;
pub(crate) mod thread;

use crate::processor::{stm32f103::{serial_base, F103}, Happened, Point, Processor, Reading, ResetCause, Value};
use sweepersim_s50_serial_link::{Decoder, VERSION_REQUEST};
use crate::{
    robot,
    world::World,
    observe::latest_io,
    observe::telemetry,
    s50_wiring,
    tick,
};
use std::{path::PathBuf, sync::Arc};

use crate::processor::stm32f103::FLASH_SIZE;
#[cfg(test)]
use crate::processor::stm32f103::FLASH;
#[cfg(test)]
pub(crate) const USART2: u32 = 0x4000_4400;
// CPU accounting is approximate.
pub(crate) const CHAR_TICKS: u64 = 10 * tick::PER_SECOND / 1_152_000;
pub(crate) const VERSION_BURST: usize = 4 * VERSION_REQUEST.len();
/// The stand-in for the Linux processor asks for the version again after this
/// long without an answer, and this often at most: firmware that has its link on
/// may not be listening yet.
const ASK_AGAIN: u64 = 100 * tick::PER_MS;
const ASKS: u32 = 50;
pub(crate) const UNANSWERED: &str = "the stand-in asked for the MCU's version 50 times without an answer; it asks no more and does not drive";
/// How often a run that publishes the board's sensor view looks at it.
pub(crate) const SENSE_PERIOD: u64 = 50 * tick::PER_MS;

/// How the MCU half is run.
pub struct Options {
    /// Someone else is at the far end of the serial link to the Linux
    /// processor; without, a stand-in here is.
    pub external: bool,
    /// The raw flash image; `-` reads it from standard input, behind its length.
    pub image: PathBuf,
    pub ram_kib: u32,
    pub trace: bool,
    /// Trace the duty applied to each physics span (`--trace-duty`).
    pub trace_duty: bool,
}

pub(crate) struct McuHalf {
    pub(crate) robot: Arc<robot::Robot>,
    /// Where the robot's signals meet the MCU, from its description.
    pub(crate) pinout: Arc<s50_wiring::pinout::Pinout>,
    /// What the circuits beside the chip publish.
    pub(crate) points: s50_wiring::circuits::Points,
    pub(crate) recording: Option<telemetry::Recorder>,
    pub(crate) ticks: u64,
    pub(crate) wire: Decoder,
    pub(crate) tx_count: usize,
    pub(crate) rx_count: usize,
    pub(crate) version: bool,
    pub(crate) replies: u64,
    /// When the chip had its link to the Linux processor on for the first time
    /// since its last reset. It is up then, and may not be listening yet.
    pub(crate) ready: Option<u64>,
    /// The stand-in's next question for the version and how many it has left.
    asking: Option<(u64, u32)>,
    /// The stand-in has just given up; whoever tells it takes the note.
    pub(crate) gave_up: bool,
    pub(crate) next_rx: Option<u64>,
    pub(crate) service: service_console::Terminal,
    pub(crate) next_panel: u64,
    pub(crate) rx: std::collections::VecDeque<u8>,
    pub(crate) motion: Option<closed_loop::Motion>,
    /// The body in its room and the parts no chip holds.
    pub(crate) world: World,
    pub(crate) power: Option<s50_wiring::power::PowerSection>,
    /// The IMU's interrupt line at the last look.
    pub(crate) imu_level: bool,
    pub(crate) events: Vec<[u64; 4]>,
    /// Panel keys and bumper switches as the MCU's pins showed them at the
    /// last look, one bit per key or switch, set while pressed. Read only to
    /// emit trace channels 8 and 9; nothing in the run depends on it.
    pub(crate) pins: [u8; 2],
    /// External PG13 driver persists through an MCU reset. None on a standalone bench.
    pub(crate) ap_idle: Option<bool>,
    pub(crate) happened: Vec<Happened>,
    pub(crate) resets: Vec<(u64, &'static str)>,
    /// Every reset the firmware has asked for.
    pub(crate) reset_count: u64,
    pub(crate) rx_inactive: usize,
    /// The STM32 this bench drives. It belongs to the bench and to the
    /// thread the bench runs on.
    pub(crate) chip: F103,
}

#[cfg(test)]
impl Default for McuHalf {
    fn default() -> Self {
        Self::for_robot(robot::s50().clone()).expect("the built-in S50 is wired")
    }
}

impl McuHalf {
    pub(crate) fn load(opts: &Options, robot: Arc<robot::Robot>) -> Result<Self, String> {
        if opts.image.as_os_str().is_empty() {
            return Err("Set SWEEPERSIM_FIRMWARE or pass --firmware FILE".into());
        }
        let bytes = if opts.image.as_os_str() == "-" {
            // The desktop app owns access to its selected file. Read exactly
            // this frame, then hand the same stdin back to the line protocol.
            use std::io::Read;
            let mut input = std::io::stdin().lock();
            let mut size = [0; 4];
            input.read_exact(&mut size).map_err(|e| e.to_string())?;
            let len = u32::from_le_bytes(size);
            if len > FLASH_SIZE {
                return Err("Image larger than STM32 flash".into());
            }
            let mut data = vec![0; len as usize];
            input.read_exact(&mut data).map_err(|e| e.to_string())?;
            data
        } else {
            std::fs::read(&opts.image).map_err(|e| format!("{}: {e}", opts.image.display()))?
        };
        Self::boot(opts, &bytes, robot)
    }

    pub(crate) fn for_robot(robot: Arc<robot::Robot>) -> Result<Self, String> {
        let mut bench = Self::unfitted(robot)?;
        // The IMU joins when the chip starts.
        for circuit in bench.pinout.circuits.iter().filter(|c| c.part != "bmi160") {
            bench.chip.attach(circuit)?;
        }
        bench.points = s50_wiring::circuits::Points::of(&bench.chip, &bench.pinout.circuits);
        Ok(bench)
    }

    fn unfitted(robot: Arc<robot::Robot>) -> Result<Self, String> {
        let chip = F103::default();
        Ok(Self {
            points: Default::default(),
            pinout: Arc::new(s50_wiring::pinout::Pinout::resolve(&robot)?),
            recording: Default::default(),
            ticks: Default::default(),
            wire: Default::default(),
            tx_count: Default::default(),
            rx_count: Default::default(),
            version: Default::default(),
            replies: Default::default(),
            ready: Default::default(),
            asking: Default::default(),
            gave_up: Default::default(),
            next_rx: Default::default(),
            service: Default::default(),
            next_panel: Default::default(),
            rx: Default::default(),
            motion: Default::default(),
            power: Default::default(),
            world: World::new(robot.clone()),
            imu_level: Default::default(),
            events: Default::default(),
            pins: Default::default(),
            ap_idle: Default::default(),
            happened: Default::default(),
            resets: Default::default(),
            reset_count: 0,
            rx_inactive: Default::default(),
            chip,
            robot,
        })
    }

    pub(crate) fn boot(opts: &Options, bytes: &[u8], robot: Arc<robot::Robot>) -> Result<Self, String> {
        if bytes.len() < 8 || bytes.len() > FLASH_SIZE as usize {
            return Err("Expected STM32 flash image with reset vectors".into());
        }
        let mut bench = Self::for_robot(robot)?;
        bench.world.trace_duty = opts.trace_duty;
        bench.start_mcu(opts, bytes)?;
        Ok(bench)
    }

    /// Power the chip with an image, empty for library firmware, and put the
    /// board's inputs around it.
    pub(crate) fn start_mcu(&mut self, opts: &Options, flash: &[u8]) -> Result<(), String> {
        for circuit in self.pinout.circuits.iter().filter(|c| c.part == "bmi160") {
            self.chip.attach(circuit)?;
        }
        self.points = s50_wiring::circuits::Points::of(&self.chip, &self.pinout.circuits);
        self.chip.boot(flash, opts.ram_kib);
        self.drive_board();
        Ok(())
    }

    /// What the board holds its chip's pins at after power-up or a reset.
    fn drive_board(&mut self) {
        s50_wiring::switches::restore(&mut self.chip, &self.pinout, &self.robot, &self.world.switches);
        if let Some(level) = self.ap_idle {
            self.chip.set(self.pinout.application_idle, Value::Level(level));
        }
        self.connect_power();
    }

    // On the AP link the guest MCU owns its reset pin. Keep virtual time,
    // physical pose, bytes already on the wire and observer counters intact.
    pub(crate) fn system_reset(&mut self, cause: ResetCause) -> Result<(), String> {
        self.chip.reset(cause)?;
        self.drive_board();
        if let Some(r) = &mut self.recording { r.reset(self.ticks); }
        self.resets.push((self.ticks, reset_name(cause)));
        self.ready = None;
        self.asking = None;
        self.imu_level = false;
        self.wire = Decoder::default();
        self.version = false;
        self.restart_motion();
        Ok(())
    }

    pub(crate) fn queue_version(&mut self, at: u64) {
        self.enqueue(at, VERSION_REQUEST.into_iter().cycle().take(VERSION_BURST));
    }
    pub(crate) fn enqueue(&mut self, at: u64, bytes: impl IntoIterator<Item = u8>) {
        self.next_rx.get_or_insert(at);
        self.rx.extend(bytes);
    }

    pub(crate) fn inject(&mut self, opts: &Options) -> Result<(), String> {
        self.advance_motion(opts.external);
        self.ask_version();
        self.service.inject(&mut self.chip, self.pinout.service_console, self.ticks)?;
        if self.next_rx.is_some_and(|at| self.ticks >= at) {
            let b = self.rx.pop_front().unwrap();
            // Consume the wire deadline even when APB is stopped. Keep
            // pre-STOP bytes in DR and the ordinary live wire event below.
            if !self.chip.send(self.pinout.application_link.point, b)? {
                self.rx_inactive += 1;
            }
            self.rx_count += 1;
            self.next_rx = (!self.rx.is_empty()).then_some(self.ticks + CHAR_TICKS);
            self.events.push([self.ticks, 3, b.into(), 0]);
        }
        if self.imu_due().is_some_and(|at| self.ticks >= at) {
            self.feed_imu(opts);
        }
        self.publish_robot_live();
        self.watch_pins();
        Ok(())
    }

    fn ask_version(&mut self) {
        let Some((due, left)) = self.asking.filter(|&(due, _)| self.ticks >= due) else { return };
        if left == 0 {
            (self.asking, self.gave_up) = (None, true);
            return;
        }
        self.queue_version(self.ticks);
        self.asking = Some((due + ASK_AGAIN, left - 1));
    }

    /// Notes a change of the pressed keys (trace channel 8) or bumper
    /// switches (channel 9) at the current tick. It only reads the pins. Key
    /// pins are active-low and nothing drives them before the chip is ready
    /// (`idle_keys`),
    /// so until then they count as released; a bumper switch is closed when
    /// the bench drives its pin high.
    pub(crate) fn watch_pins(&mut self) {
        let chip = &self.chip;
        let keys = if self.ready.is_some() { s50_wiring::switches::pressed_keys(chip, &self.pinout) } else { 0 };
        let bumpers = s50_wiring::switches::bumpers(chip, &self.pinout);
        if let (Some(rec), Some(m)) = (&mut self.recording, &self.motion) {
            // Use applied levels only, including encoder transitions between
            // two physics boundaries. Several edges can share the same tick.
            let mut bits = u32::from(keys) | (u32::from(bumpers) << 3)
                | (u32::from(self.world.switches.cap()) << 9) | (u32::from(self.world.switches.bin_removed) << 10)
                | (u32::from(m.inputs.cliff()) << 12);
            for side in 0..2 {
                bits |= u32::from(m.levels[side]) << (5 + side);
                bits |= u32::from(self.world.switches.lifted[side]) << (7 + side);
            }
            if let Some(charging) = &self.world.charging {
                bits |= u32::from(charging.seated) << 11;
                bits |= latest_io::dock_flags(charging.ir.masks) & 0x0fff_0000;
            }
            rec.digital(self.ticks, bits);
        }
        for (channel, now, was) in [(8, keys, self.pins[0]), (9, bumpers, self.pins[1])] {
            if now != was {
                self.events.push([self.ticks, channel, now.into(), 0]);
                self.pins[channel as usize - 8] = now;
            }
        }
    }

    pub(crate) fn on_uart(&mut self, port: Point, byte: u8, opts: &Options) {
        let (console, link) = (self.pinout.service_console, self.pinout.application_link);
        if let Some(wired) = [console, link].into_iter().find(|wired| wired.point == port) {
            self.events.push([self.ticks, wired.number.into(), byte.into(), 0]);
        }
        if port == link.point {
            self.tx_count += 1;
            if let Some(frame) = self.wire.push(byte) {
                if let Some(m) = &mut self.motion {
                    if let Some(bytes) = frame.special() {
                        m.inputs.log(self.ticks, bytes);
                    }
                    for field in frame.tlvs() {
                        m.inputs.record(self.ticks, field.kind, field.value);
                    }
                }
                for tlv in frame.tlvs() {
                    if opts.trace {
                        eprintln!("t={} type={} len={}", self.ticks, tlv.kind, tlv.value.len());
                    }
                    // ProcessAck: respond only to a sequenced D0 requesting
                    // acknowledgement. The last byte must first leave the MCU.
                    if tlv.kind == 0xd0 && !opts.external {
                        if let (Some(m), [request, sequence]) = (&mut self.motion, tlv.value) {
                            if *request != 0 && *sequence != 0 {
                                let ack = m.acknowledge(*sequence);
                                self.enqueue(self.ticks + CHAR_TICKS, ack);
                            }
                        }
                    }
                    if tlv.kind == 7 {
                        if let (Some(m), Some(r)) =
                            (&mut self.motion, sweepersim_s50_serial_link::Tlv7::decode(tlv.value))
                        {
                            m.record(self.ticks, r);
                        }
                    }
                    if tlv.kind == 1 && tlv.value.len() == 64 {
                        self.replies += 1;
                        if self.version || self.rx_count < VERSION_REQUEST.len() {
                            continue;
                        }
                        self.version = true;
                        self.asking = None;
                    }
                }
            }
        }
    }

    /// The next tick at which the bench must act, at most `end`. Physics
    /// boundaries and queued input changes are deadlines too, so that each
    /// happens exactly at its tick.
    pub(crate) fn deadline(&self, end: u64) -> u64 {
        // The S50's board ends a batch at every change of the body and of the cap.
        // A panel key's release and a tachometer edge it sees at the end of the
        // batch they fall in, at most 128 ticks later: its recordings are made
        // of those batches.
        let due = self.world.due();
        self.imu_due()
            .into_iter()
            .chain(self.asking.map(|(due, _)| due))
            .chain(self.next_rx)
            .chain(self.service.deadline())
            .fold(end.min(due.body).min(due.cap), u64::min)
    }

    fn processor_ready(&mut self, opts: &Options, at: u64) {
        self.ready = Some(at);
        s50_wiring::switches::idle_keys(&mut self.chip, &self.pinout);
        if !opts.external {
            self.asking = Some((at + tick::PER_MS, ASKS));
        }
    }

    pub(crate) fn serial_enabled(&self) -> bool {
        self.chip.get(self.pinout.application_link.point).high()
    }

    pub(crate) fn advance_batch(&mut self, opts: &Options, end: u64) -> Result<(), String> {
        self.inject(opts)?;
        let deadline = self.deadline(end);
        let mut happened = std::mem::take(&mut self.happened);
        // At most 128 ticks: replies are queued on that grid.
        self.chip.begin(deadline.min(self.ticks + 128))?;
        let stopped = self.chip.finish(&mut happened);
        let before = self.ticks;
        self.ticks = self.chip.now();
        // An image is up once it has turned its link on, which needs no word
        // from it; a library says so.
        if self.chip.runs_image() && self.ready.is_none() && self.serial_enabled() {
            self.processor_ready(opts, self.ticks);
        }
        let mut reset = None;
        let mut spi2 = false;
        for event in happened.drain(..) {
            match event {
                // Library firmware that says it started must have its link
                // set up.
                Happened::Ready if self.ready.is_none() => {
                    if !self.serial_enabled() {
                        return Err("processor declared ready with USART2 disabled".into());
                    }
                    self.processor_ready(opts, before);
                }
                Happened::Ready => {}
                Happened::Reset { cause } => reset = Some(cause),
                Happened::Byte { port, byte, .. } => self.on_uart(port, byte, opts),
                Happened::Transfer { since_reset, bus: 2, sent, received } => {
                    spi2 = true;
                    for (mosi, miso) in sent.into_iter().zip(received) {
                        self.events.push([since_reset, 4, mosi.into(), miso.into()]);
                    }
                }
                Happened::Transfer { .. } => {}
                Happened::Pin { .. } | Happened::BusState { .. } | Happened::Notice { .. } => {
                    unreachable!("the F103 reports no such thing")
                },
            }
        }
        self.happened = happened;
        // The firmware's talk with the IMU can move its interrupt line.
        if spi2 { self.watch_imu_line(); }
        if reset == Some(ResetCause::Watchdog) && self.chip.runs_image() {
            self.report_watchdog();
        }
        stopped?;
        if let Some(cause) = reset {
            self.reset_count += 1;
            if opts.external {
                return self.system_reset(cause);
            }
            return Err(format!("MCU reset {}", reset_name(cause)));
        }
        Ok(())
    }

    /// Where the CPU stood when the independent watchdog expired.
    fn report_watchdog(&self) {
        let mcu = &self.chip.mcu;
        let Some(expiry) = mcu.sys().take_iwdg_diag() else { return };
        use std::io::Write;
        let regs = mcu.rustcpu_regs();
        let (lr, xpsr, primask, ipsr) = (regs[14], regs[16], regs[17], regs[19]);
        let basepri = mcu.live_regs()[22];
        // Peek ICSR once, without acknowledging either exception.
        // An unsupported peek is unknown, not a clear pending bit.
        let icsr = mcu.periph_peek(0xe000_ed04);
        let systick_pending = icsr.map(|v| v & (1 << 26) != 0);
        let pendsv_pending = icsr.map(|v| v & (1 << 28) != 0);
        let _ = writeln!(
            std::io::stderr().lock(),
            "SWEEPERSIM_IWDG_DIAG {expiry} bench_tick={} pc={:#010x} lr={lr:#010x} \
             xpsr={xpsr:#010x} exception={ipsr} ipsr={ipsr} primask={primask:#x} \
             basepri={basepri:#x} systick_pending={systick_pending:?} \
             pendsv_pending={pendsv_pending:?} bench_hclk_hz={} \
             uart2_cr1={:x?} tx={} rx={} rx_pending={} rx_inactive={}",
            self.ticks,
            regs[15],
            mcu.rcc_clocks_hz()[1],
            mcu.periph_peek(serial_base(self.pinout.application_link.number) + 12),
            self.tx_count,
            self.rx_count,
            self.rx.len(),
            self.rx_inactive,
        );
    }
}

/// The names the S50's recordings give its MCU's resets.
fn reset_name(cause: ResetCause) -> &'static str {
    match cause {
        ResetCause::Software => "SYSRESETREQ",
        ResetCause::Watchdog => "IWDG",
        ResetCause::WindowWatchdog => "WWDG",
    }
}

#[cfg(test)]
mod tests;
