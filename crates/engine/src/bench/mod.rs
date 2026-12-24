// SPDX-License-Identifier: Apache-2.0
//! The S50 bench: one emulated MCU with its board, and the loop that runs it.
//! One emulated MCU per bench, no device access.

#[cfg(test)]
mod firmware_tests {
    mod clean;
    mod switch;
    mod wheel;
}
pub(crate) mod closed_loop;
pub(crate) mod line_protocol;
pub(crate) mod switch_inputs;
pub(crate) mod service_console;
pub mod commands;

use crate::processor::{stm32f103::{serial_base, F103}, Happened, Point, Processor, Reading, ResetCause, Value};
use sweepersim_s50_serial_link::{Decoder, VERSION_REQUEST};
use crate::{
    sensors::switches_and_keys,
    sensors::lidar,
    physics,
    robot,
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
pub(crate) const READY: &[u8] = b"Rockrobo board initialization has finished";
pub(crate) const RAM_FAILURE: &[u8] = b"RAM Test Failure";
// CPU accounting is approximate.
pub(crate) const CHAR_TICKS: u64 = 10 * tick::PER_SECOND / 1_152_000;
pub(crate) const VERSION_BURST: usize = 4 * VERSION_REQUEST.len();

pub struct Options {
    pub external: bool,
    pub image: PathBuf,
    pub ram_kib: u32,
    pub end: u64,
    pub imu: bool,
    pub trace: bool,
    /// Trace the duty applied to each physics span (`--trace-duty`).
    pub trace_duty: bool,
    pub live: bool,
}

pub(crate) struct Bench {
    pub(crate) robot: Arc<robot::Robot>,
    /// Where the robot's signals meet the MCU, from its description.
    pub(crate) pinout: Arc<s50_wiring::pinout::Pinout>,
    /// What the circuits beside the chip publish.
    pub(crate) points: s50_wiring::circuits::Points,
    pub(crate) custom_serial: bool,
    pub(crate) recording: Option<telemetry::Recorder>,
    pub(crate) ticks: u64,
    pub(crate) console: Vec<u8>,
    pub(crate) wire: Decoder,
    pub(crate) tx_count: usize,
    pub(crate) rx_count: usize,
    pub(crate) version: bool,
    pub(crate) replies: u64,
    pub(crate) ram_failure: bool,
    pub(crate) ready: Option<u64>,
    pub(crate) next_rx: Option<u64>,
    pub(crate) service: service_console::Terminal,
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    pub(crate) next_panel: u64,
    pub(crate) rx: std::collections::VecDeque<u8>,
    pub(crate) motion: Option<closed_loop::Motion>,
    pub(crate) power: Option<s50_wiring::power::PowerSection>,
    /// Whether the motion this bench starts traces the duty of each span.
    pub(crate) trace_duty: bool,
    pub(crate) lidar: Option<lidar::Lidar>,
    pub(crate) physics: Option<physics::PhysicsHandle>,
    /// Route the standalone MCU bench's viewer samples separately from the robot.
    pub(crate) standalone_bench: bool,
    /// The IMU's interrupt line at the last look.
    pub(crate) imu_level: bool,
    pub(crate) sample_counts: Vec<u64>,
    pub(crate) events: Vec<[u64; 4]>,
    /// Panel keys and bumper switches as the MCU's pins showed them at the
    /// last look, one bit per key or switch, set while pressed. Read only to
    /// emit trace channels 8 and 9; nothing in the run depends on it.
    pub(crate) pins: [u8; 2],
    /// External PG13 driver persists through an MCU reset. None on a standalone bench.
    pub(crate) ap_idle: Option<bool>,
    pub(crate) happened: Vec<Happened>,
    pub(crate) resets: Vec<(u64, &'static str)>,
    pub(crate) rx_inactive: usize,
    pub(crate) switches_and_keys: switches_and_keys::SwitchesAndKeys,
    /// The turntable state of the interval being run, set by the board.
    pub(crate) table: Option<lidar::Table>,
    /// The STM32 this bench drives. It belongs to the bench and to the
    /// thread the bench runs on.
    pub(crate) chip: F103,
}

#[cfg(test)]
impl Default for Bench {
    fn default() -> Self {
        Self::for_robot(robot::s50().clone()).expect("the built-in S50 is wired")
    }
}

impl Bench {
    pub(crate) fn load(opts: &Options, robot: Arc<robot::Robot>) -> Result<Self, String> {
        if opts.image.as_os_str().is_empty() {
            return Err("Set SWEEPERSIM_FIRMWARE or pass --firmware FILE".into());
        }
        let bytes = if opts.live && opts.image.as_os_str() == "-" {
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
        // The IMU joins when the chip starts, unless the probe leaves it out.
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
            custom_serial: Default::default(),
            recording: Default::default(),
            ticks: Default::default(),
            console: Default::default(),
            wire: Default::default(),
            tx_count: Default::default(),
            rx_count: Default::default(),
            version: Default::default(),
            replies: Default::default(),
            ram_failure: Default::default(),
            ready: Default::default(),
            next_rx: Default::default(),
            service: Default::default(),
            #[cfg(any(target_os = "macos", target_os = "linux", windows))]
            next_panel: Default::default(),
            rx: Default::default(),
            motion: Default::default(),
            power: Default::default(),
            trace_duty: Default::default(),
            lidar: Default::default(),
            physics: Default::default(),
            standalone_bench: Default::default(),
            imu_level: Default::default(),
            sample_counts: Default::default(),
            events: Default::default(),
            pins: Default::default(),
            ap_idle: Default::default(),
            happened: Default::default(),
            resets: Default::default(),
            rx_inactive: Default::default(),
            switches_and_keys: Default::default(),
            table: Default::default(),
            chip,
            robot,
        })
    }

    pub(crate) fn boot(opts: &Options, bytes: &[u8], robot: Arc<robot::Robot>) -> Result<Self, String> {
        if bytes.len() < 8 || bytes.len() > FLASH_SIZE as usize {
            return Err("Expected STM32 flash image with reset vectors".into());
        }
        let mut bench = Self::for_robot(robot)?;
        bench.trace_duty = opts.trace_duty;
        bench.start_mcu(opts, bytes)?;
        Ok(bench)
    }

    /// Power the chip with an image, empty for library firmware, and put the
    /// board's inputs around it.
    pub(crate) fn start_mcu(&mut self, opts: &Options, flash: &[u8]) -> Result<(), String> {
        if opts.imu {
            for circuit in self.pinout.circuits.iter().filter(|c| c.part == "bmi160") {
                self.chip.attach(circuit)?;
            }
            self.points = s50_wiring::circuits::Points::of(&self.chip, &self.pinout.circuits);
        }
        self.chip.boot(flash, opts.ram_kib);
        self.announce_image(opts);
        self.drive_board();
        Ok(())
    }

    fn announce_image(&self, opts: &Options) {
        if !opts.live && self.chip.runs_image() {
            let (sp, pc) = self.chip.vectors();
            println!(
                "S50 Cortex-M3 | flash=256 KiB SRAM={} KiB | SP={sp:#010x} reset={pc:#010x}",
                opts.ram_kib
            );
        }
    }

    /// What the board holds its chip's pins at after power-up or a reset.
    fn drive_board(&mut self) {
        s50_wiring::switches::restore(&mut self.chip, &self.pinout, &self.robot, &self.switches_and_keys);
        if let Some(level) = self.ap_idle {
            self.chip.set(self.pinout.application_idle, Value::Level(level));
        }
        self.connect_power();
    }

    // On the AP link the guest MCU owns its reset pin. Keep virtual time,
    // physical pose, bytes already on the wire and observer counters intact.
    pub(crate) fn system_reset(&mut self, opts: &Options, cause: ResetCause) -> Result<(), String> {
        if let Some(board) = &mut self.power {
            board.retain(&self.chip.mcu);
        }
        self.chip.reset(cause)?;
        self.announce_image(opts);
        self.drive_board();
        if let Some(r) = &mut self.recording { r.reset(self.ticks); }
        self.resets.push((self.ticks, reset_name(cause)));
        self.ready = None;
        self.imu_level = false;
        self.console.clear();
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
        if self.motion.is_some() {
            self.advance_motion(opts.external);
        } else if let Some(board) = &mut self.power {
            if self.ticks >= board.charging.next_sample() {
                board.sample(&mut self.chip, self.ticks, 0.);
                s50_wiring::wall::Wall::for_robot(&self.robot).update(&mut self.chip, &self.pinout, &self.points, Some(board));
            }
        }
        // Apply any physical cap edge before expiring a coincident press.
        s50_wiring::switches::apply(&mut self.chip, &self.pinout, self.switches_and_keys.advance(self.ticks));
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
            if opts.live {
                self.events.push([self.ticks, 3, b.into(), 0]);
            }
        }
        if self.imu_due().is_some_and(|at| self.ticks >= at) {
            self.feed_imu(opts);
        }
        self.publish_robot_live();
        self.watch_pins();
        Ok(())
    }

    /// Notes a change of the pressed keys (trace channel 8) or bumper
    /// switches (channel 9) at the current tick. It only reads the pins. Key
    /// pins are active-low and nothing drives them before READY (`idle_keys`),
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
                | (u32::from(self.switches_and_keys.cap()) << 9) | (u32::from(self.switches_and_keys.bin_removed) << 10)
                | (u32::from(m.inputs.cliff()) << 12);
            for side in 0..2 {
                bits |= u32::from(m.levels[side]) << (5 + side);
                bits |= u32::from(self.switches_and_keys.lifted[side]) << (7 + side);
            }
            if let Some(board) = &self.power {
                bits |= u32::from(board.charging.seated) << 11;
                bits |= latest_io::dock_flags(board.charging.ir.masks) & 0x0fff_0000;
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

    pub(crate) fn on_uart(&mut self, port: Point, byte: u8, opts: &Options) -> Result<(), String> {
        let (console, link) = (self.pinout.service_console, self.pinout.application_link);
        if opts.live {
            if let Some(wired) = [console, link].into_iter().find(|wired| wired.point == port) {
                self.events.push([self.ticks, wired.number.into(), byte.into(), 0]);
            }
        }
        if port == console.point {
            if self.custom_serial || !self.chip.runs_image() { return Ok(()); }
            // Live console bytes belong to the current reply only. After READY
            // there is no further boot banner to detect.
            if opts.live && self.ready.is_some() {
                return Ok(());
            }
            self.console.push(byte);
            self.ram_failure |= self.console.ends_with(RAM_FAILURE);
            for msg in [
                b"Start-up CPU Test OK".as_slice(),
                b"Start-up FLASH 32-bit CRC OK",
                b"Full RAM Test OK",
                b"Control Flow Checkpoint 2 OK",
                RAM_FAILURE,
                READY,
            ] {
                if !opts.live && self.console.ends_with(msg) {
                    println!("UART1  {}", String::from_utf8_lossy(msg));
                }
            }
            if self.console.ends_with(READY) && self.ready.is_none() {
                self.ready = Some(self.ticks);
                s50_wiring::switches::idle_keys(&mut self.chip, &self.pinout);
                if !opts.live {
                    println!(
                        "VTOR={:#010x} HCLK={} Hz",
                        self.chip.mcu.periph_read(0xe000ed08, 4),
                        self.chip.mcu.rcc_clocks_hz()[1]
                    );
                }
                if !opts.external {
                    self.queue_version(self.ticks + tick::PER_MS);
                }
                if opts.imu {
                    self.start_imu(opts, self.ticks);
                }
            }
        } else if port == link.point {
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
                        if !opts.live {
                            println!(
                                "MCU_VERSION_OK type=1 size=64 CRC_OK t={} rx={} tx={}",
                                self.ticks, self.rx_count, self.tx_count
                            );
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// The next tick at which the bench must act, at most `end`. Physics
    /// boundaries and queued input changes are deadlines too, so that each
    /// happens exactly at its tick.
    pub(crate) fn deadline(&self, end: u64) -> u64 {
        self.imu_due()
            .into_iter()
            .chain(self.next_rx)
            .chain(self.service.deadline())
            .chain(self.switches_and_keys.release_at)
            .chain(self.motion.as_ref().and_then(|m| m.next))
            .chain(self.power.as_ref().and_then(|b| b.charging.ir.next))
            .chain(self.power.as_ref().filter(|_| self.motion.is_none()).map(|b| b.charging.next_sample()))
            .chain(self.motion.as_ref().and_then(|m| m.pending.front().map(|e| e.tick)))
            .fold(end, u64::min)
    }

    pub(crate) fn processor_ready(&mut self, opts: &Options, at: u64) {
        self.ready = Some(at);
        s50_wiring::switches::idle_keys(&mut self.chip, &self.pinout);
        if opts.imu { self.start_imu(opts, at); }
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
        if self.custom_serial && self.ready.is_none() && self.serial_enabled() {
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
                Happened::Byte { port, byte, .. } => self.on_uart(port, byte, opts)?,
                Happened::Transfer { since_reset, bus: 2, sent, received } => {
                    spi2 = true;
                    if !opts.live { continue; }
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
        if spi2 { self.watch_imu_line(opts.live); }
        if reset == Some(ResetCause::Watchdog) && self.chip.runs_image() {
            self.report_watchdog();
        }
        stopped?;
        if let Some(cause) = reset {
            if opts.external {
                return self.system_reset(opts, cause);
            }
            return Err(format!("MCU reset {}", reset_name(cause)));
        }
        if opts.live && self.ram_failure {
            return Err("RAM Test Failure".into());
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

    pub(crate) fn run(&mut self, opts: &Options) -> Result<(), String> {
        let mut progress = 0;
        loop {
            if opts.trace && self.ticks >= progress {
                eprintln!(
                    "t={} pc={:08x} uart1={} uart2={}",
                    self.ticks,
                    self.chip.mcu.rustcpu_pc(),
                    self.console.len(),
                    self.tx_count
                );
                progress += 10_000_000;
            }
            if self.ticks >= opts.end {
                return Err("probe ended before expected response".into());
            }
            self.advance_batch(opts, opts.end)?;
            if self.ram_failure {
                if opts.ram_kib == 48 {
                    println!("NEGATIVE_CONTROL_OK");
                    return Ok(());
                }
                return Err("unexpected RAM test failure".into());
            }
            if self.version && (!opts.imu || self.imu_samples() == 4) {
                if opts.ram_kib == 48 {
                    return Err("expected 48 KiB RAM failure was absent".into());
                }
                if opts.imu {
                    let edges = self.imu_edges();
                    let count = |point: fn(s50_wiring::circuits::ImuPoints) -> Point| {
                        self.points.imu.and_then(|imu| self.chip.get(point(imu)).number()).unwrap_or(0.)
                    };
                    let (id_reads, status_reads) = (count(|imu| imu.identity_reads), count(|imu| imu.status_reads));
                    println!(
                        "SPI2 id_reads={} status_reads={} EXTI15={} data_bytes={:?}",
                        id_reads, status_reads, edges, self.sample_counts
                    );
                    if id_reads == 0. || edges != 2 || self.sample_counts != [0, 12, 24] {
                        return Err("unexpected DRDY or SPI2 transfer sequence".into());
                    }
                    println!("IMU_TRANSFER_OK");
                }
                return Ok(());
            }
        }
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
