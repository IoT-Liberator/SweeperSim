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
#[cfg(any(unix, windows))]
use crate::sil::register_library;
use s50_stm32::{self as board, peripherals::bosch, system::VmEvent};
use std::{path::PathBuf, sync::Arc};

pub(crate) const FLASH: u32 = 0x0800_0000;
pub(crate) const FLASH_SIZE: u32 = 256 * 1024;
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
    #[cfg(any(unix, windows))]
    pub(crate) processor: Option<register_library::RegisterLibrary>,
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
    pub(crate) next_sample: Option<u64>,
    pub(crate) imu_level: bool,
    pub(crate) imu_range_warning: bool,
    pub(crate) samples: usize,
    pub(crate) sample_counts: Vec<u64>,
    pub(crate) edges: usize,
    pub(crate) events: Vec<[u64; 4]>,
    /// Panel keys and bumper switches as the MCU's pins showed them at the
    /// last look, one bit per key or switch, set while pressed. Read only to
    /// emit trace channels 8 and 9; nothing in the run depends on it.
    pub(crate) pins: [u8; 2],
    /// External PG13 driver persists through an MCU reset. None on a standalone bench.
    pub(crate) ap_idle: Option<bool>,
    pub(crate) batch: Vec<VmEvent>,
    pub(crate) resets: Vec<(u64, &'static str)>,
    pub(crate) rx_inactive: usize,
    pub(crate) switches_and_keys: switches_and_keys::SwitchesAndKeys,
    /// The turntable state of the interval being run, set by the board.
    pub(crate) table: Option<lidar::Table>,
    /// The STM32 this bench drives. It belongs to the bench and to the
    /// thread the bench runs on.
    pub(crate) mcu: board::Mcu,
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
        Ok(Self {
            pinout: Arc::new(s50_wiring::pinout::Pinout::resolve(&robot)?),
            #[cfg(any(unix, windows))]
            processor: Default::default(),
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
            next_sample: Default::default(),
            imu_level: Default::default(),
            imu_range_warning: Default::default(),
            samples: Default::default(),
            sample_counts: Default::default(),
            edges: Default::default(),
            events: Default::default(),
            pins: Default::default(),
            ap_idle: Default::default(),
            batch: Default::default(),
            resets: Default::default(),
            rx_inactive: Default::default(),
            switches_and_keys: Default::default(),
            table: Default::default(),
            mcu: Default::default(),
            robot,
        })
    }

    pub(crate) fn boot(opts: &Options, bytes: &[u8], robot: Arc<robot::Robot>) -> Result<Self, String> {
        if bytes.len() < 8 || bytes.len() > FLASH_SIZE as usize {
            return Err("Expected STM32 flash image with reset vectors".into());
        }
        let sp = u32::from_le_bytes(bytes[..4].try_into().unwrap());
        let pc = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
        if !opts.live {
            println!(
                "S50 Cortex-M3 | flash=256 KiB SRAM={} KiB | SP={sp:#010x} reset={pc:#010x}",
                opts.ram_kib
            );
        }
        let mut bench = Self::for_robot(robot)?;
        bench.trace_duty = opts.trace_duty;
        bench.start_mcu(opts, bytes, sp, pc);
        Ok(bench)
    }

    /// Reset the MCU model and load an image. What the model kept across a
    /// re-init when it was process-wide, it still keeps: see `Mcu::init`.
    pub(crate) fn start_mcu(&mut self, opts: &Options, bytes: &[u8], sp: u32, pc: u32) {
        if let Some(board) = &mut self.power {
            board.retain(&self.mcu);
        }
        let mcu = &mut self.mcu;
        mcu.init();
        mcu.sys().p.board_clock(tick::PER_SECOND as u32);
        if opts.imu {
            bosch::enable(mcu.sys());
        }
        if !bytes.is_empty() {
            mcu.rustcpu_init(sp, pc, FLASH_SIZE, 1024 * opts.ram_kib);
            mcu.rustcpu_load(bytes, FLASH); // boot alias shares the main array
        }
        mcu.set_dbg_idcode(0x1001_6414); // synthetic F103 high-density (256 KiB)
        s50_wiring::switches::restore(mcu, &self.pinout, &self.robot, &self.switches_and_keys);
        if let Some(level) = self.ap_idle {
            let idle = self.pinout.application_idle;
            mcu.gpio_set_input(idle.port, idle.pin, level);
        }
        self.connect_power();
    }

    // On the AP link the guest MCU owns its reset pin. Keep virtual time,
    // physical pose, bytes already on the wire and observer counters intact.
    pub(crate) fn system_reset(&mut self, opts: &Options, cause: &'static str) -> Result<(), String> {
        let flags = self.mcu.periph_read(0x4002_1024, 4)
            | (1 << 26)
            | match cause {
                "IWDG" => 1 << 29,
                "WWDG" => 1 << 30,
                _ => 1 << 28,
            };
        #[cfg(any(unix, windows))]
        if let Some(library) = self.processor.as_mut() {
            library.reset()?;
            self.start_mcu(opts, &[], 0, 0);
            return self.finish_reset(flags, cause);
        }
        let flash = self.mcu.rustcpu_mem_read(FLASH, FLASH_SIZE);
        let ram = self.mcu.rustcpu_mem_read(0x2000_0000, opts.ram_kib * 1024);
        let sp = u32::from_le_bytes(flash[..4].try_into().unwrap());
        let pc = u32::from_le_bytes(flash[4..8].try_into().unwrap());
        if !opts.live {
            println!(
                "S50 Cortex-M3 | flash=256 KiB SRAM={} KiB | SP={sp:#010x} reset={pc:#010x}",
                opts.ram_kib
            );
        }
        // An unpopulated charging profile still has an MCU backup domain.
        let bare = self.power.is_none().then(|| self.mcu.sys().p.backup_snapshot());
        let profile = self.mcu.sys().p.flash_profile();
        self.start_mcu(opts, &flash, sp, pc);
        self.mcu.sys().p.restore_flash_profile(profile);
        if let Some(saved) = bare {
            self.mcu.sys().p.restore_backup(self.mcu.sys(), saved);
        }
        self.mcu.rustcpu_load(&ram, 0x2000_0000);
        self.finish_reset(flags, cause)
    }

    pub(crate) fn finish_reset(&mut self, flags: u32, cause: &'static str) -> Result<(), String> {
        self.mcu.rcc_reset_flags(flags);
        if let Some(r) = &mut self.recording { r.reset(self.ticks); }
        self.resets.push((self.ticks, cause));
        self.ready = None;
        self.next_sample = None;
        self.imu_level = false;
        self.samples = 0;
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
                board.sample(&self.mcu, self.ticks, 0.);
                s50_wiring::wall::Wall::for_robot(&self.robot).update(&self.mcu, &self.pinout, Some(board));
            }
        }
        // Apply any physical cap edge before expiring a coincident press.
        s50_wiring::switches::apply(&self.mcu, &self.pinout, self.switches_and_keys.advance(self.ticks));
        self.service.inject(&mut self.mcu, self.pinout.service_console, self.ticks)?;
        if self.next_rx.is_some_and(|at| self.ticks >= at) {
            let link = self.pinout.application_link;
            let b = self.rx.pop_front().unwrap();
            // Consume the wire deadline even when APB is stopped. Keep
            // pre-STOP bytes in DR and the ordinary live wire event below.
            if self.mcu.pwr_mode() >= 2
                || (opts.external
                    && self.mcu.periph_peek(link.base + 12).unwrap_or_default() & 0x2004 != 0x2004)
            {
                self.rx_inactive += 1;
            } else if !self.mcu.uart_rx_byte(link.base, b) {
                return Err(format!("USART{} RX unavailable", link.number));
            }
            self.rx_count += 1;
            self.next_rx = (!self.rx.is_empty()).then_some(self.ticks + CHAR_TICKS);
            if opts.live {
                self.events.push([self.ticks, 3, b.into(), 0]);
            }
        }
        if self.next_sample.is_some_and(|at| self.ticks >= at) {
            self.sample_imu(opts);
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
        let mcu = &self.mcu;
        let keys = if self.ready.is_some() { s50_wiring::switches::pressed_keys(mcu, &self.pinout) } else { 0 };
        let bumpers = s50_wiring::switches::bumpers(mcu, &self.pinout);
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

    pub(crate) fn on_uart(&mut self, port: u8, byte: u8, opts: &Options) -> Result<(), String> {
        let (console, link) = (self.pinout.service_console.number, self.pinout.application_link.number);
        if opts.live && (port == console || port == link) {
            self.events.push([self.ticks, port.into(), byte.into(), 0]);
        }
        if port == console {
            if self.custom_serial || !self.executing_image() { return Ok(()); }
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
                s50_wiring::switches::idle_keys(&self.mcu, &self.pinout);
                if !opts.live {
                    println!(
                        "VTOR={:#010x} HCLK={} Hz",
                        self.mcu.periph_read(0xe000ed08, 4),
                        self.mcu.rcc_clocks_hz()[1]
                    );
                }
                if !opts.external {
                    self.queue_version(self.ticks + tick::PER_MS);
                }
                if opts.imu {
                    self.next_sample = Some(self.ticks + 6 * tick::PER_MS);
                }
            }
        } else if port == link {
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
        self.next_sample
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

    // Keep CLI and desktop on the same board clock, IRQ and DMA paths.
    pub(crate) fn executing_image(&self) -> bool {
        #[cfg(any(unix, windows))]
        if self.processor.is_some() { return false; }
        true
    }

    pub(crate) fn processor_ready(&mut self, opts: &Options) {
        self.ready = Some(self.ticks);
        s50_wiring::switches::idle_keys(&self.mcu, &self.pinout);
        if opts.imu { self.next_sample = Some(self.ticks + 6 * tick::PER_MS); }
    }

    pub(crate) fn serial_enabled(&self) -> bool {
        let link = self.pinout.application_link;
        link.clocked(&self.mcu)
            && self.mcu.periph_peek(link.base + 12).unwrap_or_default() & 0x200c == 0x200c
            && self.mcu.periph_peek(link.base + 8).unwrap_or_default() != 0
    }

    pub(crate) fn advance_batch(&mut self, opts: &Options, end: u64) -> Result<(), String> {
        self.inject(opts)?;
        let deadline = self.deadline(end);
        if self.executing_image() { self.mcu.rustcpu_dma_pump(); }
        let budget = (deadline - self.ticks).min(128) as u32;
        // Only the instruction source changes. The same scheduler still
        // samples the board, advances peripherals and dispatches events.
        #[cfg(any(unix, windows))]
        let done = if let Some(library) = self.processor.as_mut() {
            let ready = library.step(&mut register_library::F103(&self.mcu), tick::PER_SECOND as u32, self.ticks, budget)?;
            if ready && self.ready.is_none() {
                if !self.serial_enabled() {
                    return Err("processor declared ready with USART2 disabled".into());
                }
                self.processor_ready(opts);
            }
            budget
        } else { self.mcu.board_step(budget) };
        #[cfg(not(any(unix, windows)))]
        let done = self.mcu.board_step(budget);
        let flags = self.mcu.process_batch(done);
        if self.executing_image() { self.mcu.rustcpu_dma_pump(); }
        self.ticks += u64::from(done);
        if self.custom_serial && self.ready.is_none() && self.serial_enabled() {
            self.processor_ready(opts);
        }
        let mut batch = std::mem::take(&mut self.batch);
        self.mcu.take_events_into(&mut batch);
        // The core shares a stop bit between AIRCR.SYSRESETREQ and the
        // two watchdogs. Only a watchdog emits a matching peripheral event.
        let mut reset = "SYSRESETREQ";
        let mut spi2 = false;
        for event in batch.drain(..) {
            match event {
                VmEvent::WdogReset { which: 1 } => reset = "IWDG",
                VmEvent::WdogReset { which: 2 } => reset = "WWDG",
                VmEvent::UartTx { usart, byte } => self.on_uart(usart, byte, opts)?,
                VmEvent::ExtiEdge { line }
                    if u32::from(line) == self.pinout.imu_ready.pin && (opts.live || self.ready.is_some()) => {
                    self.edges += 1
                }
                VmEvent::SpiTransfer {
                    channel: 2,
                    tx,
                    rx,
                    stamp,
                } => {
                    spi2 = true;
                    if !opts.live { continue; }
                    for (mosi, miso) in tx.into_iter().zip(rx) {
                        self.events.push([stamp, 4, mosi.into(), miso.into()]);
                    }
                }
                _ => {}
            }
        }
        self.batch = batch;
        if spi2 { self.imu_transaction(opts); }
        if self.executing_image() && reset == "IWDG" {
            if let Some(expiry) = self.mcu.sys().take_iwdg_diag() {
                use std::io::Write;
                let regs = self.mcu.rustcpu_regs();
                let (lr, xpsr, primask, ipsr) = (regs[14], regs[16], regs[17], regs[19]);
                let basepri = self.mcu.live_regs()[22];
                // Peek ICSR once, without acknowledging either exception.
                // An unsupported peek is unknown, not a clear pending bit.
                let icsr = self.mcu.periph_peek(0xe000_ed04);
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
                    self.mcu.rcc_clocks_hz()[1],
                    self.mcu.periph_peek(self.pinout.application_link.base + 12),
                    self.tx_count,
                    self.rx_count,
                    self.rx.len(),
                    self.rx_inactive,
                );
            }
        }
        if self.executing_image() {
            let fault = self.mcu.rustcpu_fault();
            if !fault.is_empty() {
                return Err(format!("CPU fault {fault:x?}"));
            }
        }
        if flags & 0x80000000 != 0 {
            if opts.external {
                return self.system_reset(opts, reset);
            }
            return Err(format!("MCU reset {reset}"));
        }
        if done == 0 {
            return Err("CPU stopped".into());
        }
        if opts.live && self.ram_failure {
            return Err("RAM Test Failure".into());
        }
        Ok(())
    }

    pub(crate) fn run(&mut self, opts: &Options) -> Result<(), String> {
        let mut progress = 0;
        loop {
            if opts.trace && self.ticks >= progress {
                eprintln!(
                    "t={} pc={:08x} uart1={} uart2={}",
                    self.ticks,
                    self.mcu.rustcpu_pc(),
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
            if self.version && (!opts.imu || self.samples == 4) {
                if opts.ram_kib == 48 {
                    return Err("expected 48 KiB RAM failure was absent".into());
                }
                if opts.imu {
                    let stats = bosch::stats(self.mcu.sys());
                    println!(
                        "SPI2 id_reads={} status_reads={} EXTI15={} data_bytes={:?}",
                        stats.id_reads, stats.status_reads, self.edges, self.sample_counts
                    );
                    if stats.id_reads == 0 || self.edges != 2 || self.sample_counts != [0, 12, 24] {
                        return Err("unexpected DRDY or SPI2 transfer sequence".into());
                    }
                    println!("IMU_TRANSFER_OK");
                }
                return Ok(());
            }
        }
    }
}

#[cfg(test)]
mod tests;
