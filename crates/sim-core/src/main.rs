// SPDX-License-Identifier: Apache-2.0
// S50 bench. One emulated MCU per process, no device access.
mod beacon;
mod button;
#[cfg(test)]
mod clean_bench;
#[cfg(test)]
mod switch_bench;
#[cfg(test)]
mod wheel_bench;
mod contact;
mod disturb;
mod dock;
mod dynamics;
mod encoder;
// Sessions behind the shared contract; desktop targets with a board runtime.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub mod host;
mod imu;
mod lidar;
mod live;
mod motion;
#[cfg(any(unix, windows))]
pub mod nodes;
mod motors;
mod panel;
mod service;
mod physics;
pub mod physics_history;
mod power;
mod robot;
pub mod robot_live;
mod scene;
mod ground;
mod mesh_scene;
mod surface;
mod soft;
mod soft_view;
pub mod truth;
mod telemetry;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod native_bridge;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod r16;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod r16_maps;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod r16_peer;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod r16_worker;
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
mod replay;
pub mod session;
mod sil;
mod sil_codec;
mod sil_link;
pub mod sil_tape;
mod sil_tape_rec;
mod sense;
#[cfg(any(unix, windows))]
mod sil_board;
mod sil_contract;

/// Portable synthetic driver transport for native sessions.
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub mod sil_stream {
    pub use crate::sil::native::{run_direct, run_direct_at};
    pub use crate::sil_contract::{Actuation, Ray, Sensors, stream::*};
}
#[cfg(any(target_os = "macos", target_os = "linux", windows))]
pub mod slam_record;
pub mod slam;

use s50_protocol::{Decoder, VERSION_REQUEST};
use s50_stm32::{self as board, peripherals::bosch, system::VmEvent};
use std::{env, path::PathBuf, process::ExitCode};

const FLASH: u32 = 0x0800_0000;
const FLASH_SIZE: u32 = 256 * 1024;
const USART2: u32 = 0x4000_4400;
const READY: &[u8] = b"Rockrobo board initialization has finished";
const RAM_FAILURE: &[u8] = b"RAM Test Failure";
// Model time in nominal 72 MHz board ticks. CPU accounting is approximate.
const MS: u64 = 72_000;
const CHAR_TICKS: u64 = 10 * MS * 1000 / 1_152_000;
const VERSION_BURST: usize = 4 * VERSION_REQUEST.len();

struct Options {
    external: bool,
    image: PathBuf,
    ram_kib: u32,
    end: u64,
    imu: bool,
    trace: bool,
    /// Trace the duty applied to each physics span (`--trace-duty`).
    trace_duty: bool,
    live: bool,
}

impl Options {
    fn parse() -> Result<Option<Self>, String> {
        let mut args = env::args().skip(1);
        let mut ram_kib = 64;
        let mut end = 180_000_000;
        let mut image = env::var_os("S50_FIRMWARE");
        let mut trace = false;
        let mut imu = false;
        let mut live = false;
        let mut external = false;
        while let Some(arg) = args.next() {
            match arg.as_str() {
                "--sram" => {
                    ram_kib = args
                        .next()
                        .and_then(|s| s.parse().ok())
                        .filter(|n| matches!(n, 48 | 64))
                        .ok_or("--sram 48|64")?
                }
                "--ticks" => {
                    end = args
                        .next()
                        .and_then(|s| s.parse().ok())
                        .ok_or("--ticks N")?
                }
                "--firmware" => image = Some(args.next().ok_or("--firmware FILE")?.into()),
                "--trace" => trace = true,
                "--imu" => imu = true,
                "--live" => live = true,
                "--external" => external = true,
                // The model is chosen once per process by robot::active().
                "--robot" => {
                    let value = args.next().ok_or("--robot ID|FILE")?;
                    robot::resolve_value(&value)?;
                }
                "--help" | "-h" => {
                    println!(
                        "s50 [--live] [--firmware FILE] [--robot ID|FILE] [--sram 48|64] [--imu] [--ticks N] [--trace]\n\
                        --robot ID|FILE: robot model, also S50_ROBOT (the option wins). Default: the built-in Roborock S50. {}\n\
                        --live: state, step N, version, drive MPS RAD_S, lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH], lds-bumper MS, bin in|out, quit. Bosch is enabled.\n\
                        lds-bumper MS: assert PD0 (spring-suspended LDS top-turret contact, active-low) for MS virtual ms; firmware emits TLV 0x25.\n\
                        --live --firmware -: stdin starts with a u32 LE length and the firmware bytes.\n\
                        --live --external: use rx HEX for AP bytes instead of the synthetic controller.\n\
                        64 KiB: boot and request MCU version, optionally exercise SPI2 via PA15.\n\
                        48 KiB: negative control, expects OEM RAM Test Failure.\n\
                        FILE defaults to S50_FIRMWARE. No Linux guest or device access.",
                        robot::RULE
                    );
                    return Ok(None);
                }
                _ => return Err(format!("unknown option {arg}")),
            }
        }
        if external && !live {
            return Err("--external requires --live".into());
        }
        let image = image
            .or_else(|| live.then(Default::default))
            .ok_or("Set S50_FIRMWARE or pass --firmware FILE")?
            .into();
        Ok(Some(Self {
            external,
            image,
            ram_kib,
            end,
            imu: imu || live,
            trace,
            trace_duty: false,
            live,
        }))
    }
}

#[derive(Default)]
struct Bench {
    robot: robot::BoardRobot,
    #[cfg(any(unix, windows))]
    processor: Option<nodes::Node>,
    custom_serial: bool,
    recording: Option<telemetry::Recorder>,
    ticks: u64,
    console: Vec<u8>,
    wire: Decoder,
    tx_count: usize,
    rx_count: usize,
    version: bool,
    replies: u64,
    ram_failure: bool,
    ready: Option<u64>,
    next_rx: Option<u64>,
    service: service::Terminal,
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    next_panel: u64,
    rx: std::collections::VecDeque<u8>,
    motion: Option<motion::Motion>,
    power: Option<dock::Board>,
    /// Whether the motion this bench starts traces the duty of each span.
    trace_duty: bool,
    lidar: Option<lidar::Lidar>,
    physics: Option<physics::PhysicsHandle>,
    /// Route the standalone MCU bench's viewer samples separately from the robot.
    standalone_bench: bool,
    next_sample: Option<u64>,
    imu_level: bool,
    imu_range_warning: bool,
    samples: usize,
    sample_counts: Vec<u64>,
    edges: usize,
    events: Vec<[u64; 4]>,
    /// Panel keys and bumper switches as the MCU's pins showed them at the
    /// last look, one bit per key or switch, set while pressed. Read only to
    /// emit trace channels 8 and 9; nothing in the run depends on it.
    pins: [u8; 2],
    /// External PG13 driver persists through an MCU reset. None on a standalone bench.
    ap_idle: Option<bool>,
    batch: Vec<VmEvent>,
    resets: Vec<(u64, &'static str)>,
    rx_inactive: usize,
    button: button::Button,
    /// The turntable state of the interval being run, set by the board.
    pub table: Option<lidar::Table>,
    /// The STM32 this bench drives. It belongs to the bench and to the
    /// thread the bench runs on.
    mcu: board::Mcu,
}

impl Bench {
    fn load(opts: &Options) -> Result<Self, String> {
        if opts.image.as_os_str().is_empty() {
            return Err("Set S50_FIRMWARE or pass --firmware FILE".into());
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
        Self::boot(opts, &bytes)
    }

    fn boot(opts: &Options, bytes: &[u8]) -> Result<Self, String> {
        Self::boot_for(opts, bytes, Default::default())
    }

    fn for_robot(robot: robot::BoardRobot) -> Self {
        let mut bench = Self { robot, ..Self::default() };
        bench.button.robot = bench.robot.clone();
        bench
    }

    fn boot_for(opts: &Options, bytes: &[u8], robot: robot::BoardRobot) -> Result<Self, String> {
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
        let mut bench = Self::for_robot(robot);
        bench.trace_duty = opts.trace_duty;
        bench.start_mcu(opts, bytes, sp, pc);
        Ok(bench)
    }

    /// Reset the MCU model and load an image. What the model kept across a
    /// re-init when it was process-wide, it still keeps: see `Mcu::init`.
    fn start_mcu(&mut self, opts: &Options, bytes: &[u8], sp: u32, pc: u32) {
        if let Some(board) = &mut self.power {
            board.retain(&self.mcu);
        }
        let mcu = &mut self.mcu;
        mcu.init();
        mcu.sys().p.board_clock((MS * 1000) as u32);
        if opts.imu {
            bosch::enable(mcu.sys());
        }
        if !bytes.is_empty() {
            mcu.rustcpu_init(sp, pc, FLASH_SIZE, 1024 * opts.ram_kib);
            mcu.rustcpu_load(bytes, FLASH); // boot alias shares the main array
        }
        mcu.set_dbg_idcode(0x1001_6414); // synthetic F103 high-density (256 KiB)
        self.button.restore(mcu);
        if let Some(level) = self.ap_idle {
            mcu.gpio_set_input(0, 12, level);
        }
        self.connect_power();
    }

    // On the AP link the guest MCU owns its reset pin. Keep virtual time,
    // physical pose, bytes already on the wire and observer counters intact.
    fn system_reset(&mut self, opts: &Options, cause: &'static str) -> Result<(), String> {
        let flags = self.mcu.periph_read(0x4002_1024, 4)
            | (1 << 26)
            | match cause {
                "IWDG" => 1 << 29,
                "WWDG" => 1 << 30,
                _ => 1 << 28,
            };
        #[cfg(any(unix, windows))]
        if let Some(node) = self.processor.as_mut() {
            node.reset()?;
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

    fn finish_reset(&mut self, flags: u32, cause: &'static str) -> Result<(), String> {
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

    fn queue_version(&mut self, at: u64) {
        self.enqueue(at, VERSION_REQUEST.into_iter().cycle().take(VERSION_BURST));
    }
    fn enqueue(&mut self, at: u64, bytes: impl IntoIterator<Item = u8>) {
        self.next_rx.get_or_insert(at);
        self.rx.extend(bytes);
    }

    fn inject(&mut self, opts: &Options) -> Result<(), String> {
        if self.motion.is_some() {
            self.advance_motion(opts.external);
        } else if let Some(board) = &mut self.power {
            if self.ticks >= board.next_sample() {
                board.sample(&self.mcu, self.ticks, 0.);
                motion::Wall::for_robot(&self.robot).update(&self.mcu, Some(board));
            }
        }
        // Apply any physical cap edge before expiring a coincident press.
        self.button.advance(&self.mcu, self.ticks);
        self.service.inject(&mut self.mcu, self.ticks)?;
        if self.next_rx.is_some_and(|at| self.ticks >= at) {
            let b = self.rx.pop_front().unwrap();
            // Consume the wire deadline even when APB is stopped. Keep
            // pre-STOP bytes in DR and the ordinary live wire event below.
            if self.mcu.pwr_mode() >= 2
                || (opts.external
                    && self.mcu.periph_peek(USART2 + 12).unwrap_or_default() & 0x2004 != 0x2004)
            {
                self.rx_inactive += 1;
            } else if !self.mcu.uart_rx_byte(USART2, b) {
                return Err("USART2 RX unavailable".into());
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
    fn watch_pins(&mut self) {
        let mcu = &self.mcu;
        let keys = if self.ready.is_some() {
            button::KEY_PINS
                .iter()
                .enumerate()
                .fold(0u8, |m, (i, &(port, pin))| m | u8::from(!mcu.gpio_read_input(port, pin)) << i)
        } else {
            0
        };
        let bumpers = [8, 10]
            .iter()
            .enumerate()
            .fold(0u8, |m, (i, &pin)| m | u8::from(mcu.gpio_read_input(3, pin)) << i);
        if let (Some(rec), Some(m)) = (&mut self.recording, &self.motion) {
            // Use applied levels only, including encoder transitions between
            // two physics boundaries. Several edges can share the same tick.
            let mut bits = u32::from(keys) | (u32::from(bumpers) << 3)
                | (u32::from(self.button.cap()) << 9) | (u32::from(self.button.bin_removed) << 10)
                | (u32::from(m.inputs.cliff()) << 12);
            for side in 0..2 {
                bits |= u32::from(m.levels[side]) << (5 + side);
                bits |= u32::from(self.button.lifted[side]) << (7 + side);
            }
            if let Some(board) = &self.power {
                bits |= u32::from(board.seated) << 11;
                bits |= robot_live::dock_flags(board.ir.masks) & 0x0fff_0000;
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

    fn on_uart(&mut self, port: u8, byte: u8, opts: &Options) -> Result<(), String> {
        if opts.live && matches!(port, 1 | 2) {
            self.events.push([self.ticks, port.into(), byte.into(), 0]);
        }
        if port == 1 {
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
        button::Button::idle_keys(&self.mcu);
                if !opts.live {
                    println!(
                        "VTOR={:#010x} HCLK={} Hz",
                        self.mcu.periph_read(0xe000ed08, 4),
                        self.mcu.rcc_clocks_hz()[1]
                    );
                }
                if !opts.external {
                    self.queue_version(self.ticks + MS);
                }
                if opts.imu {
                    self.next_sample = Some(self.ticks + 6 * MS);
                }
            }
        } else if port == 2 {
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
                            (&mut self.motion, s50_protocol::Tlv7::decode(tlv.value))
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
    fn deadline(&self, end: u64) -> u64 {
        self.next_sample
            .into_iter()
            .chain(self.next_rx)
            .chain(self.service.deadline())
            .chain(self.button.release_at)
            .chain(self.motion.as_ref().and_then(|m| m.next))
            .chain(self.power.as_ref().and_then(|b| b.ir.next))
            .chain(self.power.as_ref().filter(|_| self.motion.is_none()).map(dock::Board::next_sample))
            .chain(self.motion.as_ref().and_then(|m| m.pending.front().map(|e| e.tick)))
            .fold(end, u64::min)
    }

    // Keep CLI and desktop on the same board clock, IRQ and DMA paths.
    fn executing_image(&self) -> bool {
        #[cfg(any(unix, windows))]
        if self.processor.is_some() { return false; }
        true
    }

    fn processor_ready(&mut self, opts: &Options) {
        self.ready = Some(self.ticks);
        button::Button::idle_keys(&self.mcu);
        if opts.imu { self.next_sample = Some(self.ticks + 6 * MS); }
    }

    fn serial_enabled(&self) -> bool {
        self.mcu.periph_peek(0x4002_101c).unwrap_or_default() & (1 << 17) != 0
            && self.mcu.periph_peek(USART2 + 12).unwrap_or_default() & 0x200c == 0x200c
            && self.mcu.periph_peek(USART2 + 8).unwrap_or_default() != 0
    }

    fn advance_batch(&mut self, opts: &Options, end: u64) -> Result<(), String> {
        self.inject(opts)?;
        let deadline = self.deadline(end);
        if self.executing_image() { self.mcu.rustcpu_dma_pump(); }
        let budget = (deadline - self.ticks).min(128) as u32;
        // Only the instruction source changes. The same scheduler still
        // samples the board, advances peripherals and dispatches events.
        #[cfg(any(unix, windows))]
        let done = if let Some(node) = self.processor.as_mut() {
            let ready = node.step(&mut nodes::F103(&self.mcu), 72_000_000, self.ticks, budget)?;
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
                VmEvent::ExtiEdge { line: 15 } if opts.live || self.ready.is_some() => {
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
                    "S50_IWDG_DIAG {expiry} bench_tick={} pc={:#010x} lr={lr:#010x} \
                     xpsr={xpsr:#010x} exception={ipsr} ipsr={ipsr} primask={primask:#x} \
                     basepri={basepri:#x} systick_pending={systick_pending:?} \
                     pendsv_pending={pendsv_pending:?} bench_hclk_hz={} \
                     uart2_cr1={:x?} tx={} rx={} rx_pending={} rx_inactive={}",
                    self.ticks,
                    regs[15],
                    self.mcu.rcc_clocks_hz()[1],
                    self.mcu.periph_peek(USART2 + 12),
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

    fn run(&mut self, opts: &Options) -> Result<(), String> {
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

fn probe() -> Result<(), String> {
    let Some(opts) = Options::parse()? else {
        return Ok(());
    };
    if opts.live {
        return live::serve(&opts).map_err(|e| e.to_string());
    }
    let mut bench = Bench::load(&opts)?;
    if let Err(e) = bench.run(&opts) {
        if opts.trace {
            eprintln!("registers={:x?}", bench.mcu.rustcpu_regs());
            for a in [
                0xe000ed08, 0xe000ed20, 0xe000e014, 0x4000440c, 0x40004414, 0x40021000, 0x40021004,
                0x40001000, 0x40001028, 0x4000102c, 0x4002006c, 0x40020070, 0x40020080, 0x40020084,
                0x40010400, 0x40010408, 0x40010414,
            ] {
                eprintln!("{a:08x} {:08x}", bench.mcu.periph_read(a, 4))
            }
        }
        return Err(format!("t={} pc={:#010x}: {e}", bench.ticks, bench.mcu.rustcpu_pc()));
    }
    Ok(())
}

fn run_mcu() -> ExitCode {
    match probe() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

fn main() -> std::process::ExitCode {
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    if std::env::args_os().any(|arg| arg == "--r16-native") {
        return match native_bridge::cli() {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("R16_NATIVE_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    #[cfg(any(target_os = "macos", target_os = "linux", windows))]
    if std::env::args_os().any(|arg| arg == "--replay-duty") {
        return match replay::cli() {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(err) => {
                eprintln!("REPLAY_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    if std::env::args_os().any(|arg| arg == "--sil") {
        return match sil::run() {
            Ok(()) => ExitCode::SUCCESS,
            Err(err) => {
                eprintln!("SIL_ERROR {err}");
                ExitCode::FAILURE
            }
        };
    }
    let handle = match std::thread::Builder::new()
        .name("s50-stm32".to_string())
        .spawn(run_mcu)
    {
        Ok(handle) => handle,
        Err(err) => {
            eprintln!("error: failed to spawn s50-stm32 thread: {err}");
            return std::process::ExitCode::FAILURE;
        }
    };

    match handle.join() {
        Ok(code) => code,
        Err(_) => {
            eprintln!("error: s50-stm32 thread panicked");
            std::process::ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bench() -> Bench {
        let mut bench = Bench::default();
        bench.mcu.init();
        bench
    }

    #[test]
    fn warm_resets_preserve_only_this_boards_completed_flash_writes() {
        let opts = Options {
            external: true, image: Default::default(), ram_kib: 64, end: 0,
            imu: false, trace: false, trace_duty: false, live: true,
        };
        // Synthetic image. STRH r1,[r0] is the only instruction we run.
        let mut image = vec![0xff; 0x8100];
        image[0..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
        image[4..8].copy_from_slice(&(FLASH + 9).to_le_bytes());
        image[8..10].copy_from_slice(&0x8001u16.to_le_bytes());
        image[0x7000] = 0x12;
        image[0x8000] = 0x34;
        let mut b = Bench::boot(&opts, &image).unwrap();
        let other = Bench::boot(&opts, &image).unwrap();
        let regs = 0x4002_2000;
        let m = &mut b.mcu;
        let mut profile = m.sys().p.flash_profile();
        profile.options[4] = 0x807f; // protect 0x7000..0x7fff
        profile.synthetic_uid = [9, 8, 7];
        m.sys().p.restore_flash_profile(profile);
        for key in [0x4567_0123, 0xcdef_89ab] { m.periph_write(regs + 4, 4, key); }
        m.periph_write(regs + 16, 4, 1);
        m.rustcpu_set_reg(0, FLASH + 0x3e800);
        m.rustcpu_set_reg(1, 0x1234);
        let done = m.board_step(1);
        assert_eq!(done, 1);
        m.process_batch(done);
        m.step_batch(3_779);
        b.ticks += 3_780;
        for cause in ["SYSRESETREQ", "IWDG", "WWDG"] {
            b.system_reset(&opts, cause).unwrap();
            let m = &b.mcu;
            assert_eq!(m.periph_read(regs + 16, 4), 128);
            assert_eq!(m.periph_read(regs + 32, 4), 0xffff_ff7f);
            assert_eq!(m.rustcpu_mem_read(0x1fff_f7e8, 4), 9u32.to_le_bytes());
            assert_eq!(m.rustcpu_mem_read(0x7000, 1), [0x12]);
            assert_eq!(m.rustcpu_mem_read(FLASH + 0x8000, 1), [0x34]);
            assert_eq!(m.rustcpu_mem_read(FLASH + 0x3e800, 2), 0x1234u16.to_le_bytes());
        }
        let fresh = Bench::boot(&opts, &image).unwrap();
        for m in [&other.mcu, &fresh.mcu] {
            assert_eq!(m.rustcpu_mem_read(FLASH + 0x3e800, 2), [0xff; 2]);
            assert_eq!(m.periph_read(regs + 32, 4), u32::MAX);
            assert_ne!(m.rustcpu_mem_read(0x1fff_f7e8, 4), 9u32.to_le_bytes());
        }
    }

    #[test]
    fn backup_tests_software_and_watchdog_reset_relock_the_backed_calendar() {
        let opts = Options {
            external: true, image: Default::default(), ram_kib: 64, end: 0,
            imu: false, trace: false, trace_duty: false, live: true,
        };
        // A synthetic vector table suffices. No image or instruction fetch.
        let vectors = [0x2001_0000u32.to_le_bytes(), (FLASH + 9).to_le_bytes()].concat();
        let mut b = Bench::boot(&opts, &vectors).unwrap();
        let csr = 0x4002_1024;
        for (cause, flag) in [("SYSRESETREQ", 28), ("IWDG", 29), ("WWDG", 30)] {
            let m = &b.mcu;
            m.periph_write(csr, 4, 1 << 24); // acknowledge previous flags
            m.periph_write(0x4002_101c, 4, 3 << 27);
            m.periph_write(0x420e_0020, 4, 1);
            m.periph_write(0x4000_6c0c, 2, 0x100 + flag);
            m.periph_write(0x4000_2800, 2, 2);
            m.step_batch(10_000_000);
            let div = m.periph_read(0x4000_2814, 2);
            b.ticks += 10_000_000;
            b.system_reset(&opts, cause).unwrap();
            let m = &b.mcu;
            assert_eq!(m.periph_read(csr, 4) >> 26, 1 | (1 << (flag - 26)));
            assert_eq!(m.periph_read(0x4000_7000, 4) & (1 << 8), 0);
            m.periph_write(0x4000_6c0c, 2, 0xffff);
            assert_eq!(m.periph_read(0x4000_6c0c, 2), 0x100 + flag);
            assert_eq!(m.periph_read(0x4000_2814, 2), div);
            assert_eq!(m.periph_read(0x4000_2800, 2), 0);
            assert_eq!(m.rustcpu_regs()[17], 0);
        }
    }

    fn pin_events(bench: &Bench, channel: u64) -> Vec<[u64; 4]> {
        bench.events.iter().copied().filter(|e| e[1] == channel).collect()
    }

    #[test]
    fn panel_keys_trace_as_a_mask_of_the_pressed_keys() {
        let mut bench = bench();
        bench.ready = Some(1);
        button::Button::idle_keys(&bench.mcu);
        bench.ticks = 10;
        bench.watch_pins();
        assert!(pin_events(&bench, 8).is_empty(), "idle keys are not pressed");

        bench.ticks = 20;
        bench.button.press_key(&bench.mcu, 0, 20, 250);
        bench.watch_pins();
        bench.watch_pins(); // no change, no event
        bench.ticks = 21;
        bench.button.press_key(&bench.mcu, 2, 21, 250);
        bench.watch_pins();
        bench.ticks = 20 + 250 * MS;
        bench.button.advance(&bench.mcu, bench.ticks);
        bench.watch_pins();
        bench.ticks += 2 * MS;
        bench.button.advance(&bench.mcu, bench.ticks);
        bench.watch_pins();
        assert_eq!(
            pin_events(&bench, 8),
            [[20, 8, 1, 0], [21, 8, 5, 0], [20 + 250 * MS, 8, 4, 0], [20 + 252 * MS, 8, 0, 0]]
        );
    }

    #[test]
    fn keys_count_as_released_until_the_board_is_ready() {
        let mut bench = bench();
        // After a reset the pins read low until `idle_keys`: not a press.
        bench.watch_pins();
        assert!(pin_events(&bench, 8).is_empty());
    }

    #[test]
    fn bumper_switches_trace_as_a_mask_with_left_in_bit_0() {
        let mut bench = bench();
        bench.watch_pins();
        assert!(pin_events(&bench, 9).is_empty());
        for (tick, pin, closed) in [(5, 10, true), (6, 8, true), (7, 10, false), (9, 8, false)] {
            bench.ticks = tick;
            bench.mcu.gpio_set_input(3, pin, closed);
            bench.watch_pins();
        }
        assert_eq!(
            pin_events(&bench, 9),
            [[5, 9, 2, 0], [6, 9, 3, 0], [7, 9, 1, 0], [9, 9, 0, 0]]
        );
    }
}
