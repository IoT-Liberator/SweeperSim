// SPDX-License-Identifier: Apache-2.0
//! The STM32F103 behind [`Processor`]: the emulated core running a flash
//! image, or library firmware that drives the same peripherals.

use sweepersim_error::Error;
mod circuits;
mod outputs;
mod place;

use circuits::Circuits;
pub(crate) use circuits::VDDA;
use outputs::peek;
use place::Place;
pub(crate) use place::{pin_of, point, resources, serial_base, serial_number, timer_channel};

use super::{Happened, Point, PointKind, Processor, ResetCause, Value};
use crate::{
    library_runner::register_library::{PeripheralBus, RegisterLibrary},
    tick,
};
use cortexsim_core::{cpu::StillRounds, peripherals::rtc::BackupDomain, system::VmEvent, Mcu};
use std::borrow::Cow;

pub(crate) const FLASH: u32 = 0x0800_0000;
pub(crate) const FLASH_SIZE: u32 = 256 * 1024;
const RAM: u32 = 0x2000_0000;
/// The RAM of a chip that is booted, unless its caller says otherwise.
pub(crate) const RAM_KIB: u32 = 64;
pub(crate) const CORE: &str = "Cortex-M3";

/// What a view of a board names of this chip, `link` being the serial port to
/// the other processor, under the words the apps ask by; nothing where `chip`
/// is not one of this family.
pub(crate) fn board_names(chip: &str, link: Option<&str>) -> Vec<(&'static str, String)> {
    if !chip.starts_with("STM32F103") {
        return Vec::new();
    }
    let mut names = vec![
        ("clock", (tick::PER_SECOND / 1_000_000).to_string()),
        ("mcu_core", CORE.into()),
        ("mcu_flash_kib", (FLASH_SIZE / 1024).to_string()),
        ("mcu_ram_kib", RAM_KIB.to_string()),
    ];
    // DMA1 serves USART2 with its channels 6 and 7.
    if link == Some("USART2") {
        names.extend([
            ("link_dma", "DMA".into()),
            ("link_rx", "CH6".into()),
            ("link_tx", "CH7".into()),
        ]);
    }
    names
}

/// One emulated STM32F103VC. It belongs to the thread that made it.
pub(crate) struct F103 {
    /// The chip itself, for diagnostics and for the circuits beside it.
    pub(crate) mcu: Mcu,
    /// Library firmware in place of the CPU.
    pub(crate) library: Option<RegisterLibrary>,
    ram_kib: u32,
    circuits: Circuits,
    /// Cycles the analog inputs take to settle, where the board says.
    analog_settling: Option<u32>,
    now: u64,
    until: u64,
    events: Vec<VmEvent>,
    /// What the chip's circuits have to tell, until the next slice ends.
    notice: Option<&'static str>,
}

impl Default for F103 {
    fn default() -> Self {
        Self {
            mcu: Mcu::default(),
            library: None,
            ram_kib: RAM_KIB,
            circuits: Circuits::default(),
            analog_settling: None,
            now: 0,
            until: 0,
            events: Vec::new(),
            notice: None,
        }
    }
}

impl F103 {
    /// Power the chip with `flash`, empty for library firmware. Also the
    /// start of a new program: see [`Mcu::init`] for what stays.
    pub(crate) fn boot(&mut self, flash: &[u8], ram_kib: u32) {
        self.ram_kib = ram_kib;
        self.power_on(flash);
    }

    fn power_on(&mut self, flash: &[u8]) {
        let mcu = &mut self.mcu;
        mcu.init();
        mcu.sys().p.board_clock(tick::PER_SECOND as u32);
        if let Some(cycles) = self.analog_settling {
            mcu.adc_set_rc_tau(cycles);
        }
        if !flash.is_empty() {
            let word = |at: usize| u32::from_le_bytes(flash[at..at + 4].try_into().unwrap());
            mcu.rustcpu_init(word(0), word(4), FLASH_SIZE, 1024 * self.ram_kib);
            // The boot alias shares the main array.
            mcu.rustcpu_load(flash, FLASH);
            // Firmware that waits goes round a loop that changes nothing, in an
            // S50 nine instructions of ten. The run is the same without them.
            mcu.rustcpu_still(StillRounds::Skip);
        }
        mcu.set_dbg_idcode(0x1001_6414); // synthetic F103 high-density (256 KiB)
        self.power_circuits();
    }

    /// The board's time constant at the analog inputs, in converter cycles.
    pub(crate) fn set_analog_settling(&mut self, cycles: u32) {
        self.analog_settling = Some(cycles);
        self.mcu.adc_set_rc_tau(cycles);
    }

    /// The backup domain as the board's own supply has kept it. It stays
    /// through the chip's resets.
    pub(crate) fn keep_backup(&mut self, saved: BackupDomain) {
        self.mcu.sys().p.restore_backup(self.mcu.sys(), saved);
    }

    /// Let time pass for a board test that runs no CPU.
    #[cfg(test)]
    pub(crate) fn skip_to(&mut self, tick: u64) {
        self.now = tick;
    }

    /// Whether the emulated core runs an image.
    pub(crate) fn runs_image(&self) -> bool {
        self.library.is_none()
    }
}

impl Processor for F103 {
    fn point(&self, name: &str, kind: PointKind) -> Result<Point, Error> {
        match kind {
            PointKind::Circuit => self.circuit_point(name),
            _ => point(name, kind),
        }
    }

    fn now(&self) -> u64 {
        self.now
    }

    fn begin(&mut self, until: u64) -> Result<u64, Error> {
        self.until = until;
        self.advance_circuits();
        Ok(self.now)
    }

    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, Error> {
        out.extend(self.notice.take().map(|line| Happened::Notice {
            line: line.into(),
            ends: None,
        }));
        if self.until <= self.now {
            return Ok(self.now);
        }
        let budget = (self.until - self.now).min(u64::from(u32::MAX)) as u32;
        let mut failed = None;
        if self.runs_image() {
            self.mcu.rustcpu_dma_pump();
        }
        // Only the instruction source changes: the peripherals advance and
        // events leave the same way.
        let done = if let Some(node) = self.library.as_mut() {
            match node.step(
                &mut Registers(&self.mcu),
                tick::PER_SECOND as u32,
                self.now,
                budget,
            ) {
                Ok(ready) => {
                    if ready {
                        out.push(Happened::Ready);
                    }
                    budget
                }
                // What its writes already caused still leaves.
                Err(error) => {
                    failed = Some(error);
                    0
                }
            }
        } else {
            self.mcu.board_step(budget)
        };
        let flags = self.mcu.process_batch(done);
        if self.runs_image() {
            self.mcu.rustcpu_dma_pump();
        }
        self.now += u64::from(done);
        let mut events = std::mem::take(&mut self.events);
        self.mcu.take_events_into(&mut events);
        let mut transfers = [false; 4];
        // The core shares a stop bit between AIRCR.SYSRESETREQ and the
        // two watchdogs. Only a watchdog emits a matching peripheral event.
        let mut cause = ResetCause::Software;
        for event in events.drain(..) {
            match event {
                VmEvent::WdogReset { which: 1 } => cause = ResetCause::Watchdog,
                VmEvent::WdogReset { which: 2 } => cause = ResetCause::WindowWatchdog,
                VmEvent::UartTx { usart, byte } => out.push(Happened::Byte {
                    at: self.now,
                    port: Place::Serial(usart).point(),
                    byte,
                }),
                VmEvent::ExtiEdge { line } => self.count_edge(line),
                VmEvent::SpiTransfer {
                    channel,
                    tx,
                    rx,
                    stamp,
                } => {
                    transfers[usize::from(channel).min(3)] = true;
                    out.push(Happened::Transfer {
                        since_reset: stamp,
                        bus: channel,
                        sent: tx,
                        received: rx,
                    })
                }
                _ => {}
            }
        }
        self.events = events;
        for (bus, used) in transfers.into_iter().enumerate() {
            if used {
                self.after_transfer(bus as u8);
            }
        }
        let reset = flags & 0x8000_0000 != 0;
        if reset {
            out.push(Happened::Reset { cause });
        }
        if self.runs_image() {
            let fault = self.mcu.rustcpu_fault();
            if !fault.is_empty() {
                return Err(Error::fault(format!("CPU fault {fault:x?}")));
            }
        }
        if let Some(error) = failed {
            return Err(error);
        }
        if done == 0 && !reset {
            return Err(Error::fault("CPU stopped"));
        }
        Ok(self.now)
    }

    /// The reset the firmware or a watchdog asked for: flash, SRAM, the
    /// backup domain and the chip's time stay.
    fn reset(&mut self, cause: ResetCause) -> Result<(), Error> {
        let flags = self.mcu.periph_read(0x4002_1024, 4)
            | (1 << 26)
            | match cause {
                ResetCause::Watchdog => 1 << 29,
                ResetCause::WindowWatchdog => 1 << 30,
                ResetCause::Software => 1 << 28,
            };
        let backup = self.mcu.sys().p.backup_snapshot();
        if let Some(node) = self.library.as_mut() {
            node.reset()?;
            self.power_on(&[]);
            self.mcu.sys().p.restore_backup(self.mcu.sys(), backup);
        } else {
            let flash = self.mcu.rustcpu_mem_read(FLASH, FLASH_SIZE);
            let ram = self.mcu.rustcpu_mem_read(RAM, self.ram_kib * 1024);
            let profile = self.mcu.sys().p.flash_profile();
            self.power_on(&flash);
            self.mcu.sys().p.restore_flash_profile(profile);
            self.mcu.sys().p.restore_backup(self.mcu.sys(), backup);
            self.mcu.rustcpu_load(&ram, RAM);
        }
        self.mcu.rcc_reset_flags(flags);
        Ok(())
    }

    fn set(&mut self, point: Point, value: Value) {
        let at = match Place::of(point) {
            Place::Pin(at) | Place::PinTimer(at, _) => at,
            Place::Circuit(circuit, quantity) => return self.set_circuit(circuit, quantity, value),
            // The chip alone drives these.
            Place::Timer(_) | Place::Serial(_) => return,
        };
        let (port, pin) = (at.port as u8, at.pin as u8);
        // A pin has one source: a level or a voltage, and the other goes.
        match value {
            Value::Level(high) => {
                self.mcu
                    .sys()
                    .p
                    .gpio
                    .borrow_mut()
                    .set_analog(port, pin, 0xffff);
                self.mcu.gpio_set_input(at.port, at.pin, high);
            }
            Value::Share(share) => {
                let mut gpio = self.mcu.sys().p.gpio.borrow_mut();
                gpio.release_input_pin(port, pin);
                gpio.set_analog(port, pin, code(share));
            }
            Value::Open => {
                let mut gpio = self.mcu.sys().p.gpio.borrow_mut();
                gpio.release_input_pin(port, pin);
                gpio.set_analog(port, pin, 0xffff);
            }
            Value::Numbers(_) => {}
        }
    }

    fn get(&self, point: Point) -> Value {
        match Place::of(point) {
            Place::Pin(at) => outputs::level(&self.mcu, at),
            Place::Timer(out) => outputs::duty(&self.mcu, out),
            Place::Circuit(circuit, quantity) => self.get_circuit(circuit, quantity),
            Place::PinTimer(at, out) => outputs::mean(&self.mcu, at, out),
            // Set up to talk: clocked, enabled both ways and a baud rate.
            Place::Serial(number) => {
                let base = serial_base(number);
                let peek = |offset| peek(&self.mcu, base + offset);
                Value::Level(
                    clocked(&self.mcu, number) && peek(12) & 0x200c == 0x200c && peek(8) != 0,
                )
            }
        }
    }

    fn send(&mut self, port: Point, byte: u8) -> Result<bool, Error> {
        let Place::Serial(number) = Place::of(port) else {
            return Err(Error::fault("not a serial port"));
        };
        let base = serial_base(number);
        // APB runs in ordinary sleep, not in STOP.
        let receiving = self.mcu.pwr_mode() < 2
            && clocked(&self.mcu, number)
            && peek(&self.mcu, base + 12) & 0x2004 == 0x2004;
        if receiving && !self.mcu.uart_rx_byte(base, byte) {
            return Err(Error::fault(format!("USART{number} RX unavailable")));
        }
        Ok(receiving)
    }

    fn waiting(&self, port: Point) -> usize {
        let Place::Serial(number) = Place::of(port) else {
            return 0;
        };
        // The receive register holds one byte: RXNE.
        let status = self
            .mcu
            .periph_peek(serial_base(number))
            .unwrap_or_default();
        usize::from(status & 0x20 != 0)
    }

    fn frame_ticks(&self, port: Point) -> Option<u64> {
        let Place::Serial(number) = Place::of(port) else {
            return None;
        };
        let brr = peek(&self.mcu, serial_base(number) + 8);
        let (_, hclk, pclk1, pclk2) = self.mcu.sys().p.rcc_clocks();
        let pclk = if number == 1 { pclk2 } else { pclk1 };
        (brr != 0 && pclk != 0)
            .then(|| (10 * u64::from(brr) * u64::from(hclk)).div_ceil(u64::from(pclk)))
    }

    fn registers(&self) -> Vec<(&'static str, u64)> {
        const NAMES: [&str; 23] = [
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp",
            "lr", "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri",
        ];
        if !self.runs_image() {
            return Vec::new();
        }
        NAMES
            .into_iter()
            .zip(self.mcu.live_regs().into_iter().map(u64::from))
            .collect()
    }

    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, Error> {
        let end = from.saturating_add(bytes as u64);
        let inside = |low: u64, size: u64| from >= low && end <= low + size;
        let memory = inside(FLASH.into(), FLASH_SIZE.into()) || inside(RAM.into(), 64 << 10);
        let registers = inside(0x4000_0000, 0x2_0000) || inside(0x4002_1000, 0x400);
        if bytes == 0 || bytes > 4096 || !(memory || registers) {
            return Err(Error::fault(
                "readable: up to 4096 bytes of flash, SRAM or peripheral registers",
            ));
        }
        let (from, bytes) = (from as u32, bytes as u32);
        if memory && !self.runs_image() {
            return Err(Error::fault("no memory without an emulated processor"));
        }
        if memory {
            return Ok(self.mcu.rustcpu_mem_read(from, bytes).into());
        }
        (from..from + bytes)
            .map(|a| {
                let word = self
                    .mcu
                    .periph_peek(a & !3)
                    .ok_or_else(|| Error::fault(format!("no readable register at {a:#010x}")))?;
                Ok((word >> (8 * (a & 3))) as u8)
            })
            .collect::<Result<Vec<u8>, Error>>()
            .map(Cow::Owned)
    }
}

/// The 12-bit reading of a voltage at `share` of the converter's full scale.
pub(crate) fn code(share: f64) -> u16 {
    (share * 4096.).round().clamp(0., 4095.) as u16
}

/// Whether a serial port's bus clock is on. USART1 is on APB2; the others are
/// on APB1.
fn clocked(mcu: &Mcu, number: u8) -> bool {
    let (register, bit) = match number {
        1 => (outputs::APB2, 14),
        n => (outputs::APB1, 15 + n),
    };
    peek(mcu, register) & (1 << bit) != 0
}

/// The peripheral registers as library firmware reaches them.
struct Registers<'a>(&'a Mcu);
impl PeripheralBus for Registers<'_> {
    fn read(&mut self, addr: u32, width: u32) -> Result<u32, i32> {
        if !matches!(addr, 0x4000_0000..=0x4001_ffff | 0x4002_1000..=0x4002_13ff) {
            return Err(-1);
        }
        Ok(self.0.periph_read(addr, width))
    }
    fn write(&mut self, addr: u32, width: u32, value: u32) -> Result<(), i32> {
        if !matches!(addr, 0x4000_0000..=0x4001_ffff | 0x4002_1000..=0x4002_13ff) {
            return Err(-1);
        }
        self.0.periph_write(addr, width, value);
        Ok(())
    }
}
