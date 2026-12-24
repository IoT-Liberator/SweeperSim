// SPDX-License-Identifier: Apache-2.0
//! The STM32F103 behind [`Processor`]: the emulated core running a flash
//! image, or library firmware that drives the same peripherals.

mod outputs;
mod place;

pub(crate) use place::Place;

use super::{Happened, Point, Processor, Value};
use crate::{
    sil::processor_nodes::{Node, PeripheralBus},
    tick,
};
use s50_stm32::{peripherals::bosch, system::VmEvent, Mcu};
use std::borrow::Cow;

pub(crate) const FLASH: u32 = 0x0800_0000;
pub(crate) const FLASH_SIZE: u32 = 256 * 1024;
const RAM: u32 = 0x2000_0000;

/// One emulated STM32F103VC. It belongs to the thread that made it.
pub(crate) struct F103 {
    /// The chip itself, for diagnostics and for the circuits beside it.
    pub(crate) mcu: Mcu,
    /// Library firmware in place of the CPU.
    pub(crate) library: Option<Node>,
    ram_kib: u32,
    imu: bool,
    now: u64,
    until: u64,
    events: Vec<VmEvent>,
}

impl Default for F103 {
    fn default() -> Self {
        Self {
            mcu: Mcu::default(),
            library: None,
            ram_kib: 64,
            imu: false,
            now: 0,
            until: 0,
            events: Vec::new(),
        }
    }
}

impl F103 {
    /// Power the chip with `flash`, empty for library firmware, and `imu` on
    /// its second SPI. Also the start of a new program: see [`Mcu::init`] for
    /// what stays.
    pub(crate) fn boot(&mut self, flash: &[u8], ram_kib: u32, imu: bool) {
        (self.ram_kib, self.imu) = (ram_kib, imu);
        self.power_on(flash);
    }

    fn power_on(&mut self, flash: &[u8]) {
        let mcu = &mut self.mcu;
        mcu.init();
        mcu.sys().p.board_clock(tick::PER_SECOND as u32);
        if self.imu {
            bosch::enable(mcu.sys());
        }
        if !flash.is_empty() {
            let word = |at: usize| u32::from_le_bytes(flash[at..at + 4].try_into().unwrap());
            mcu.rustcpu_init(word(0), word(4), FLASH_SIZE, 1024 * self.ram_kib);
            mcu.rustcpu_load(flash, FLASH); // boot alias shares the main array
        }
        mcu.set_dbg_idcode(0x1001_6414); // synthetic F103 high-density (256 KiB)
    }

    /// Whether the emulated core runs an image.
    pub(crate) fn runs_image(&self) -> bool {
        self.library.is_none()
    }

    /// Where and how the flash image starts.
    pub(crate) fn vectors(&self) -> (u32, u32) {
        let word = |at| u32::from_le_bytes(self.mcu.rustcpu_mem_read(at, 4).try_into().unwrap());
        (word(FLASH), word(FLASH + 4))
    }
}

impl Processor for F103 {
    fn point(&self, name: &str) -> Result<Point, String> {
        Place::parse(name).map(Place::point).ok_or_else(|| format!("the STM32F103 has no {name:?}"))
    }

    fn begin(&mut self, until: u64) -> Result<u64, String> {
        self.until = until;
        Ok(self.now)
    }

    fn finish(&mut self, out: &mut Vec<Happened>) -> Result<u64, String> {
        let budget = self.until.saturating_sub(self.now).min(u64::from(u32::MAX)) as u32;
        if self.runs_image() {
            self.mcu.rustcpu_dma_pump();
        }
        // Only the instruction source changes: the peripherals advance and
        // events leave the same way.
        let done = if let Some(node) = self.library.as_mut() {
            if node.step(&mut Registers(&self.mcu), tick::PER_SECOND as u32, self.now, budget)? {
                out.push(Happened::Ready);
            }
            budget
        } else {
            self.mcu.board_step(budget)
        };
        let flags = self.mcu.process_batch(done);
        if self.runs_image() {
            self.mcu.rustcpu_dma_pump();
        }
        self.now += u64::from(done);
        self.mcu.take_events_into(&mut self.events);
        // The core shares a stop bit between AIRCR.SYSRESETREQ and the
        // two watchdogs. Only a watchdog emits a matching peripheral event.
        let mut cause = "SYSRESETREQ";
        for event in self.events.drain(..) {
            match event {
                VmEvent::WdogReset { which: 1 } => cause = "IWDG",
                VmEvent::WdogReset { which: 2 } => cause = "WWDG",
                VmEvent::UartTx { usart, byte } => {
                    out.push(Happened::Byte { at: self.now, port: Place::Serial(usart).point(), byte })
                }
                VmEvent::ExtiEdge { line } => out.push(Happened::Edge { line: line.into() }),
                VmEvent::SpiTransfer { channel, tx, rx, stamp } => {
                    out.push(Happened::Transfer { stamp, bus: channel, sent: tx, received: rx })
                }
                _ => {}
            }
        }
        let reset = flags & 0x8000_0000 != 0;
        if reset {
            out.push(Happened::Reset { cause });
        }
        if self.runs_image() {
            let fault = self.mcu.rustcpu_fault();
            if !fault.is_empty() {
                return Err(format!("CPU fault {fault:x?}"));
            }
        }
        if done == 0 && !reset {
            return Err("CPU stopped".into());
        }
        Ok(self.now)
    }

    /// The reset the firmware or a watchdog asked for: flash, SRAM, the
    /// backup domain and the chip's time stay.
    fn reset(&mut self, cause: &'static str) -> Result<(), String> {
        let flags = self.mcu.periph_read(0x4002_1024, 4)
            | (1 << 26)
            | match cause {
                "IWDG" => 1 << 29,
                "WWDG" => 1 << 30,
                _ => 1 << 28,
            };
        if let Some(node) = self.library.as_mut() {
            node.reset()?;
            self.power_on(&[]);
        } else {
            let flash = self.mcu.rustcpu_mem_read(FLASH, FLASH_SIZE);
            let ram = self.mcu.rustcpu_mem_read(RAM, self.ram_kib * 1024);
            let backup = self.mcu.sys().p.backup_snapshot();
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
        let (Place::Pin(at) | Place::PinTimer(at, _)) = Place::of(point) else {
            unreachable!("only pins are driven from outside")
        };
        match value {
            Value::Level(high) => self.mcu.gpio_set_input(at.port, at.pin, high),
            Value::Share(share) => {
                let code = (share * 4096.).round().clamp(0., 4095.) as u16;
                self.mcu.gpio_set_analog(at.port, at.pin, code.into());
            }
            Value::Open => self.mcu.gpio_set_analog(at.port, at.pin, 0xffff),
        }
    }

    fn get(&self, point: Point) -> Value {
        match Place::of(point) {
            Place::Pin(at) => outputs::level(&self.mcu, at),
            Place::Timer(out) => outputs::duty(&self.mcu, out),
            Place::PinTimer(at, out) => outputs::mean(&self.mcu, at, out),
            // Set up to talk: clocked, enabled both ways and a baud rate.
            Place::Serial(number) => {
                let base = Place::serial_base(number);
                let peek = |offset| self.mcu.periph_peek(base + offset).unwrap_or_default();
                Value::Level(clocked(&self.mcu, number) && peek(12) & 0x200c == 0x200c && peek(8) != 0)
            }
        }
    }

    fn send(&mut self, port: Point, byte: u8) -> Result<bool, String> {
        let Place::Serial(number) = Place::of(port) else { unreachable!("only serial ports take bytes") };
        let base = Place::serial_base(number);
        // APB runs in ordinary sleep, not in STOP.
        let receiving = self.mcu.pwr_mode() < 2
            && clocked(&self.mcu, number)
            && self.mcu.periph_peek(base + 12).unwrap_or_default() & 0x2004 == 0x2004;
        if receiving && !self.mcu.uart_rx_byte(base, byte) {
            return Err(format!("USART{number} RX unavailable"));
        }
        Ok(receiving)
    }

    fn frame_ticks(&self, port: Point) -> Option<u64> {
        let Place::Serial(number) = Place::of(port) else { return None };
        let brr = self.mcu.periph_peek(Place::serial_base(number) + 8).unwrap_or_default();
        let (_, hclk, pclk1, pclk2) = self.mcu.sys().p.rcc_clocks();
        let pclk = if number == 1 { pclk2 } else { pclk1 };
        (brr != 0 && pclk != 0).then(|| (10 * u64::from(brr) * u64::from(hclk)).div_ceil(u64::from(pclk)))
    }

    fn registers(&self) -> Vec<(&'static str, u64)> {
        const NAMES: [&str; 20] = ["r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12",
            "sp", "lr", "pc", "xpsr", "primask", "control", "ipsr"];
        if !self.runs_image() {
            return Vec::new();
        }
        NAMES.into_iter().zip(self.mcu.rustcpu_regs().into_iter().map(u64::from)).collect()
    }

    fn read(&self, from: u64, bytes: usize) -> Result<Cow<'_, [u8]>, String> {
        let end = from.saturating_add(bytes as u64);
        let inside = |low: u64, size: u64| from >= low && end <= low + size;
        let memory = inside(FLASH.into(), FLASH_SIZE.into()) || inside(RAM.into(), 64 << 10);
        let registers = inside(0x4000_0000, 0x2_0000) || inside(0x4002_1000, 0x400);
        if bytes == 0 || bytes > 4096 || !(memory || registers) {
            return Err("readable: up to 4096 bytes of flash, SRAM or peripheral registers".into());
        }
        let (from, bytes) = (from as u32, bytes as u32);
        if memory && !self.runs_image() {
            return Err("no memory without an emulated processor".into());
        }
        if memory {
            return Ok(self.mcu.rustcpu_mem_read(from, bytes).into());
        }
        (from..from + bytes)
            .map(|a| {
                let word = self.mcu.periph_peek(a & !3).ok_or_else(|| format!("no readable register at {a:#010x}"))?;
                Ok((word >> (8 * (a & 3))) as u8)
            })
            .collect::<Result<Vec<u8>, String>>()
            .map(Cow::Owned)
    }
}

/// The port and pin numbers of a pin's point, for the circuits that hang on the
/// chip's GPIO block.
pub(crate) fn port_pin(point: Point) -> [u32; 2] {
    let (Place::Pin(at) | Place::PinTimer(at, _)) = Place::of(point) else { unreachable!("a pin") };
    [at.port, at.pin]
}

/// Whether a serial port's bus clock is on. USART1 is on APB2; the others are
/// on APB1.
fn clocked(mcu: &Mcu, number: u8) -> bool {
    let (register, bit) = match number {
        1 => (0x4002_1018, 14),
        n => (0x4002_101c, 15 + n),
    };
    mcu.periph_peek(register).unwrap_or_default() & (1 << bit) != 0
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
