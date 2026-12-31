// SPDX-License-Identifier: MIT OR Apache-2.0
//! The Rockchip RK3308B's peripherals, seen through register addresses and
//! time. Pins, bytes and bus transactions cross the chip's edge as plain
//! values; what is wired to them is the caller's business, and so are the CPU,
//! the interrupt controller and RAM, which the DMA and flash controllers reach
//! through [`Rk3308::transfer`].
//!
//! The address map and interrupt numbers are those of the mainline device
//! tree, `arch/arm64/boot/dts/rockchip/rk3308.dtsi`. Each module names the
//! driver whose use of its registers it answers. Time is in nanoseconds and
//! moves only through [`Rk3308::advance`].
//!
//! A register the drivers do not use reads zero and ignores writes; an address
//! outside the modelled blocks answers nothing, so the caller can name it.

pub mod boot;
mod cru;
mod dma;
mod gpio;
mod grf;
mod i2c;
mod lz4;
mod nand;
mod nandc;
mod pwm;
mod saradc;
mod sdmmc;
mod signal;
mod spi;
mod timer;
mod tsadc;
mod uart;

pub use i2c::I2cDevice;
pub use nand::Nand;
pub use pwm::Pwm;
use signal::Connection;
pub use signal::{Analog, Signal};
pub use spi::SpiDevice;

use cru::Cru;
use dma::Dmac;
use gpio::Gpio;
use grf::Grf;
use i2c::I2c;
use nandc::Nandc;
use saradc::Saradc;
pub use saradc::REFERENCE_MV as ADC_REFERENCE_MV;
use sdmmc::Sdmmc;
use spi::Spi;
use std::collections::VecDeque;
use sweepersim_cpu::GuestRam;
use timer::Timer;
use tsadc::Tsadc;
use uart::Uart;

/// One pad: GPIO bank 0..5, group `A`..`D`, 0..8.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Pin(u8);

impl Pin {
    pub const fn new(bank: u8, group: char, index: u8) -> Self {
        assert!(bank < 5 && group as u32 >= 'A' as u32 && group as u32 <= 'D' as u32 && index < 8);
        Self(bank * 32 + (group as u8 - b'A') * 8 + index)
    }

    /// The pad of the point numbered `point`.
    pub fn numbered(point: u32) -> Option<Self> {
        (point < 5 * 32).then_some(Self(point as u8))
    }

    /// `GPIO4_D6` as a pad.
    pub fn named(name: &str) -> Option<Self> {
        let (bank, rest) = name.strip_prefix("GPIO")?.split_once('_')?;
        let mut rest = rest.chars();
        let (group, index) = (rest.next()?, rest.next()?.to_digit(10)?);
        let bank = bank.parse().ok().filter(|&bank: &u8| bank < 5)?;
        (rest.next().is_none() && ('A'..='D').contains(&group) && index < 8)
            .then(|| Self::new(bank, group, index as u8))
    }

    fn bank(self) -> usize {
        usize::from(self.0 / 32)
    }

    /// 0..32 within the bank.
    fn index(self) -> u32 {
        u32::from(self.0 % 32)
    }
}

/// Converter inputs, serial ports and PWM channels.
pub const ADC_INPUTS: u32 = 8;
pub const SERIAL_PORTS: u32 = 5;
pub const PWM_CHANNELS: u32 = 12;

/// The first serial port's registers; those of each further one follow 64 KiB
/// on.
const UART0: u64 = 0xff0a_0000;

/// Where serial port 0..5's registers are.
pub const fn uart_address(port: u32) -> u64 {
    UART0 + ((port as u64) << 16)
}

/// Point numbers: the pads from 0, 32 to a bank, then the PWM channels, the
/// converter inputs, each serial port's receiver and the bytes waiting in it,
/// and from `CIRCUIT_POINTS` the parts' quantities, `CIRCUIT_STRIDE` to a part
/// in the order the parts were wired.
pub const PWM_POINTS: u32 = 0x100;
pub const ADC_POINTS: u32 = 0x200;
pub const SERIAL_POINTS: u32 = 0x300;
pub const WAITING_POINTS: u32 = 0x340;
pub const CIRCUIT_POINTS: u32 = 0x1000;
pub const CIRCUIT_STRIDE: u32 = 16;

/// The number of the chip's own point `name`: `GPIO4_D6`, `PWM5`,
/// `SARADC_IN3`, `UART1` or `UART1.waiting`.
pub fn point(name: &str) -> Option<u32> {
    let numbered = |text: &str, base, count| {
        text.parse()
            .ok()
            .filter(|&n| n < count)
            .map(|n: u32| base + n)
    };
    if let Some(port) = name.strip_prefix("UART") {
        let (port, base) = port
            .strip_suffix(".waiting")
            .map_or((port, SERIAL_POINTS), |p| (p, WAITING_POINTS));
        return numbered(port, base, SERIAL_PORTS);
    }
    if let Some(input) = name.strip_prefix("SARADC_IN") {
        return numbered(input, ADC_POINTS, ADC_INPUTS);
    }
    if let Some(channel) = name.strip_prefix("PWM") {
        return numbered(channel, PWM_POINTS, PWM_CHANNELS);
    }
    Pin::named(name).map(|pin| u32::from(pin.0))
}

/// The shared peripheral interrupts the chip raises, as the device tree
/// numbers them: each DMA controller's events and aborts, I2C0-3, SPI0-2,
/// UART0-4, the timer, SARADC, TSADC, GPIO0-4, the SDIO controller. The flash
/// controller's is never raised.
pub const INTERRUPTS: [u32; 25] = [
    0, 1, 2, 3, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 25, 37, 38, 40, 41, 42, 43, 44, 78,
];

#[derive(Clone, Copy)]
enum Block {
    Grf,
    I2c(usize),
    Uart(usize),
    Spi(usize),
    /// The first channel of a block of four.
    Pwm(usize),
    Timer,
    Saradc,
    Tsadc,
    Nandc,
    /// The SDIO slot, where the radio would be.
    Sdio,
    Dmac(usize),
    /// An entry of [`STUBS`].
    Stub(usize),
    Gpio(usize),
    Cru,
}

/// Turns of the DMA controllers in one [`Rk3308::transfer`].
const ROUNDS: u32 = 1 << 16;

/// Blocks no robot here needs, by first address, size and name: registers
/// read zero and writes are dropped.
const STUBS: [(u64, u64, &str); 6] = [
    (0xff00_8000, 0x3000, "USB PHY GRF"),
    (0xff00_b000, 0x1000, "detect GRF"),
    (0xff21_0000, 0x4000, "OTP"),
    (0xff40_0000, 0x40000, "USB"),
    (0xff30_0000, 0xd0000, "audio interfaces"),
    (0xff56_0000, 0x10000, "audio codec"),
];

/// The block at `address` and the offset in it.
fn decode(address: u64) -> Option<(Block, u32)> {
    // Instances of one kind sit 64 KiB apart.
    let nth = |base: u64, count: u64| {
        let n = address.checked_sub(base)? >> 16;
        (n < count).then_some(n as usize)
    };
    if let Some(n) = STUBS
        .iter()
        .position(|&(base, size, _)| address >= base && address - base < size)
    {
        return Some((Block::Stub(n), 0));
    }
    let low = (address & 0xffff) as u32;
    let (block, offset, size) = if let Some(n) = nth(0xff04_0000, 4) {
        (Block::I2c(n), low, 0x1000)
    } else if let Some(n) = nth(UART0, 5) {
        (Block::Uart(n), low, 0x100)
    } else if let Some(n) = nth(0xff12_0000, 3) {
        (Block::Spi(n), low, 0x1000)
    } else if let Some(n) = nth(0xff16_0000, 3) {
        // PWM8-11 come first in the address space, PWM0-3 last.
        (Block::Pwm((2 - n) * 4), low, 0x40)
    } else if let Some(n) = nth(0xff2c_0000, 2) {
        // 4 KiB of registers, repeated through the block.
        (Block::Dmac(n), low & 0xfff, 0x1000)
    } else if nth(0xff4b_0000, 1).is_some() {
        (Block::Nandc, low, 0x4000)
    } else if nth(0xff4a_0000, 1).is_some() {
        (Block::Sdio, low, 0x4000)
    } else if nth(0xff1a_0000, 1).is_some() {
        (Block::Timer, low, 0x20)
    } else if nth(0xff1e_0000, 1).is_some() {
        (Block::Saradc, low, 0x100)
    } else if nth(0xff1f_0000, 1).is_some() {
        (Block::Tsadc, low, 0x100)
    } else if let Some(n) = nth(0xff22_0000, 5) {
        (Block::Gpio(n), low, 0x100)
    } else if nth(0xff00_0000, 1).is_some() {
        (Block::Grf, low, 0x8000)
    } else if nth(0xff50_0000, 1).is_some() {
        (Block::Cru, low, 0x1000)
    } else {
        return None;
    };
    (offset < size).then_some((block, offset))
}

/// A register of the GRF or CRU whose upper half says which lower bits a write
/// changes.
fn masked(old: u32, value: u32) -> u32 {
    let mask = value >> 16;
    old & !mask | value & mask
}

/// What a DMA controller reaches: RAM, the chip's own FIFOs and the request
/// lines of the peripherals wired to it (`rk3308.dtsi`, `dmas`): 0..4 are SPI0
/// and SPI1 transmit and receive, 4..12 UART0-3, and the second controller's,
/// from 16, SPI2 and UART4.
struct Master<'a, 'r> {
    chip: &'a mut Rk3308,
    ram: &'a mut GuestRam<'r>,
    second: bool,
}

impl dma::Port for Master<'_, '_> {
    fn ready(&mut self, request: u8, bytes: usize) -> bool {
        // What the second controller numbers below 16 are the audio interfaces.
        if self.second != (request >= 16) {
            return false;
        }
        // Transmitters are even. A UART's takes any amount at once.
        let receive = request & 1 != 0;
        match request {
            0..=3 => self.chip.spi[usize::from(request / 2)].request(receive, bytes),
            4..=11 => !receive || self.chip.uart[usize::from(request - 4) / 2].burst(bytes),
            16 | 17 => self.chip.spi[2].request(receive, bytes),
            18 | 19 => !receive || self.chip.uart[4].burst(bytes),
            _ => false,
        }
    }

    fn read(&mut self, address: u32, into: &mut [u8]) -> bool {
        if self.ram.read(address.into(), into) {
            return true;
        }
        let value = self.chip.read(address.into(), into.len().min(4) as u8);
        let bytes = value.unwrap_or(0).to_le_bytes();
        into.iter_mut().zip(bytes).for_each(|(to, from)| *to = from);
        value.is_some()
    }

    fn write(&mut self, address: u32, from: &[u8]) -> bool {
        if self.ram.write(address.into(), from) {
            return true;
        }
        let mut word = [0; 4];
        word.iter_mut().zip(from).for_each(|(to, &from)| *to = from);
        let size = from.len().min(4) as u8;
        self.chip
            .write(address.into(), size, u32::from_le_bytes(word))
    }
}

pub struct Rk3308 {
    now: u64,
    cru: Cru,
    grf: Grf,
    gpio: [Gpio; 5],
    uart: [Uart; SERIAL_PORTS as usize],
    pwm: [pwm::Channel; PWM_CHANNELS as usize],
    saradc: Saradc,
    tsadc: Tsadc,
    timer: Timer,
    i2c: [I2c; 4],
    spi: [Spi; 3],
    nandc: Nandc,
    sdio: Sdmmc,
    dmac: [Dmac; 2],
    signals: Vec<Connection>,
    /// What the outside does to pads at moments known ahead, earliest first.
    ahead: VecDeque<(u64, Pin, Option<bool>)>,
    analogs: Vec<(usize, Box<dyn Analog>)>,
    /// The stubs touched, one bit each, and those not yet taken.
    stubbed: u32,
    newly_stubbed: Vec<&'static str>,
}

impl Default for Rk3308 {
    fn default() -> Self {
        Self::new()
    }
}

impl Rk3308 {
    /// As a boot loader hands the chip to a kernel: PLLs locked and selected.
    pub fn new() -> Self {
        Self {
            now: 0,
            cru: Cru::default(),
            grf: Grf::default(),
            gpio: Default::default(),
            uart: Default::default(),
            pwm: Default::default(),
            saradc: Saradc::default(),
            tsadc: Tsadc::default(),
            timer: Timer::default(),
            i2c: Default::default(),
            spi: Default::default(),
            nandc: Nandc::default(),
            sdio: Sdmmc::default(),
            dmac: Default::default(),
            signals: Vec::new(),
            ahead: VecDeque::new(),
            analogs: Vec::new(),
            stubbed: 0,
            newly_stubbed: Vec::new(),
        }
    }

    /// Back to how [`Rk3308::new`] leaves the chip, at the same time and with
    /// what is wired to it: bus devices, signals and analog sources, pads
    /// driven from outside, voltages.
    /// Bytes already sent stay.
    pub fn reset(&mut self) {
        self.cru = Cru::default();
        self.grf = Grf::default();
        self.pwm = Default::default();
        self.saradc.reset();
        self.tsadc = Tsadc::default();
        self.timer = Timer::default();
        self.sdio = Sdmmc::default();
        self.gpio.iter_mut().for_each(Gpio::reset);
        self.uart.iter_mut().for_each(Uart::reset);
        self.i2c.iter_mut().for_each(I2c::reset);
        self.spi.iter_mut().for_each(Spi::reset);
        self.nandc.reset();
        self.dmac = Default::default();
        for connection in &mut self.signals {
            connection.level = None;
        }
        self.follow_signals();
        (0..self.gpio.len()).for_each(|bank| self.settle(bank));
    }

    /// `None`: no modelled register block answers. Registers are 32 bits wide
    /// at addresses that are multiples of four; narrower accesses see the low
    /// bytes.
    pub fn read(&mut self, address: u64, size: u8) -> Option<u32> {
        if size > 4 || !address.is_multiple_of(4) {
            return None;
        }
        let (block, offset) = decode(address)?;
        let value = match block {
            // SOC_STATUS0 mirrors the clock unit's PLLs.
            Block::Grf if offset == 0x380 => self.cru.locks(),
            Block::Grf => self.grf.read(offset),
            Block::Cru => self.cru.read(offset),
            Block::Gpio(n) => self.gpio[n].read(offset),
            Block::Uart(n) => self.uart[n].read(offset),
            Block::Pwm(first) => self.pwm[first + (offset / 16) as usize].read(offset % 16),
            Block::Saradc => self.saradc.read(offset),
            Block::Tsadc => self.tsadc.read(offset),
            Block::Timer => self.timer.read(offset, self.now),
            Block::Sdio => self.sdio.read(offset),
            Block::I2c(n) => self.i2c[n].read(offset),
            Block::Spi(n) => self.spi[n].read(offset, self.now),
            Block::Nandc => self.nandc.read(offset),
            Block::Dmac(n) => self.dmac[n].read(offset),
            Block::Stub(n) => {
                self.stub(n);
                0
            }
        };
        Some(value & (u32::MAX >> (32 - 8 * u32::from(size.max(1)))))
    }

    /// `false`: no modelled register block answers.
    pub fn write(&mut self, address: u64, size: u8, value: u32) -> bool {
        if size > 4 || !address.is_multiple_of(4) {
            return false;
        }
        let Some((block, offset)) = decode(address) else {
            return false;
        };
        let now = self.now;
        match block {
            Block::Grf => {
                self.grf.write(offset, value);
                // Pulls and multiplexing move pad levels.
                (0..self.gpio.len()).for_each(|bank| self.settle(bank));
            }
            Block::Cru => self.cru.write(offset, value),
            Block::Gpio(n) => {
                self.gpio[n].write(offset, value);
                self.settle(n);
            }
            Block::Uart(n) => self.uart[n].write(offset, value, now),
            Block::Pwm(first) => self.pwm[first + (offset / 16) as usize].write(offset % 16, value),
            Block::Saradc => {
                let clock = self.cru.saradc_hz();
                self.saradc.write(offset, value, now, clock);
            }
            Block::Tsadc => {
                let clock = self.cru.tsadc_hz();
                self.tsadc.write(offset, value, now, clock);
            }
            Block::Timer => self.timer.write(offset, value, now),
            Block::Sdio => self.sdio.write(offset, value),
            Block::I2c(n) => {
                let clock = self.cru.i2c_hz(n);
                self.i2c[n].write(offset, value, now, clock);
            }
            Block::Spi(n) => self.spi[n].write(offset, value, now),
            Block::Nandc => self.nandc.write(offset, value),
            Block::Dmac(n) => self.dmac[n].write(offset, value),
            Block::Stub(n) => self.stub(n),
        }
        self.follow_signals();
        true
    }

    fn stub(&mut self, n: usize) {
        if self.stubbed & 1 << n == 0 {
            self.stubbed |= 1 << n;
            self.newly_stubbed.push(STUBS[n].2);
        }
    }

    /// The blocks without a model touched for the first time since the last
    /// call, to be reported.
    pub fn take_stubbed(&mut self) -> Vec<&'static str> {
        std::mem::take(&mut self.newly_stubbed)
    }

    /// Wire `signal` to a pad, which it drives from now on.
    pub fn connect(&mut self, pin: Pin, mut signal: Box<dyn Signal>) {
        signal.advance(self.now);
        self.signals.push(Connection {
            pin,
            signal,
            level: None,
        });
        self.follow_signals();
    }

    /// Wire `source` to SARADC input 0..8.
    pub fn connect_analog(&mut self, channel: usize, source: Box<dyn Analog>) {
        self.analogs.push((channel, source));
        self.follow_signals();
    }

    /// Put what the signals say now on their pads, and what that leaves the
    /// analog sources giving on their inputs.
    fn follow_signals(&mut self) {
        for n in 0..self.signals.len() {
            let connection = &mut self.signals[n];
            let level = connection.signal.level();
            if level != connection.level {
                connection.level = level;
                let pin = connection.pin;
                self.drive(pin, level);
            }
        }
        let analogs = std::mem::take(&mut self.analogs);
        for (channel, source) in &analogs {
            let millivolts = source.millivolts(&|pin| self.level(pin));
            self.saradc.set_input(*channel, millivolts);
        }
        self.analogs = analogs;
    }

    /// Put a chip on the flash controller's first select.
    pub fn attach_nand(&mut self, chip: Nand) {
        self.nandc.attach(chip);
    }

    /// Do the transfers the chip's bus masters were told to in the guest's
    /// memory. To be called after a write and after [`Rk3308::advance`].
    pub fn transfer(&mut self, ram: &mut GuestRam) {
        self.nandc.transfer(ram);
        // What one channel moves may be what another waits for. A program that
        // never ends would keep this going, so the rounds are counted.
        for _ in 0..ROUNDS {
            let mut moved = false;
            for n in 0..self.dmac.len() {
                let mut dmac = std::mem::take(&mut self.dmac[n]);
                moved |= dmac.run(&mut Master {
                    chip: self,
                    ram,
                    second: n == 1,
                });
                self.dmac[n] = dmac;
            }
            if !moved {
                break;
            }
        }
    }

    /// Move time forward to `now` and do what fell due.
    pub fn advance(&mut self, now: u64) {
        self.now = self.now.max(now);
        self.saradc.advance(self.now);
        self.tsadc.advance(self.now);
        self.timer.advance(self.now);
        self.i2c.iter_mut().for_each(|bus| bus.advance(self.now));
        for connection in &mut self.signals {
            connection.signal.advance(self.now);
        }
        self.follow_signals();
        while let Some(&(at, pin, level)) = self.ahead.front() {
            if at > self.now {
                break;
            }
            self.ahead.pop_front();
            self.drive(pin, level);
        }
    }

    /// Drive a pad from outside, or let it go, from the moment `at` on. Of
    /// changes of one moment the one given first is made first.
    pub fn drive_at(&mut self, at: u64, pin: Pin, level: Option<bool>) {
        let after = self.ahead.partition_point(|&(other, ..)| other <= at);
        self.ahead.insert(after, (at, pin, level));
    }

    /// When the chip changes something by itself next.
    pub fn next_event(&self) -> Option<u64> {
        let i2c = self.i2c.iter().filter_map(I2c::due);
        let signals = self.signals.iter().filter_map(|c| c.signal.due());
        i2c.chain(signals)
            .chain(self.saradc.due())
            .chain(self.tsadc.due())
            .chain(self.timer.due())
            .chain(self.ahead.front().map(|&(at, ..)| at))
            .min()
    }

    /// For a read or write at `address` that can move one interrupt line at
    /// most, schedules nothing and gives no bus master work: the level of that
    /// line now, `false` if it can move none. `None` for any other access.
    pub fn one_line(&self, address: u64, write: bool) -> Option<bool> {
        let (block, offset) = decode(address)?;
        match (block, offset) {
            (Block::Gpio(n), gpio::DATA | gpio::PADS) => Some(self.gpio[n].irq()),
            (Block::Cru, offset) if write => cru::GATES.contains(&offset).then_some(false),
            // A read of these may take from a FIFO or acknowledge.
            (Block::Uart(_) | Block::Spi(_) | Block::Nandc, _) => None,
            _ => (!write).then_some(false),
        }
    }

    /// The level of shared peripheral interrupt `spi`, one of [`INTERRUPTS`].
    pub fn irq(&self, spi: u32) -> bool {
        match spi {
            78 => self.sdio.irq(),
            0 | 2 => self.dmac[spi as usize / 2].irq(),
            1 | 3 => self.dmac[spi as usize / 2].abort(),
            11..=14 => self.i2c[spi as usize - 11].irq(),
            15..=17 => self.spi[spi as usize - 15].irq(),
            18..=22 => self.uart[spi as usize - 18].irq(),
            25 => self.timer.irq(),
            37 => self.saradc.irq(),
            38 => self.tsadc.irq(),
            40..=44 => self.gpio[spi as usize - 40].irq(),
            _ => false,
        }
    }

    /// The level on the pad: what the chip drives, else what drives it from
    /// outside, else its pull.
    fn level(&self, pin: Pin) -> bool {
        let gpio = &self.gpio[pin.bank()];
        self.pin(pin)
            .or_else(|| gpio.external(pin.index()))
            .unwrap_or_else(|| self.grf.pull(pin) == Some(true))
    }

    fn settle(&mut self, bank: usize) {
        let levels = (0..32).fold(0u32, |all, index| {
            all | u32::from(self.level(Pin((bank * 32 + index) as u8))) << index
        });
        self.gpio[bank].pads(levels);
    }

    /// Drive a pad from outside, or let it go.
    pub fn drive(&mut self, pin: Pin, level: Option<bool>) {
        self.gpio[pin.bank()].drive(pin.index(), level);
        self.settle(pin.bank());
    }

    /// What the chip drives on a pad as a GPIO output. `None` for an input and
    /// for a pad given to another function.
    pub fn pin(&self, pin: Pin) -> Option<bool> {
        if self.grf.function(pin) != 0 {
            return None;
        }
        self.gpio[pin.bank()].output(pin.index())
    }

    /// The pad's multiplexer: 0 is GPIO.
    pub fn pin_function(&self, pin: Pin) -> u8 {
        self.grf.function(pin)
    }

    /// The waveform of channel 0..12. It is enabled only while the channel is
    /// also multiplexed to its pad.
    pub fn pwm(&self, channel: usize) -> Pwm {
        let routed = pwm::pad(channel).is_some_and(|(pin, f)| self.grf.function(pin) == f);
        let mut out = self.pwm[channel].waveform(self.cru.pwm_hz(channel / 4));
        out.enabled &= routed;
        out
    }

    /// The voltage at SARADC input 0..8. The reference is 1.8 V.
    pub fn set_adc(&mut self, channel: usize, millivolts: u32) {
        self.saradc.set_input(channel, millivolts);
    }

    /// Bytes arriving at UART 0..5.
    pub fn uart_receive(&mut self, port: usize, bytes: &[u8]) {
        self.uart[port].receive(bytes);
    }

    /// Bytes UART 0..5 has sent since the last call, each with its time.
    pub fn uart_take(&mut self, port: usize) -> Vec<(u64, u8)> {
        std::mem::take(&mut self.uart[port].tx)
    }

    /// Bytes UART 0..5 has received and the guest has not read.
    pub fn uart_waiting(&self, port: usize) -> usize {
        self.uart[port].waiting()
    }

    /// The guest asked for receive interrupts: what is sent now reaches it,
    /// not a driver that empties the FIFO while it starts.
    pub fn uart_listening(&self, port: usize) -> bool {
        self.uart[port].listening()
    }

    /// Put a device at a 7-bit address of I2C bus 0..4.
    pub fn attach_i2c(&mut self, bus: usize, address: u8, device: Box<dyn I2cDevice>) {
        self.i2c[bus].attach(address, device);
    }

    /// Put a device on chip select 0..2 of SPI 0..3. A board whose chip
    /// select is a GPIO uses 0.
    pub fn attach_spi(&mut self, bus: usize, select: usize, device: Box<dyn SpiDevice>) {
        self.spi[bus].attach(select, device);
    }
}
