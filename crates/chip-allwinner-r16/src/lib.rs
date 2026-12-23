// SPDX-License-Identifier: MIT OR Apache-2.0
//! Single-core R16 interrupt controller and AP peripheral registers.
//!
//! The register behaviour is the one the OEM image was validated against in
//! the reference host. It is deliberately not a complete 16550: the UART
//! drains the transmitter immediately. RX and THRE have independent causes
//! on one IRQ. Unmodelled registers are plain storage.
//!
//! These models run beside the CPU in `sweepersim-unicorn-worker`; they are our own
//! work and `MIT OR Apache-2.0`, so the GPL-2.0-only worker may link them.

use std::collections::{HashMap, VecDeque};

pub mod arisc;
pub mod axp;
pub mod disk;
pub mod image;
pub mod mmc;
pub mod qmc;
#[cfg(test)]
mod testing;
pub mod timer;
pub mod twi;

const IRQ_COUNT: usize = 160;
const IRQ_WORDS: usize = IRQ_COUNT / 32;
const SPURIOUS: usize = 1023;
const GIC_BASE: u32 = 0x01c8_1000;
const UART_BASE: u32 = 0x01c2_8000;
const UART_STRIDE: u32 = 0x400;
const UART_PORTS: usize = 5;
const UART_IRQ: usize = 32;
const TWI1: u32 = 0x01c2_b000;
const TWI_IRQ: usize = 39;
const CCU_BASE: u32 = 0x01c2_0000;
/// Port H configuration word 0; PH0 is its low nibble.
const PH_CFG0: u32 = 0x01c2_0800 + 7 * 0x24;
const PWM_BASE: u32 = 0x01c2_1400;
const SD_BASE: u32 = 0x01c0_f000;
const SID_BASE: u32 = 0x01c2_3800;

/// Single-target, non-nested GICv2. Each bitmap covers all five IRQ words.
pub struct Gic {
    enable: [u32; IRQ_WORDS],
    pending: [u32; IRQ_WORDS],
    active: [u32; IRQ_WORDS],
    priority: [u8; IRQ_COUNT],
    reg: HashMap<u32, u32>,
}

impl Default for Gic {
    fn default() -> Self {
        let mut enable = [0; IRQ_WORDS];
        enable[0] = 0xffff;
        Self {
            enable,
            pending: [0; IRQ_WORDS],
            active: [0; IRQ_WORDS],
            priority: [0; IRQ_COUNT],
            reg: HashMap::from([(4, 4), (8, 0x0200_043b), (0x1004, 0xff)]),
        }
    }
}

impl Gic {
    pub fn line(&mut self, irq: usize, level: bool) {
        if let Some(word) = self.pending.get_mut(irq / 32) {
            let bit = 1u32 << (irq % 32);
            if level {
                *word |= bit;
            } else {
                *word &= !bit;
            }
        }
    }

    pub fn pending_active(&self, irq: usize) -> bool {
        let word = irq / 32;
        word < IRQ_WORDS && (self.pending[word] | self.active[word]) & (1 << (irq % 32)) != 0
    }

    fn register(&self, off: u32) -> u32 {
        self.reg.get(&off).copied().unwrap_or(0)
    }

    pub fn best(&self) -> usize {
        if self.active.iter().any(|&word| word != 0)
            || self.register(0) & self.register(0x1000) & 1 == 0
        {
            return SPURIOUS;
        }

        let mut best = SPURIOUS;
        let mut limit = self.register(0x1004) as u8;
        for word in 0..IRQ_WORDS {
            let mut ready = self.pending[word] & self.enable[word];
            while ready != 0 {
                let irq = word * 32 + ready.trailing_zeros() as usize;
                if self.priority[irq] < limit {
                    best = irq;
                    limit = self.priority[irq];
                }
                ready &= ready - 1;
            }
        }
        best
    }

    pub fn read(&mut self, off: u32) -> u32 {
        match off {
            0x100c => {
                let irq = self.best();
                if irq != SPURIOUS {
                    self.active[irq / 32] |= 1 << (irq % 32);
                    self.line(irq, false);
                }
                irq as u32
            }
            0x1018 => 0xff,
            0x101c => self.best() as u32,
            0x800..=0x89f => 0x0101_0101,
            0x100..=0x3ff => {
                let bits = match off >> 8 {
                    1 => &self.enable,
                    2 => &self.pending,
                    _ => &self.active,
                };
                let word = ((off & 0x7f) / 4) as usize;
                let shift = (off & 3) * 8;
                let low = bits.get(word).copied().unwrap_or(0) >> shift;
                if shift == 0 {
                    low
                } else {
                    low | (bits.get(word + 1).copied().unwrap_or(0) << (32 - shift))
                }
            }
            _ => self.register(off),
        }
    }

    pub fn write(&mut self, off: u32, value: u32) {
        match off {
            0x1010 => {
                let irq = (value & 1023) as usize;
                if let Some(word) = self.active.get_mut(irq / 32) {
                    *word &= !(1 << (irq % 32));
                }
            }
            0x100..=0x3ff => {
                let bits = match off >> 8 {
                    1 => &mut self.enable,
                    2 => &mut self.pending,
                    _ => &mut self.active,
                };
                let index = ((off & 0x7f) / 4) as usize;
                if let Some(word) = bits.get_mut(index) {
                    if off & 0x80 != 0 {
                        *word &= !value;
                    } else {
                        *word |= value;
                    }
                }
            }
            0x400..=0x49f => {
                let start = (off - 0x400) as usize;
                let len = 4.min(IRQ_COUNT - start);
                self.priority[start..start + len].copy_from_slice(&value.to_le_bytes()[..len]);
            }
            _ => {}
        }
        self.reg.insert(off, value);
    }
}

/// Outputs crossing the AP boundary. The GPIO level is observed at the
/// store, not sampled once after a whole execution slice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoardOutput {
    Uart(u8),
    McuIdle(bool),
}

/// AP MMIO at absolute physical addresses. The board owns both ends of the
/// serial transport; device accesses only move bytes through these queues.
#[derive(Default)]
pub struct DeviceIo {
    pub gic: Gic,
    arisc: arisc::Arisc,
    timers: timer::Timers,
    twi: twi::Twi<qmc::Qmc>,
    compasses: [u8; 2],
    tick: u64,
    /// Receive FIFOs the board fills: UART0 console input, UART1 LDS frames,
    /// UART2 bytes from the MCU.
    pub queues: [VecDeque<u8>; 3],
    /// Transmit-holding writes per port, including the unconnected ones.
    pub uart_tx: [u64; UART_PORTS],
    // Independent of the receive cause and the interrupt controller's
    // active state. A THR write drains immediately in this model.
    thre: [bool; UART_PORTS],
    /// A read emptied the UART0 receive FIFO since the board last looked.
    pub uart0_drained: bool,
    reg: HashMap<u32, u32>,
    sid: Option<[u32; 4]>,
    /// Controller 2 with its card; without one its registers are plain
    /// storage, like those of the other two controllers.
    emmc: Option<Box<mmc::Mmc>>,
}

impl DeviceIo {
    pub fn new() -> Self {
        Self::default()
    }

    /// Wiring comes from the selected SDF. Zero denotes an empty slot.
    pub fn install_compasses(
        &mut self,
        addresses: [u8; 2],
        seeds: [u64; 2],
        trims: [[i8; 3]; 2],
        parts: [qmc::Characteristics; 2],
    ) {
        self.compasses = addresses;
        for (i, address) in addresses.into_iter().enumerate() {
            if address != 0 {
                self.twi.attach(address, qmc::Qmc::new(seeds[i], trims[i], parts[i]), false);
            }
        }
        self.power_compasses();
    }

    pub fn set_fields(&mut self, tick: u64, fields: [[f64; 3]; 2]) {
        self.tick = tick;
        for (address, field) in self.compasses.into_iter().zip(fields) {
            if let Some(chip) = self.twi.target(address) {
                chip.set_field(tick, field);
            }
        }
    }

    /// Called only after the guest fetched a DATA byte. No extra reads,
    /// latching, conversions, acknowledgements or clock advancement.
    pub fn observed_qmc(&mut self, addr: u32, result: u32) -> Option<(u8, u8, [u8; 6])> {
        if addr != TWI1 + 8 {
            return None;
        }
        let (address, chip) = self.twi.receiver()?;
        let (meta, xyz) = chip.observed_byte(result as u8)?;
        let slot = self.compasses.iter().position(|&a| a == address)?;
        Some((slot as u8, meta, xyz))
    }

    pub fn dldo3_mv(&self) -> u32 {
        self.arisc.axp.dldo3_mv()
    }

    pub fn dldo_outputs_mv(&self) -> [u32; 4] {
        self.arisc.axp.dldo_outputs_mv()
    }

    fn power_compasses(&mut self) {
        let supply = self.dldo3_mv();
        for address in self.compasses {
            if let Some(chip) = self.twi.target(address) {
                let powered = supply >= chip.min_mv();
                chip.power(powered);
                self.twi.set_power(address, powered);
            }
        }
    }

    /// Latch the SoC timers' expiries up to AP tick `now` and drive their
    /// interrupt lines.
    pub fn advance_timers(&mut self, now: u64) {
        self.tick = now;
        self.timers.advance(now);
        self.update_timer_irqs();
    }

    /// AP tick of the next SoC timer interrupt, which bounds an idle jump.
    pub fn next_timer_interrupt(&self) -> Option<u64> {
        self.timers.next_interrupt()
    }

    fn update_timer_irqs(&mut self) {
        for index in 0..2 {
            self.gic.line(timer::IRQ + index, self.timers.line(index));
        }
    }

    /// Borrow the CPU's physical SRAM only for an ARISC doorbell or control
    /// write. Deliver power changes before the next guest bus access.
    pub fn write_arisc(&mut self, addr: u32, value: u32, low: &mut [u8]) -> arisc::Effects {
        let before = self.dldo3_mv();
        let clock = self.arisc.cpu_khz();
        let effects = self.arisc.write(addr, value, low);
        self.gic.line(arisc::IRQ, self.arisc.irq());
        if self.dldo3_mv() != before {
            self.power_compasses();
        }
        if clock != self.arisc.cpu_khz() {
            if let Some(pll) = self.arisc.cpu_khz().and_then(cpu_pll) {
                self.reg.insert(CCU_BASE, pll);
            }
        }
        effects
    }

    /// If this read acknowledged a TWI interrupt, expose its bus state for
    /// tracing without reading a second byte from any FIFO.
    pub fn twi_ack(&self, addr: u32, result: u32) -> Option<(u8, u8)> {
        (addr == GIC_BASE + 0x100c && result == TWI_IRQ as u32)
            .then(|| (self.twi.read(16) as u8, self.twi.read(8) as u8))
    }

    pub fn with_sid_file(path: &std::path::Path) -> Result<Self, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("read R16 SID file: {e}"))?;
        let bytes: [u8; 16] = bytes.try_into().map_err(|_| "R16 SID file must contain 16 bytes")?;
        let mut sid = [0; 4];
        for (i, word) in sid.iter_mut().enumerate() {
            *word = u32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap());
        }
        Ok(Self { sid: Some(sid), ..Self::default() })
    }

    pub fn sid_words(&self) -> Option<[u32; 4]> {
        self.sid
    }

    pub fn attach_emmc(&mut self, disk: disk::Disk) {
        self.emmc = Some(Box::new(mmc::Mmc::new(disk)));
    }

    /// Whether a store to `address` belongs to [`Self::write_emmc`].
    pub fn emmc_handles(&self, address: u32) -> bool {
        self.emmc.is_some() && mmc::Mmc::handles(address)
    }

    /// A store to the card's controller, whose DMA reaches guest memory.
    pub fn write_emmc(&mut self, address: u32, value: u32, memory: &mut dyn mmc::GuestMemory) {
        if let Some(emmc) = self.emmc.as_mut() {
            emmc.write(address, value, memory);
            self.gic.line(mmc::IRQ, emmc.irq());
        }
    }

    fn stored(&self, addr: u32) -> u32 {
        self.reg.get(&addr).copied().unwrap_or_else(|| match addr {
            // Assumed bootloader state: CPU on PLL1 at 600 MHz, AXI / 2.
            CCU_BASE => 0x8000_1800,
            a if a == CCU_BASE + 0x50 => 0x0002_0001,
            _ => 0,
        })
    }

    /// Interrupt-enable register as last written by the guest.
    pub fn ier(&self, port: usize) -> u32 {
        self.stored(UART_BASE + port as u32 * UART_STRIDE + 4)
    }

    fn update_uart_irq(&mut self, port: usize, ier: u32) {
        let rx = ier & 1 != 0 && self.queues.get(port).is_some_and(|q| !q.is_empty());
        self.gic.line(UART_IRQ + port, rx || self.thre[port]);
    }

    /// Share of each PWM0 period that PH0 spends high, as the guest last
    /// programmed the channel. `None` while the channel is gated or disabled,
    /// or while PH0 is not routed to it: the pin floats then.
    pub fn pwm0_high(&self) -> Option<f64> {
        let control = self.stored(PWM_BASE);
        let routed = self.stored(PH_CFG0) & 7 == 2;
        if control & 0x50 != 0x50 || !routed {
            return None;
        }
        let period = self.stored(PWM_BASE + 4);
        let whole = f64::from((period >> 16) + 1);
        let active = (f64::from(period & 0xffff) / whole).min(1.0);
        // Bit 5 picks the level of the active part of the period.
        Some(if control & 0x20 != 0 { active } else { 1.0 - active })
    }

    fn uart(addr: u32) -> Option<(usize, u32, u32)> {
        let off = addr.checked_sub(UART_BASE)?;
        let port = (off / UART_STRIDE) as usize;
        (port < UART_PORTS).then_some((port, addr & !(UART_STRIDE - 1), off % UART_STRIDE))
    }

    pub fn read(&mut self, addr: u32) -> u32 {
        if let Some(sid) = self.sid {
            if (SID_BASE..SID_BASE + 16).contains(&addr) && addr % 4 == 0 {
                return sid[((addr - SID_BASE) / 4) as usize];
            }
        }
        if (TWI1..TWI1 + 0x400).contains(&addr) {
            return self.twi.read(addr - TWI1);
        }
        if let Some(emmc) = self.emmc.as_mut().filter(|_| mmc::Mmc::handles(addr)) {
            return emmc.read(addr);
        }
        if timer::Timers::handles(addr) {
            return self.timers.read(addr, self.tick);
        }
        if let Some(value) = self.arisc.read(addr) {
            return value;
        }
        if (SD_BASE..SD_BASE + 0x4000).contains(&addr) {
            match addr & 0xfff {
                0x18 => return self.stored(addr) & 0x7fff_ffff,
                0 => return self.stored(addr) & !7,
                _ => {}
            }
        }
        if (CCU_BASE..=CCU_BASE + 0x48).contains(&addr) && addr % 8 == 0 {
            // PLL lock is immediate in the absence of a clock model.
            return self.stored(addr) | 0x1000_0000;
        }
        if (GIC_BASE..GIC_BASE + 0x2000).contains(&addr) {
            return self.gic.read(addr - GIC_BASE);
        }
        let Some((port, base, off)) = Self::uart(addr) else {
            return self.stored(addr);
        };
        if matches!(off, 0 | 4) && self.stored(base + 12) & 0x80 != 0 {
            // Divisor latch, kept apart from the data and enable registers.
            return self.stored(addr + 0x200);
        }
        if self.queues.get(port).is_some_and(|queue| !queue.is_empty()) {
            match off {
                0 => {
                    let byte = self.queues[port].pop_front().unwrap_or(0);
                    if self.queues[port].is_empty() {
                        self.gic.line(UART_IRQ + port, self.thre[port]);
                        self.uart0_drained |= port == 0;
                    }
                    return byte.into();
                }
                0x14 => return 0x61,
                0x7c => return 14,
                0x84 => return self.queues[port].len().min(32) as u32,
                8 if self.stored(base + 4) & 1 != 0 => return 0xc4,
                _ => {}
            }
        }
        match off {
            8 => {
                // RX is higher priority. Only a read identifying THRE
                // acknowledges the transmit interrupt.
                self.gic.line(UART_IRQ + port, false);
                if std::mem::take(&mut self.thre[port]) {
                    0xc2
                } else {
                    0xc1
                }
            }
            0x14 => 0x60,
            0x7c => 6,
            _ => self.stored(addr),
        }
    }

    /// Observe the driven state at PG13 (PIO bank G, pin 5 in CFG1).
    /// When not configured as a GPIO output, the model uses idle deasserted.
    pub fn write_output(&mut self, addr: u32, value: u32) -> Option<BoardOutput> {
        self.write_output_at(addr, value, self.tick)
    }

    pub fn write_output_at(&mut self, addr: u32, value: u32, tick: u64) -> Option<BoardOutput> {
        const PG: u32 = 0x01c2_0800 + 6 * 0x24;
        const CFG1: u32 = PG + 4;
        const DATA: u32 = PG + 0x10;
        if !matches!(addr, CFG1 | DATA) {
            return self.write_at(addr, value, tick).map(|p| BoardOutput::Uart(p as u8));
        }
        let driven = |io: &Self| {
            (io.stored(CFG1) >> 20) & 7 == 1 && io.stored(DATA) & (1 << 13) != 0
        };
        let before = driven(self);
        self.write_at(addr, value, tick);
        let after = driven(self);
        (before != after).then_some(BoardOutput::McuIdle(after))
    }

    /// Store a guest write. Returns the UART port when the write put a byte
    /// on a transmit line; the caller forwards the byte (`value as u8`).
    pub fn write(&mut self, addr: u32, value: u32) -> Option<usize> {
        self.write_at(addr, value, self.tick)
    }

    pub fn write_at(&mut self, addr: u32, value: u32, tick: u64) -> Option<usize> {
        if (TWI1..TWI1 + 0x400).contains(&addr) {
            self.twi.write(addr - TWI1, value, tick);
            self.gic.line(TWI_IRQ, self.twi.irq());
            return None;
        }
        if timer::Timers::handles(addr) {
            self.timers.write(addr, value, tick);
            self.update_timer_irqs();
            return None;
        }
        if (GIC_BASE..GIC_BASE + 0x2000).contains(&addr) {
            self.gic.write(addr - GIC_BASE, value);
            // These are level sources. A newly completed byte can already
            // be pending when the guest writes EOI for its predecessor.
            if addr == GIC_BASE + 0x1010 {
                match (value & 1023) as usize {
                    TWI_IRQ => self.gic.line(TWI_IRQ, self.twi.irq()),
                    mmc::IRQ => self.gic.line(mmc::IRQ, self.emmc.as_ref().is_some_and(|m| m.irq())),
                    arisc::IRQ => self.gic.line(arisc::IRQ, self.arisc.irq()),
                    irq if (timer::IRQ..timer::IRQ + 2).contains(&irq) => self.update_timer_irqs(),
                    irq if (UART_IRQ..UART_IRQ + UART_PORTS).contains(&irq) => {
                        let port = irq - UART_IRQ;
                        self.update_uart_irq(port, self.ier(port));
                    }
                    _ => {}
                }
            }
            return None;
        }
        let mut sent = None;
        if let Some((port, base, off)) = Self::uart(addr) {
            if matches!(off, 0 | 4) {
                if self.stored(base + 12) & 0x80 != 0 {
                    self.reg.insert(addr + 0x200, value);
                    return None;
                }
                if off == 0 {
                    self.uart_tx[port] += 1;
                    sent = Some(port);
                }
                let prev = self.stored(base + 4);
                let ier = if off == 4 { value } else { prev };
                if ier & 2 == 0 {
                    self.thre[port] = false;
                } else if off == 0 || prev & 2 == 0 {
                    self.thre[port] = true;
                }
                self.update_uart_irq(port, ier);
            }
        }
        self.reg.insert(addr, value);
        sent
    }
}

/// PLL1 divider readback on a DVFS transition. See the Linux A33 CCU
/// driver. This does not change the simulator's AP instruction budget.
fn cpu_pll(khz: u32) -> Option<u32> {
    for p in 0..=2 {
        for m in 1..=4 {
            for k in 1..=4 {
                let numerator = u64::from(khz) * (1 << p) * u64::from(m);
                let divisor = 24_000 * u64::from(k);
                let n = (numerator / divisor) as u32;
                if numerator % divisor == 0 && (1..=32).contains(&n) {
                    return Some(0x8000_0000 | p << 16 | (n - 1) << 8 | (k - 1) << 4 | (m - 1));
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qmc_trace_needs_six_guest_data_reads_and_keeps_each_chip_separate() {
        const DATA: u32 = TWI1 + 8;
        const CTL: u32 = TWI1 + 12;
        const STATUS: u32 = TWI1 + 16;
        let part = qmc::Characteristics {
            noise_rms_ut: [0.; 3], offset_limit_ut: 0., min_mv: 0, ..qmc::TEST_PART
        };
        let mut io = DeviceIo::new();
        io.install_compasses([44,45], [1,2], [[0;3];2], [part;2]);
        io.set_fields(0, [[10.,-5.,1.], [1.,4.,-7.]]);
        for (addr, ctl) in [(44, 0x1d), (45, 0x0d)] {
            let chip = io.twi.target(addr).unwrap();
            chip.start(false);
            chip.write(9, 0);
            chip.write(ctl, 0);
            chip.stop();
        }
        let mut burst = |tick, addr: u32, n, skip| {
            io.write_at(CTL, 0x60, tick);
            for byte in [addr << 1, 0] {
                io.write_at(DATA, byte, tick);
                io.write_at(CTL, 0x48, tick);
            }
            io.write_at(CTL, 0x68, tick);
            io.write_at(DATA, (addr << 1) | 1, tick);
            io.write_at(CTL, 0x48, tick);
            assert_eq!(io.read(STATUS), 0x40);
            let mut observed = None;
            let mut actual = Vec::new();
            for i in 0..n {
                let last = i + 1 == n;
                io.write_at(CTL, if last { 0x48 } else { 0x4c }, tick);
                assert_eq!(io.read(STATUS), if last { 0x58 } else { 0x50 });
                assert_eq!(io.observed_qmc(STATUS, 0), None);
                if i == skip { continue; }
                let result = io.read(DATA);
                actual.push(result as u8);
                if let Some(record) = io.observed_qmc(DATA, result) {
                    assert_eq!(i, 5);
                    assert_eq!(record.2.as_slice(), actual);
                    assert_eq!(observed.replace(record), None);
                }
                assert_eq!(io.read(DATA), result);
                assert_eq!(io.observed_qmc(DATA, result), None);
            }
            io.write_at(CTL, 0x58, tick);
            observed.map(|(slot, meta, bytes)| {
                let xyz: [i16; 3] = std::array::from_fn(|i| i16::from_le_bytes([bytes[2*i], bytes[2*i+1]]));
                (slot, meta, xyz)
            })
        };
        assert_eq!(burst(120000, 44, 7, -1), Some((0, 0x29, [250,-125,25])));
        assert_eq!(burst(120000, 45, 6, -1), Some((1, 0x21, [100,400,-700])));
        assert_eq!(burst(120001, 44, 6, -1), Some((0, 0x28, [250,-125,25]))); // stale
        assert_eq!(burst(240000, 44, 5, -1), None); // STOP before Z MSB
        assert_eq!(burst(240000, 45, 6, 2), None); // skipped a DATA read
        assert_eq!(burst(240001, 45, 6, 5), None); // fetched by controller only
    }

    #[test]
    fn idle_pin_follows_both_mux_and_data_but_not_its_neighbours() {
        use BoardOutput::McuIdle;
        let mut io = DeviceIo::new();
        const CFG: u32 = 0x01c2_08dc;
        const DAT: u32 = 0x01c2_08e8;
        assert_eq!(io.write_output(DAT, 1 << 13), None);
        assert_eq!(io.write_output(CFG, 2 << 20), None); // alternate function
        assert_eq!(io.write_output(CFG, 1 << 20), Some(McuIdle(true)));
        assert_eq!(io.write_output(DAT, 3 << 13), None);
        assert_eq!(io.write_output(CFG, (1 << 20) | (1 << 16)), None);
        assert_eq!(io.write_output(CFG, 0), Some(McuIdle(false)));
        assert_eq!(io.read(DAT), 3 << 13);
        assert_eq!(io.uart_tx, [0; 5]);
    }

    fn enabled_gic() -> Gic {
        let mut gic = Gic::default();
        gic.write(0, 1);
        gic.write(0x1000, 1);
        gic
    }

    #[test]
    fn highest_irq_survives_acknowledge_and_eoi() {
        let mut gic = enabled_gic();
        gic.line(159, true);
        assert_eq!(gic.best(), SPURIOUS);
        gic.write(0x110, 1 << 31);
        assert_eq!(gic.read(0x210), 1 << 31);
        assert_eq!(gic.read(0x101c), 159);
        assert_eq!(gic.read(0x100c), 159);
        assert_eq!(gic.read(0x210), 0);
        assert_eq!(gic.read(0x310), 1 << 31);
        assert!(gic.pending_active(159));
        gic.line(1, true);
        assert_eq!(gic.best(), SPURIOUS);
        gic.write(0x1010, 1023);
        assert_eq!(gic.best(), SPURIOUS);
        gic.write(0x1010, 159);
        assert!(!gic.pending_active(159));
        assert_eq!(gic.best(), 1);
    }

    #[test]
    fn priority_mask_ties_and_set_clear_aliases() {
        let mut gic = enabled_gic();
        gic.write(0x110, 3);
        gic.write(0x210, 3);
        gic.write(0x480, 0x0000_2020);
        assert_eq!(gic.best(), 128);
        gic.write(0x1004, 0x20);
        assert_eq!(gic.best(), SPURIOUS);
        gic.write(0x480, 0x0000_1020);
        assert_eq!(gic.best(), 129);
        gic.write(0x190, 2);
        assert_eq!(gic.read(0x110), 1);
        gic.write(0x290, 1);
        assert_eq!(gic.read(0x210), 2);
        assert_eq!(gic.best(), SPURIOUS);
    }

    #[test]
    fn divisor_access_is_not_serial_traffic() {
        let mut io = DeviceIo::new();
        let base = UART_BASE + 2 * UART_STRIDE;
        assert_eq!(io.write(base + 4, 1), None);
        assert_eq!(io.write(base + 12, 0x83), None);
        assert_eq!(io.write(base, 0x34), None);
        assert_eq!(io.write(base + 4, 0x12), None);
        assert_eq!(io.read(base), 0x34);
        assert_eq!(io.read(base + 4), 0x12);
        assert_eq!(io.ier(2), 1);
        assert_eq!(io.uart_tx[2], 0);
        io.write(base + 12, 3);
        assert_eq!(io.read(base + 4), 1);
    }

    #[test]
    fn receive_status_follows_the_fifo_and_the_last_byte_drops_the_line() {
        let mut io = DeviceIo::new();
        let base = UART_BASE + UART_STRIDE;
        assert_eq!(io.read(base + 0x14), 0x60);
        assert_eq!(io.read(base + 0x7c), 6);
        assert_eq!(io.read(base + 8), 0xc1);
        io.queues[1].extend(0..40);
        io.gic.line(33, true);
        assert_eq!(io.read(base + 0x14), 0x61);
        assert_eq!(io.read(base + 0x7c), 14);
        assert_eq!(io.read(base + 0x84), 32);
        // Without the receive enable the identification falls back to the latch.
        assert_eq!(io.read(base + 8), 0xc1);
        assert!(!io.gic.pending_active(33));
        io.write(base + 4, 1);
        io.gic.line(33, true);
        assert_eq!(io.read(base + 8), 0xc4);
        assert!(io.gic.pending_active(33));
        for expected in 0..40 {
            assert!(io.gic.pending_active(33));
            assert_eq!(io.read(base), expected);
        }
        assert!(!io.gic.pending_active(33));
        assert!(!io.uart0_drained);
        assert_eq!(io.read(base + 0x84), 0);
    }

    #[test]
    fn transmit_latches_the_line_only_while_its_interrupt_is_enabled() {
        let mut io = DeviceIo::new();
        let base = UART_BASE + 2 * UART_STRIDE;
        assert_eq!(io.write(base, 0x41), Some(2));
        assert!(!io.gic.pending_active(34));
        assert_eq!(io.write(base + 4, 2), None);
        assert!(io.gic.pending_active(34));
        assert_eq!(io.read(base + 8), 0xc2);
        assert_eq!(io.read(base + 8), 0xc1);
        assert_eq!(io.write(base, 0x42), Some(2));
        assert!(io.gic.pending_active(34));
        io.write(base + 4, 1);
        assert!(!io.gic.pending_active(34));
        assert_eq!(io.uart_tx[2], 2);
        assert_eq!(io.uart_tx[0], 0);
    }

    #[test]
    fn uart_tx_empty_latch_is_acknowledged_only_once_even_during_an_active_irq() {
        let mut io = DeviceIo::new();
        io.gic = enabled_gic();
        let port = UART_BASE + 2 * UART_STRIDE;
        io.gic.write(0x104, 4);
        io.write(port + 4, 7);
        assert_eq!(io.read(GIC_BASE + 0x100c), 34);
        assert_eq!(io.read(port + 8), 0xc2);
        assert_eq!(io.read(port + 8), 0xc1);
        // Other enable bits do not create new empty-transmitter events.
        io.write(port + 4, 3);
        assert_eq!(io.read(port + 8), 0xc1);
        io.write(port + 4, 1);
        io.write(port + 4, 3);
        assert_eq!(io.read(port + 8), 0xc2);
        assert_eq!(io.read(port + 8), 0xc1);
        // A new THR write drains while this interrupt is still being handled.
        assert_eq!(io.write(port, 0x41), Some(2));
        io.write(GIC_BASE + 0x1010, 34);
        assert_eq!(io.read(GIC_BASE + 0x100c), 34);
        assert_eq!(io.read(port + 8), 0xc2);
        io.write(GIC_BASE + 0x1010, 34);
        assert_eq!(io.gic.best(), SPURIOUS);
        // THRE is now acknowledged. An RX interrupt cannot resurrect it.
        io.queues[2].push_back(0x42);
        io.gic.line(34, true);
        assert_eq!(io.read(GIC_BASE + 0x100c), 34);
        assert_eq!(io.read(port + 8), 0xc4);
        assert_eq!(io.read(port), 0x42);
        assert_eq!(io.read(port + 8), 0xc1);
        io.write(GIC_BASE + 0x1010, 34);
        assert_eq!(io.gic.best(), SPURIOUS);
    }

    #[test]
    fn uart_rx_precedes_thre_without_losing_either_cause_across_eoi() {
        for index in 0..3 {
            for eoi_first in [true, false] {
                let mut io = DeviceIo::new();
                io.gic = enabled_gic();
                let port = UART_BASE + index as u32 * UART_STRIDE;
                let irq = (UART_IRQ + index) as u32;
                io.gic.write(0x104, 1 << index);
                io.write(port + 4, 7);
                io.queues[index].extend([0x41, 0x42]);
                io.gic.line(irq as usize, true);
                io.write(port + 4, 5);
                assert_eq!(io.read(GIC_BASE + 0x100c), irq);
                assert_eq!(io.read(port + 8), 0xc4);
                assert_eq!(io.read(port), 0x41);
                io.write(GIC_BASE + 0x1010, irq);
                // One RX byte still pending, now re-enable THRE.
                assert_eq!(io.read(GIC_BASE + 0x100c), irq);
                io.write(port + 4, 7);
                assert_eq!(io.read(port + 8), 0xc4);
                assert_eq!(io.read(port), 0x42);
                if eoi_first {
                    io.write(GIC_BASE + 0x1010, irq);
                    assert_eq!(io.read(GIC_BASE + 0x100c), irq);
                }
                assert_eq!(io.read(port + 8), 0xc2);
                assert_eq!(io.read(port + 8), 0xc1);
                io.write(GIC_BASE + 0x1010, irq);
                assert_eq!(io.gic.best(), SPURIOUS);
            }
        }
    }

    #[test]
    fn console_input_raises_its_line_and_reports_the_drain() {
        let mut io = DeviceIo::new();
        io.queues[0].push_back(b'x');
        io.write(UART_BASE + 4, 1);
        assert!(io.gic.pending_active(32));
        assert_eq!(io.write(UART_BASE, b'>'.into()), Some(0));
        assert_eq!(io.read(UART_BASE), b'x'.into());
        assert!(io.uart0_drained);
        assert!(!io.gic.pending_active(32));
        // Ports without a transport still answer as an idle transmitter.
        let spare = UART_BASE + 4 * UART_STRIDE;
        assert_eq!(io.write(spare, 1), Some(4));
        assert_eq!(io.uart_tx[4], 1);
        assert_eq!(io.read(spare + 0x14), 0x60);
    }

    #[test]
    fn pwm0_reports_the_high_share_only_while_the_pin_carries_it() {
        // The writes of the OEM kernel when the application starts the LDS
        // motor, and the pin release that follows a stop.
        let mut io = DeviceIo::new();
        assert_eq!(io.pwm0_high(), None);
        io.write(PWM_BASE, 0x0f);
        io.write(PWM_BASE + 4, 0x04af_000c);
        io.write(PH_CFG0, 0x0022_0002);
        assert_eq!(io.pwm0_high(), None);
        io.write(PWM_BASE, 0x5f);
        assert_eq!(io.pwm0_high(), Some(0.99));
        io.write(PWM_BASE + 4, 0x04af_0168);
        assert_eq!(io.pwm0_high(), Some(0.7));
        io.write(PWM_BASE, 0x7f);
        assert_eq!(io.pwm0_high(), Some(0.3));
        io.write(PH_CFG0, 0x0022_0007);
        assert_eq!(io.pwm0_high(), None);
    }

    #[test]
    fn clock_and_storage_controller_masks() {
        let mut io = DeviceIo::new();
        io.write(CCU_BASE + 0x28, 0x8000_0000);
        assert_eq!(io.read(CCU_BASE + 0x28), 0x9000_0000);
        assert_eq!(io.read(CCU_BASE + 0x2c), 0);
        io.write(SD_BASE + 0x1000, 0xffff_ffff);
        io.write(SD_BASE + 0x1018, 0xffff_ffff);
        io.write(SD_BASE + 0x1038, 0xffff_ffff);
        assert_eq!(io.read(SD_BASE + 0x1000), 0xffff_fff8);
        assert_eq!(io.read(SD_BASE + 0x1018), 0x7fff_ffff);
        assert_eq!(io.read(SD_BASE + 0x1038), 0xffff_ffff);
    }
}

#[cfg(test)]
mod board_tests;
