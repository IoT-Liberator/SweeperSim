// SPDX-License-Identifier: MIT OR Apache-2.0
//! GICv2, non-nested: distributor at +0, CPU interface at +0x1000. Interrupts
//! 0..32 and the CPU interface are banked per CPU. With one CPU the target
//! registers are ignored and read as that CPU.

use std::collections::HashMap;

const IRQ_COUNT: usize = 160;
const IRQ_WORDS: usize = IRQ_COUNT / 32;
const PRIVATE: usize = 32;
const SGIS: usize = 16;
const SPURIOUS: usize = 1023;

/// What one CPU has for itself.
struct Cpu {
    enable: u32,
    pending: u32,
    priority: [u8; PRIVATE],
    /// The CPUs that raised each software interrupt and were not yet heard.
    senders: [u8; SGIS],
    active: [u32; IRQ_WORDS],
    reg: HashMap<u32, u32>,
}

impl Cpu {
    fn new() -> Self {
        Self {
            enable: 0xffff,
            pending: 0,
            priority: [0; PRIVATE],
            senders: [0; SGIS],
            active: [0; IRQ_WORDS],
            reg: HashMap::from([(0x1004, 0xff)]),
        }
    }
}

/// Each bitmap covers all five IRQ words; word 0 of the shared ones is unused.
pub struct Gic {
    cpus: Vec<Cpu>,
    enable: [u32; IRQ_WORDS],
    pending: [u32; IRQ_WORDS],
    priority: [u8; IRQ_COUNT],
    targets: [u8; IRQ_COUNT],
    reg: HashMap<u32, u32>,
}

impl Default for Gic {
    fn default() -> Self {
        Self::for_cpus(1)
    }
}

impl Gic {
    /// The controller of 1 to 8 CPUs. The methods without a CPU are CPU 0's.
    pub fn for_cpus(count: usize) -> Self {
        let count = count.clamp(1, 8);
        let lines = 4 | (count as u32 - 1) << 5;
        Self {
            cpus: (0..count).map(|_| Cpu::new()).collect(),
            enable: [0; IRQ_WORDS],
            pending: [0; IRQ_WORDS],
            priority: [0; IRQ_COUNT],
            targets: [0; IRQ_COUNT],
            reg: HashMap::from([(4, lines), (8, 0x0200_043b)]),
        }
    }

    /// The level of a shared interrupt, or of a private one of CPU 0.
    #[inline]
    pub fn line(&mut self, irq: usize, level: bool) {
        if irq < PRIVATE {
            self.private_line(0, irq, level);
        } else if let Some(word) = self.pending.get_mut(irq / 32) {
            set(word, 1 << (irq % 32), level);
        }
    }

    /// The level of one CPU's own interrupt, below 32.
    #[inline]
    pub fn private_line(&mut self, cpu: usize, irq: usize, level: bool) {
        set(&mut self.cpus[cpu].pending, 1 << (irq % 32), level);
    }

    pub fn pending_active(&self, irq: usize) -> bool {
        let word = irq / 32;
        if word >= IRQ_WORDS {
            return false;
        }
        let pending = if word == 0 {
            self.cpus[0].pending
        } else {
            self.pending[word]
        };
        (pending | self.active(word, 0)) & (1 << (irq % 32)) != 0
    }

    /// Word `word` of the active bits as `cpu` reads them.
    fn active(&self, word: usize, cpu: usize) -> u32 {
        if word == 0 {
            self.cpus[cpu].active[0]
        } else {
            self.cpus.iter().fold(0, |all, c| all | c.active[word])
        }
    }

    pub fn best(&self) -> usize {
        self.best_for(0)
    }

    /// The interrupt `cpu` would be given now, or 1023.
    pub fn best_for(&self, cpu: usize) -> usize {
        let own = &self.cpus[cpu];
        let register = |map: &HashMap<u32, u32>, off| map.get(&off).copied().unwrap_or(0);
        if own.active.iter().any(|&word| word != 0)
            || register(&self.reg, 0) & register(&own.reg, 0x1000) & 1 == 0
        {
            return SPURIOUS;
        }

        let mut best = SPURIOUS;
        let mut limit = register(&own.reg, 0x1004) as u8;
        for word in 0..IRQ_WORDS {
            let mut ready = if word == 0 {
                own.pending & own.enable
            } else {
                self.pending[word] & self.enable[word] & !self.active(word, cpu)
            };
            while ready != 0 {
                let irq = word * 32 + ready.trailing_zeros() as usize;
                ready &= ready - 1;
                let (priority, mine) = if word == 0 {
                    (own.priority[irq], true)
                } else {
                    let mine = self.cpus.len() == 1 || self.targets[irq] & (1 << cpu) != 0;
                    (self.priority[irq], mine)
                };
                if mine && priority < limit {
                    best = irq;
                    limit = priority;
                }
            }
        }
        best
    }

    pub fn read(&mut self, off: u32) -> u32 {
        self.read_by(0, off)
    }

    pub fn read_by(&mut self, cpu: usize, off: u32) -> u32 {
        match off {
            0x100c => self.acknowledge(cpu),
            0x1018 => 0xff,
            0x101c => self.best_for(cpu) as u32,
            0x800..=0x81f => 0x0101_0101 << cpu,
            0x820..=0x89f if self.cpus.len() == 1 => 0x0101_0101,
            0x820..=0x89f => word_of(&self.targets[(off - 0x800) as usize..]),
            0x100..=0x3ff => {
                let bits = |word: usize| match (off >> 8, word) {
                    (_, IRQ_WORDS..) => 0,
                    (1, 0) => self.cpus[cpu].enable,
                    (1, _) => self.enable[word],
                    (2, 0) => self.cpus[cpu].pending,
                    (2, _) => self.pending[word],
                    _ => self.active(word, cpu),
                };
                let word = ((off & 0x7f) / 4) as usize;
                let shift = (off & 3) * 8;
                let low = bits(word) >> shift;
                if shift == 0 {
                    low
                } else {
                    low | (bits(word + 1) << (32 - shift))
                }
            }
            0x400..=0x41f => word_of(&self.cpus[cpu].priority[(off - 0x400) as usize..]),
            0x420..=0x49f => word_of(&self.priority[(off - 0x400) as usize..]),
            0x1000.. => self.cpus[cpu].reg.get(&off).copied().unwrap_or(0),
            _ => self.reg.get(&off).copied().unwrap_or(0),
        }
    }

    fn acknowledge(&mut self, cpu: usize) -> u32 {
        let irq = self.best_for(cpu);
        if irq == SPURIOUS {
            return irq as u32;
        }
        self.cpus[cpu].active[irq / 32] |= 1 << (irq % 32);
        if irq >= SGIS {
            if irq < PRIVATE {
                self.private_line(cpu, irq, false);
            } else {
                self.line(irq, false);
            }
            return irq as u32;
        }
        let senders = self.cpus[cpu].senders[irq];
        let sender = senders.trailing_zeros() % 8;
        self.cpus[cpu].senders[irq] = senders & (senders.wrapping_sub(1));
        if self.cpus[cpu].senders[irq] == 0 {
            self.private_line(cpu, irq, false);
        }
        irq as u32 | sender << 10
    }

    fn software_interrupt(&mut self, from: usize, value: u32) {
        let irq = (value & 15) as usize;
        let targets = match value >> 24 & 3 {
            0 => value >> 16,
            1 => !(1 << from),
            2 => 1 << from,
            _ => 0,
        };
        for (cpu, to) in self.cpus.iter_mut().enumerate() {
            if targets & (1 << cpu) != 0 {
                to.senders[irq] |= 1 << from;
                to.pending |= 1 << irq;
            }
        }
    }

    pub fn write(&mut self, off: u32, value: u32) {
        self.write_by(0, off, value)
    }

    pub fn write_by(&mut self, cpu: usize, off: u32, value: u32) {
        self.store_by(cpu, off, 4, value)
    }

    /// A store of `size` bytes by `cpu`. The priority and target registers
    /// have a byte for each interrupt and take one alone; a narrow store to
    /// any other register counts as a word.
    pub fn store_by(&mut self, cpu: usize, off: u32, size: u8, value: u32) {
        match off {
            0x1010 => {
                let irq = (value & 1023) as usize;
                if let Some(word) = self.cpus[cpu].active.get_mut(irq / 32) {
                    *word &= !(1 << (irq % 32));
                }
            }
            0xf00 => self.software_interrupt(cpu, value),
            0x100..=0x3ff => {
                let index = ((off & 0x7f) / 4) as usize;
                if index >= IRQ_WORDS {
                    return;
                }
                let raise = off & 0x80 == 0;
                let own = &mut self.cpus[cpu];
                let word = match (off >> 8, index) {
                    (1, 0) => &mut own.enable,
                    (1, _) => &mut self.enable[index],
                    (2, 0) => &mut own.pending,
                    (2, _) => &mut self.pending[index],
                    _ => &mut own.active[index],
                };
                set(word, value, raise);
            }
            0x400..=0x49f | 0x820..=0x89f => {
                let start = (off & 0xff) as usize;
                let registers: &mut [u8] = match off {
                    0x400..=0x41f => &mut self.cpus[cpu].priority,
                    0x420..=0x49f => &mut self.priority,
                    _ => &mut self.targets,
                };
                let stored = if size == 1 { 1 } else { 4 };
                for (to, byte) in registers[start..]
                    .iter_mut()
                    .zip(value.to_le_bytes())
                    .take(stored)
                {
                    *to = byte;
                }
            }
            0x1000.. => {
                self.cpus[cpu].reg.insert(off, value);
            }
            _ => {
                self.reg.insert(off, value);
            }
        }
    }
}

/// Up to four byte registers as one word.
fn word_of(registers: &[u8]) -> u32 {
    let mut bytes = [0; 4];
    for (byte, register) in bytes.iter_mut().zip(registers) {
        *byte = *register;
    }
    u32::from_le_bytes(bytes)
}

fn set(word: &mut u32, bits: u32, level: bool) {
    if level {
        *word |= bits;
    } else {
        *word &= !bits;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
