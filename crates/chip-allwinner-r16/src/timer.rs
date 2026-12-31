// SPDX-License-Identifier: MIT OR Apache-2.0
//! The two A33 general-purpose timers, TMR0 and TMR1.
//!
//! Down counters with a reload value, an interrupt status latch and a shared
//! enable register (Allwinner A33 user manual, "Timer"). Time is the AP
//! virtual clock at 24 MHz, the same count the ARM generic timer reads; the
//! model never looks at host time. Linux on the S50 runs its 1 ms software
//! timers from TMR1, among them the delayed wake-up of a process blocked in
//! `poll` on the MCU serial buffer.
//!
//! Not modelled: the current value is not writable, and the low-speed
//! oscillator is taken as exactly 32768 Hz.

use crate::TICKS_PER_SECOND;

/// Offset of the timer block in physical address space.
pub const BASE: u32 = 0x01c2_0c00;
/// GIC interrupt of TMR0; TMR1 is the next one.
pub const IRQ: usize = 50;

const ENABLE: u32 = 1;
const RELOAD: u32 = 2;
const SINGLE: u32 = 0x80;

#[derive(Default)]
struct Channel {
    control: u32,
    interval: u32,
    /// Counts left while stopped.
    left: u64,
    /// AP tick of the next expiry while running.
    expiry: Option<u64>,
}

impl Channel {
    /// AP ticks per count, as a fraction.
    fn rate(&self) -> (u64, u64) {
        let prescale = 1u64 << ((self.control >> 4) & 7);
        match (self.control >> 2) & 3 {
            0 => (prescale * TICKS_PER_SECOND, 32_768),
            _ => (prescale, 1),
        }
    }

    fn ticks(&self, counts: u64) -> u64 {
        let (num, den) = self.rate();
        (counts.max(1) * num).div_ceil(den)
    }

    fn current(&self, now: u64) -> u64 {
        let (num, den) = self.rate();
        self.expiry
            .map_or(self.left, |at| at.saturating_sub(now) * den / num)
    }

    fn set_control(&mut self, value: u32, now: u64) {
        let mut left = self.current(now);
        self.control = value & !RELOAD;
        if value & RELOAD != 0 {
            left = self.interval.into();
        }
        self.left = left;
        let running = value & ENABLE != 0;
        // A write that neither starts, stops nor reloads keeps the phase.
        if !running {
            self.expiry = None;
        } else if self.expiry.is_none() || value & RELOAD != 0 {
            self.expiry = Some(now + self.ticks(left));
        }
    }

    /// Whether the counter reached zero up to `now`.
    fn advance(&mut self, now: u64) -> bool {
        let Some(at) = self.expiry.filter(|&at| at <= now) else {
            return false;
        };
        if self.control & SINGLE != 0 {
            self.control &= !ENABLE;
            self.left = 0;
            self.expiry = None;
        } else {
            let period = self.ticks(self.interval.into());
            self.expiry = Some(at + ((now - at) / period + 1) * period);
        }
        true
    }
}

#[derive(Default)]
pub struct Timers {
    enable: u32,
    status: u32,
    channel: [Channel; 2],
}

impl Timers {
    /// The registers modelled here. The rest of the block (watchdog, AVS)
    /// stays with the caller.
    pub fn handles(addr: u32) -> bool {
        matches!(
            addr.wrapping_sub(BASE),
            0x00 | 0x04 | 0x10 | 0x14 | 0x18 | 0x20 | 0x24 | 0x28
        )
    }

    /// Latch every expiry up to `now`.
    pub fn advance(&mut self, now: u64) {
        for (i, channel) in self.channel.iter_mut().enumerate() {
            if channel.advance(now) {
                self.status |= 1 << i;
            }
        }
    }

    /// Level of the interrupt of TMR0 or TMR1.
    pub fn line(&self, index: usize) -> bool {
        self.enable & self.status & (1 << index) != 0
    }

    /// Earliest expiry that will raise an interrupt.
    pub fn next_interrupt(&self) -> Option<u64> {
        (0..2)
            .filter(|&i| self.enable & (1 << i) != 0)
            .filter_map(|i| self.channel[i].expiry)
            .min()
    }

    pub fn read(&mut self, addr: u32, now: u64) -> u32 {
        self.advance(now);
        match addr.wrapping_sub(BASE) {
            0x00 => self.enable,
            0x04 => self.status,
            off @ (0x10..=0x28) => {
                let channel = &self.channel[usize::from(off >= 0x20)];
                match off & 0xf {
                    0x0 => channel.control,
                    0x4 => channel.interval,
                    _ => channel.current(now) as u32,
                }
            }
            _ => 0,
        }
    }

    pub fn write(&mut self, addr: u32, value: u32, now: u64) {
        self.advance(now);
        match addr.wrapping_sub(BASE) {
            0x00 => self.enable = value & 3,
            0x04 => self.status &= !value,
            off @ (0x10..=0x28) => {
                let channel = &mut self.channel[usize::from(off >= 0x20)];
                match off & 0xf {
                    0x0 => channel.set_control(value, now),
                    0x4 => channel.interval = value,
                    _ => {}
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::DeviceIo;

    const BASE: u32 = 0x01c2_0c00;
    const GIC: u32 = 0x01c8_1000;

    fn enable_gic(io: &mut DeviceIo) {
        for (off, value) in [(0, 1), (0x1000, 1), (0x104, 3 << 18)] {
            io.write(GIC + off, value);
        }
    }

    /// The register sequence of the vendor kernel's millisecond timer: 1500
    /// counts of 24 MHz / 16, reload, start, interrupt enable.
    #[test]
    fn millisecond_timer_raises_gic_51_every_24000_ticks() {
        let mut io = DeviceIo::new();
        enable_gic(&mut io);
        io.write_at(BASE + 0x24, 1500, 100);
        io.write_at(BASE + 0x20, 0x46, 100);
        io.write_at(BASE + 0x20, 0x47, 100);
        io.write_at(BASE, 2, 100);
        io.write_at(BASE + 4, 2, 100);
        assert_eq!(io.next_timer_interrupt(), Some(24_100));
        io.advance_timers(24_099);
        assert_eq!(io.gic.best(), 1023);
        io.advance_timers(24_100);
        assert_eq!(io.read(GIC + 0x100c), 51);
        assert_eq!(io.read(BASE + 4), 2);
        // The status stays until written, so EOI without it fires again.
        io.write(GIC + 0x1010, 51);
        assert_eq!(io.read(GIC + 0x100c), 51);
        io.write_at(BASE + 4, 2, 24_200);
        io.write(GIC + 0x1010, 51);
        assert_eq!(io.gic.best(), 1023);
        assert_eq!(io.next_timer_interrupt(), Some(48_100));
        // A late look keeps the phase.
        io.advance_timers(100_000);
        assert_eq!(io.read(GIC + 0x100c), 51);
        assert_eq!(io.next_timer_interrupt(), Some(120_100));
    }

    #[test]
    fn single_shot_timer_stops_and_a_masked_one_only_latches() {
        let mut io = DeviceIo::new();
        enable_gic(&mut io);
        io.write_at(BASE + 0x14, 10, 0);
        io.write_at(BASE + 0x10, 0x87, 0);
        assert_eq!(io.next_timer_interrupt(), None);
        io.advance_timers(10);
        assert_eq!(io.read(BASE + 4), 1);
        assert_eq!(io.read(BASE + 0x10), 0x84);
        assert_eq!(io.gic.best(), 1023);
        io.write_at(BASE, 1, 10);
        assert_eq!(io.read(GIC + 0x100c), 50);
    }
}
