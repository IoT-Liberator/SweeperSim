// SPDX-License-Identifier: MIT OR Apache-2.0
//! Clock and reset unit, as `drivers/clk/rockchip/clk-rk3308.c` and
//! `clk-pll.c` use it: PLLs that report lock, mux and divider fields, and the
//! rates the peripherals here run at. Gates and resets are stored and have no
//! effect.

use std::collections::BTreeMap;

const CRYSTAL: u64 = 24_000_000;
/// CLKGATE_CON: stored, and nothing here looks at them.
pub const GATES: std::ops::Range<u32> = 0x300..0x340;
const MODE: u32 = 0xa0;
const DPLL: u32 = 0x20;
const VPLL0: u32 = 0x40;
const LOCKED: u32 = 1 << 10;
const POWER_DOWN: u32 = 1 << 13;
/// CLKSEL_CON registers holding a fractional divider: numerator and
/// denominator fill the word, so there is no mask half.
const FRACTIONS: [u32; 20] = [
    3, 9, 12, 15, 18, 21, 24, 47, 49, 51, 53, 55, 57, 59, 61, 63, 65, 67, 69, 71,
];

pub struct Cru {
    registers: BTreeMap<u32, u32>,
}

impl Default for Cru {
    fn default() -> Self {
        // What a boot loader leaves: APLL 816, DPLL 1300, both VPLLs 1188 MHz,
        // integer mode, all selected.
        let mut registers = BTreeMap::new();
        for (pll, fbdiv, refdiv) in [(0, 68, 1), (DPLL, 325, 3), (VPLL0, 99, 1), (0x60, 99, 1)] {
            registers.insert(pll, fbdiv | 2 << 12);
            registers.insert(pll + 4, refdiv | 1 << 6 | 1 << 12);
        }
        registers.insert(MODE, 0x55);
        Self { registers }
    }
}

impl Cru {
    fn get(&self, offset: u32) -> u32 {
        self.registers.get(&offset).copied().unwrap_or(0)
    }

    /// One bit per PLL that has locked: APLL, DPLL, VPLL0, VPLL1.
    pub fn locks(&self) -> u32 {
        (0..4)
            .filter(|n| self.get(n * 0x20 + 4) & POWER_DOWN == 0)
            .fold(0, |all, n| all | 1 << n)
    }

    pub fn read(&self, offset: u32) -> u32 {
        let value = self.get(offset);
        if matches!(offset, 0x04 | 0x24 | 0x44 | 0x64) && value & POWER_DOWN == 0 {
            value | LOCKED
        } else {
            value
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        // Fractions have no mask half: the third word of each PLL, and the
        // fractional dividers.
        let fraction = matches!(offset, 0x08 | 0x28 | 0x48 | 0x68)
            || FRACTIONS.iter().any(|n| offset == 0x100 + n * 4);
        let value = if fraction {
            value
        } else {
            crate::masked(self.get(offset), value)
        };
        self.registers.insert(offset, value);
    }

    fn pll_hz(&self, pll: u32, mode_shift: u32) -> u64 {
        match self.get(MODE) >> mode_shift & 3 {
            0 => return CRYSTAL,
            1 => {}
            _ => return 32_768,
        }
        let (c0, c1) = (self.get(pll), self.get(pll + 4));
        let fraction = if c1 & 1 << 12 == 0 {
            u64::from(self.get(pll + 8) & 0xff_ffff)
        } else {
            0
        };
        let divide = u64::from((c1 & 0x3f) * (c0 >> 12 & 7) * (c1 >> 6 & 7)).max(1);
        (CRYSTAL * u64::from(c0 & 0xfff) + ((CRYSTAL * fraction) >> 24)) / divide
    }

    /// A clock with a DPLL, VPLL0 or crystal mux in bits 15:14 and a divider
    /// below it.
    fn muxed_hz(&self, select: u32) -> u64 {
        let value = self.get(0x100 + select * 4);
        let source = match value >> 14 & 3 {
            0 => self.pll_hz(DPLL, 2),
            1 => self.pll_hz(VPLL0, 4),
            _ => CRYSTAL,
        };
        source / u64::from((value & 0x7f) + 1)
    }

    pub fn i2c_hz(&self, bus: usize) -> u64 {
        self.muxed_hz(25 + bus as u32)
    }

    /// Of PWM block 0..3, four channels each.
    pub fn pwm_hz(&self, block: usize) -> u64 {
        self.muxed_hz([29, 74, 75][block])
    }

    /// A clock divided from the crystal by the low 11 bits of CLKSEL_CON
    /// `select`.
    fn divided_hz(&self, select: u32) -> u64 {
        CRYSTAL / u64::from((self.get(0x100 + select * 4) & 0x7ff) + 1)
    }

    pub fn tsadc_hz(&self) -> u64 {
        self.divided_hz(33)
    }

    pub fn saradc_hz(&self) -> u64 {
        self.divided_hz(34)
    }
}
