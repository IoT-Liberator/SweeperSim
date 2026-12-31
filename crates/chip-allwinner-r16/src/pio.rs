// SPDX-License-Identifier: MIT OR Apache-2.0
//! The port controller's output pins, and the PWM that comes out on one.
use super::*;

impl DeviceIo {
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
        Some(if control & 0x20 != 0 {
            active
        } else {
            1.0 - active
        })
    }

    /// What the pins of `bank` are driven to.
    pub(super) fn pins(&self, bank: u32) -> (u32, u32) {
        let at = PIO_BASE + bank * PIO_STRIDE;
        let mut outputs = 0;
        for word in 0..4 {
            let config = self.stored(at + word * 4);
            for n in 0..8 {
                outputs |= u32::from((config >> (n * 4)) & 7 == 1) << (word * 8 + n);
            }
        }
        (outputs, self.stored(at + PIO_DATA) & outputs)
    }

    /// The bank whose configuration or data a store to `addr` changes.
    fn bank(addr: u32) -> Option<u32> {
        let off = addr.checked_sub(PIO_BASE)?;
        let (bank, register) = (off / PIO_STRIDE, off % PIO_STRIDE);
        (BANKS.contains(&bank) && register <= PIO_DATA && register % 4 == 0).then_some(bank)
    }

    /// Store a guest write of `width` bytes and tell `out` what left the chip
    /// by it: a byte on a transmit line, or each pin it changed, observed at
    /// the store.
    pub fn write_output_at(
        &mut self,
        addr: u32,
        width: u8,
        value: u32,
        tick: u64,
        out: &mut dyn FnMut(BoardOutput),
    ) {
        let Some(bank) = Self::bank(addr) else {
            if let Some(port) = self.store(addr, width, value, tick) {
                out(BoardOutput::Uart(port as u8));
            }
            return;
        };
        let (driven, high) = self.pins(bank);
        self.store(addr, width, value, tick);
        let (now_driven, now_high) = self.pins(bank);
        let mut changed = (driven ^ now_driven) | (high ^ now_high);
        while changed != 0 {
            let pin = changed.trailing_zeros();
            changed &= changed - 1;
            let level = (now_driven >> pin & 1 != 0).then_some(now_high >> pin & 1 != 0);
            out(BoardOutput::Pin {
                point: bank * 32 + pin,
                level,
            });
        }
    }
}
