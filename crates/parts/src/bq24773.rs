// SPDX-License-Identifier: MIT
//! TI bq24773 battery charger, limited to its register interface as the S50's
//! firmware uses it. TI SLUSC03C §§8.3.9, 8.5.2, 8.6, tables 4, 5 and 14 (CELL
//! high). https://www.ti.com/lit/ds/symlink/bq24773.pdf
//!
//! Times are in ticks of the clock named to [`Bq24773::new`].
//!
//! Taken from CortexSim's F103 model.

/// What the charger allows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub charge_a: f64,
    pub voltage_v: f64,
    /// None when input dynamic power management is disabled.
    pub input_a: Option<f64>,
}

pub struct Bq24773 {
    ticks_per_second: u64,
    shunt_mohm: f64,
    regs: [u8; 18],
    pointer: u8,
    addressed: bool,
    last_program: u64,
}

impl Bq24773 {
    /// As at power-up, with both sense resistors of `shunt_mohm`.
    pub fn new(ticks_per_second: u64, shunt_mohm: f64) -> Self {
        let mut regs = [0; 18];
        for (i, v) in [
            (0, 0xe14eu16),
            (2, 0x0211),
            (4, 0x4b54),
            (6, 0x8120),
            (8, 0x4140),
            (12, 13504), // MaxChargeVoltage, 3S/4S at power-up
            (16, 0x0080),
        ] {
            regs[i..i + 2].copy_from_slice(&v.to_le_bytes());
        }
        regs[14] = (9216 / 256) as u8;
        regs[15] = (2944 / 64) as u8;
        Self {
            ticks_per_second,
            shunt_mohm,
            regs,
            pointer: 0,
            addressed: false,
            last_program: 0,
        }
    }

    /// A START resets the byte phase but keeps the register pointer.
    pub fn start(&mut self) {
        self.addressed = false;
    }

    pub fn read(&mut self) -> u8 {
        let value = self
            .regs
            .get(usize::from(self.pointer))
            .copied()
            .unwrap_or(0);
        self.pointer = self.pointer.wrapping_add(1);
        value
    }

    pub fn write(&mut self, byte: u8, now: u64) {
        if !self.addressed {
            self.addressed = true;
            self.pointer = byte;
            return;
        }
        match self.pointer {
            8 | 9 => {}                  // read-only identification
            15 if byte & 0x80 != 0 => {} // invalid input DAC write
            i @ 10..=13 => {
                self.regs[usize::from(i)] = byte;
                self.last_program = now;
            }
            i => {
                if let Some(r) = self.regs.get_mut(usize::from(i)) {
                    *r = byte;
                }
            }
        }
        self.pointer = self.pointer.wrapping_add(1);
    }

    /// The set points in force at `now`.
    pub fn limits(&self, now: u64) -> Limits {
        let word = |i: usize| u16::from_le_bytes([self.regs[i], self.regs[i + 1]]);
        let option = word(0);
        let timeout = [0, 44, 88, 175][usize::from((option >> 13) & 3)];
        // §8.3.9: suspend charge without erasing the DACs. Disabling
        // the timer or refreshing either set point resumes operation.
        let expired = timeout != 0
            && now.saturating_sub(self.last_program) >= timeout * self.ticks_per_second;
        let ma = if option & 1 != 0 || expired {
            0
        } else {
            word(10) & 0x1fc0
        };
        // The current fields count in steps of a 10 mΩ shunt.
        let shunt = 10. / self.shunt_mohm;
        Limits {
            charge_a: f64::from(ma) / 1000. * shunt,
            voltage_v: f64::from(word(12) & 0x7ff0) / 1000.,
            input_a: (option & 2 != 0).then(|| f64::from(self.regs[15]) * 0.064 * shunt),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(c: &mut Bq24773, now: u64, register: u8, data: &[u8]) {
        c.start();
        c.write(register, now);
        for &byte in data {
            c.write(byte, now);
        }
    }

    #[test]
    fn address_byte_repeated_start_and_programmed_dacs() {
        let mut c = Bq24773::new(72_000_000, 10.);
        assert_eq!(
            c.limits(0),
            Limits {
                charge_a: 0.,
                voltage_v: 13.504,
                input_a: Some(2.944)
            }
        );
        write(&mut c, 0, 8, &[0, 0]);
        write(&mut c, 0, 8, &[]);
        c.start();
        assert_eq!([c.read(), c.read()], [0x40, 0x41]);
        write(&mut c, 0, 10, &[0xff, 0x05, 0x6f, 0x40]);
        write(&mut c, 0, 15, &[8]);
        assert_eq!(
            c.limits(0),
            Limits {
                charge_a: 1.472,
                voltage_v: 16.480,
                input_a: Some(0.512)
            }
        );
        write(&mut c, 0, 15, &[0x81]);
        assert_eq!(c.limits(0).input_a, Some(0.512));
        write(&mut c, 0, 0, &[1]);
        assert_eq!(c.limits(0).charge_a, 0.);
        assert_eq!(c.limits(0).input_a, None);
    }

    #[test]
    fn only_dac_writes_feed_the_watchdog() {
        let second = 72_000_000;
        for (option, period) in [(0x20, 44), (0x40, 88), (0x60, 175)] {
            let mut c = Bq24773::new(second, 10.);
            write(&mut c, 0, 1, &[option]);
            write(&mut c, 0, 10, &[0x80, 2]);
            let deadline = period * second;
            write(&mut c, deadline - 1, 15, &[16]);
            write(&mut c, deadline - 1, 10, &[]);
            assert_eq!(c.limits(deadline - 1).charge_a, 0.640);
            assert_eq!(c.limits(deadline).charge_a, 0.);
            c.start();
            assert_eq!([c.read(), c.read()], [0x80, 2]);
            write(&mut c, deadline, 12, &16480u16.to_le_bytes());
            assert_eq!(c.limits(2 * deadline - 1).charge_a, 0.640);
            assert_eq!(c.limits(2 * deadline).charge_a, 0.);
            write(&mut c, deadline, 1, &[0]);
            assert_eq!(c.limits(3 * deadline).charge_a, 0.640);
        }
    }

    #[test]
    fn half_the_shunt_doubles_the_currents() {
        let mut c = Bq24773::new(72_000_000, 5.);
        write(&mut c, 0, 10, &[0x80, 2]);
        assert_eq!(
            (c.limits(0).charge_a, c.limits(0).input_a),
            (1.280, Some(5.888))
        );
    }
}
