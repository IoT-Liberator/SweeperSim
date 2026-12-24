// SPDX-License-Identifier: MIT OR Apache-2.0
//! An infrared emitter and a phototransistor side by side, as a floor sensor
//! uses them: the voltage is higher while the emitter is lit and something
//! reflects it. The board gives the levels.

/// One sensor.
#[derive(Clone, Copy, Debug)]
pub struct Reflective {
    /// Volts without light.
    dark: f64,
    lit: f64,
}

impl Reflective {
    /// Over nothing until [`Reflective::set_reflection`].
    pub const fn new(dark: f64) -> Self {
        Self { dark, lit: dark }
    }

    /// Volts with the emitter lit.
    pub fn set_reflection(&mut self, volts: f64) {
        self.lit = volts;
    }

    pub fn volts(&self, emitter_lit: bool) -> f64 {
        if emitter_lit {
            self.lit
        } else {
            self.dark
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_lit_emitter_over_something_raises_the_voltage() {
        let mut sensor = Reflective::new(0.2);
        assert_eq!(sensor.volts(true), 0.2);
        sensor.set_reflection(1.9);
        assert_eq!((sensor.volts(true), sensor.volts(false)), (1.9, 0.2));
    }
}
