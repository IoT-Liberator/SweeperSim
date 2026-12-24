// SPDX-License-Identifier: MIT OR Apache-2.0
//! SG Micro SGM48752, a dual four channel analog switch of the 4052 kind: two
//! select lines join one of four inputs to each of two outputs. The board
//! gives the levels of the select lines.

/// One switch.
#[derive(Clone, Copy, Debug, Default)]
pub struct Sgm48752 {
    /// Volts; inputs 0..4 belong to the first output. None: not connected.
    inputs: [Option<f64>; 8],
}

impl Sgm48752 {
    pub fn set_input(&mut self, input: usize, volts: Option<f64>) {
        self.inputs[input] = volts;
    }

    /// Volts on output 0 or 1. `low` and `high` are the select lines, bit 0 of
    /// the choice and bit 1.
    pub fn volts(&self, output: usize, low: bool, high: bool) -> Option<f64> {
        self.inputs[output * 4 + usize::from(low) + 2 * usize::from(high)]
    }
}
