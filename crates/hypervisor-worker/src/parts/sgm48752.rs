// SPDX-License-Identifier: Apache-2.0
//! SG Micro SGM48752, a dual four channel analog switch of the 4052 kind: two
//! select lines join one of four inputs to each of two outputs.
//!
//! On the K10+ the product's driver sets GPIO1 A0 as bit 0 (seen running it) and
//! takes its labels in turn from the two outputs. Unconfirmed: the wiring itself.

use std::sync::{Arc, Mutex};
use sweepersim_chip_rockchip_rk3308::{Analog, Pin};

/// One switch. Clones are the same part.
#[derive(Clone)]
pub struct Sgm48752 {
    /// Bit 0 of the choice first.
    select: [Pin; 2],
    /// Millivolts; inputs 0..4 belong to the first output.
    inputs: Arc<Mutex<[u32; 8]>>,
}

impl Sgm48752 {
    pub fn new(select: [Pin; 2]) -> Self {
        Self {
            select,
            inputs: Arc::default(),
        }
    }

    pub fn set_input(&self, input: usize, millivolts: u32) {
        self.inputs.lock().unwrap_or_else(|e| e.into_inner())[input] = millivolts;
    }

    /// Output 0 or 1.
    pub fn output(&self, output: usize) -> Output {
        Output {
            part: self.clone(),
            first: output * 4,
        }
    }
}

pub struct Output {
    part: Sgm48752,
    first: usize,
}

impl Analog for Output {
    fn millivolts(&self, high: &dyn Fn(Pin) -> bool) -> u32 {
        let [low_bit, high_bit] = self.part.select;
        let choice = usize::from(high(low_bit)) | usize::from(high(high_bit)) << 1;
        self.part.inputs.lock().unwrap_or_else(|e| e.into_inner())[self.first + choice]
    }
}
