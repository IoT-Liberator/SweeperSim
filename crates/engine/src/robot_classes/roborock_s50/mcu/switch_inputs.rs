// SPDX-License-Identifier: Apache-2.0
//! Physical inputs and passive observation of M4.0.0 USART2 responses.

#[derive(Default)]
pub struct Inputs {
    bumper: u8,
    cliff: u8,
    reported: [Option<[u8; 2]>; 2],
}
impl Inputs {
    pub fn ground(&self) -> [bool; 8] {
        std::array::from_fn(|i| self.cliff & (1 << i) == 0)
    }
    /// The closed bumper switches: bit 0 left, bit 1 right.
    pub fn bumper(&self) -> u8 {
        self.bumper
    }
    /// Floor sensors without floor, bit i for ADC rank i.
    pub fn cliff(&self) -> u8 {
        self.cliff
    }
    /// The bytes of the bumper and floor reports last sent Linux; -1 for none.
    pub fn reported(&self) -> [i16; 4] {
        let [a, b] = self
            .reported
            .map(|pair| pair.map_or([-1; 2], |pair| pair.map(i16::from)));
        [a[0], a[1], b[0], b[1]]
    }
    pub fn set_bumper(&mut self, side: usize, closed: bool) {
        self.bumper = (self.bumper & !(1 << side)) | (u8::from(closed) << side);
    }
    pub fn set_cliff(&mut self, sensor: usize, missing: bool) {
        self.cliff = (self.cliff & !(1 << sensor)) | (u8::from(missing) << sensor);
    }
    pub fn record(&mut self, kind: u8, payload: &[u8]) {
        let index = match kind {
            0x21 => 0,
            0x23 => 1,
            _ => return,
        };
        let [a, b] = payload else { return };
        self.reported[index] = Some([*a, *b]);
    }
}
