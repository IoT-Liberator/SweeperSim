// SPDX-License-Identifier: Apache-2.0
//! Physical inputs and passive observation of M4.0.0 USART2 responses.
use std::fmt::Write;

// Floor sensor centres come from the robot model, in ADC1 rank order LF RF LB RB.
/// Depth of the region without floor beyond a stair edge, m.
#[cfg(test)]
const TREAD: f64 = 0.30;

/// The region without floor beyond a stair edge, which the scene's pit
/// reproduces: right-hand side of the segment, `TREAD` deep, between the
/// segment's end normals.
#[cfg(test)]
pub(crate) fn unsupported([ax, ay, bx, by]: [f64; 4], x: f64, y: f64) -> bool {
    let (u, v) = (bx - ax, by - ay);
    let dot = (x - ax) * u + (y - ay) * v;
    let length2 = u * u + v * v;
    let down = (x - ax) * v - (y - ay) * u;
    dot >= 0.0 && dot <= length2 && down > 0.0 && down * down <= TREAD * TREAD * length2
}

#[derive(Default)]
pub struct Inputs {
    bumper: u8,
    cliff: u8,
    compression: [f64; 2],
    reported: [Option<[u8; 2]>; 2],
    pub changes: Vec<(u64, String)>,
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
        let [a, b] = self.reported.map(|pair| pair.map_or([-1; 2], |pair| pair.map(i16::from)));
        [a[0], a[1], b[0], b[1]]
    }
    pub fn set_bumper(&mut self, side: usize, closed: bool) {
        self.bumper = (self.bumper & !(1 << side)) | (u8::from(closed) << side);
    }
    pub fn set_cliff(&mut self, sensor: usize, missing: bool) {
        self.cliff = (self.cliff & !(1 << sensor)) | (u8::from(missing) << sensor);
    }
    /// Shell displacement seen by the left and right switch, mm.
    pub fn set_compression(&mut self, compression: [f64; 2]) {
        self.compression = compression;
    }
    pub fn record(&mut self, now: u64, kind: u8, payload: &[u8]) {
        let index = match kind {
            0x21 => 0,
            0x23 => 1,
            _ => return,
        };
        let [a, b] = payload else { return };
        if self.reported[index] != Some([*a, *b]) {
            self.reported[index] = Some([*a, *b]);
            self.changes
                .push((now, format!("TLV {kind:02X}   {a:02X} {b:02X}")));
        }
    }
    pub fn log(&mut self, now: u64, body: &[u8]) {
        let Some(text) = body
            .get(2..body.len().saturating_sub(1))
            .and_then(|b| std::str::from_utf8(b).ok())
        else {
            return;
        };
        if [
            "Bumper On",
            "Bumper Off",
            "Sent Bumper",
            "LF On",
            "RF On",
            "LB On",
            "RB On",
            "LF Off",
            "RF Off",
            "LB Off",
            "RB Off",
            "NEED BRAKE",
            "Exit brake",
            "CliffBrake",
        ]
        .iter()
        .any(|needle| text.contains(needle))
        {
            self.changes
                .push((now, format!("MCU  {}", text.trim().replace('\t', " "))));
        }
    }
    pub fn describe(&self, cliff: &[[f64; 2]], out: &mut String) {
        write!(
            out,
            r#","sensors":{{"bumper":{},"cliff":{},"mm":{:?},"points":{:?},"tlv":["#,
            self.bumper, self.cliff, self.compression, cliff
        )
        .unwrap();
        for (i, b) in self.reported.iter().enumerate() {
            if i > 0 {
                out.push(',')
            }
            if let Some(pair) = b {
                write!(out, "{pair:?}").unwrap()
            } else {
                out.push_str("null")
            }
        }
        out.push_str("],\"changes\":[");
        for (i, (tick, text)) in self.changes.iter().enumerate() {
            if i > 0 {
                out.push(',')
            }
            write!(out, "{{\"tick\":{tick},\"text\":").unwrap();
            crate::robot_classes::roborock_s50::state_text::quoted(text, out);
            out.push('}');
        }
        out.push_str("]}");
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn finite_tread_only() {
        let line = [2., 4., 2., 3.];
        assert!(!unsupported(line, 2.1, 3.2));
        assert!(unsupported(line, 1.9, 3.2));
        assert!(!unsupported(line, 1.9, 4.1));
        assert!(!unsupported(line, 1.6, 3.2));
    }
}
