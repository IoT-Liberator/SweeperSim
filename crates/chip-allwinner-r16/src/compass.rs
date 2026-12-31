// SPDX-License-Identifier: MIT OR Apache-2.0
//! A compass on one of the chip's buses, as the board's circuit says it.

use sweepersim_error::Error;
use sweepersim_parts::qmc::Characteristics;
use sweepersim_worker_link::circuit::Circuit;

/// A compass as a circuit of the board: `name qmc TWIn 0xNN`, the supply that
/// powers it, its seed and factory trim, and its characteristics.
#[derive(Clone, Debug, PartialEq)]
pub struct Compass {
    pub bus: u8,
    pub address: u8,
    /// The regulator output that powers it, 1 to 4 for `DLDO1` to `DLDO4`.
    pub supply: u8,
    pub seed: u64,
    pub trim: [i8; 3],
    pub part: Characteristics,
}

/// The number that follows `prefix`, if it is one of `range`.
fn numbered(word: &str, prefix: &str, range: std::ops::Range<u8>) -> Option<u8> {
    word.strip_prefix(prefix)?
        .parse()
        .ok()
        .filter(|n| range.contains(n))
}

impl Compass {
    pub fn read(c: &Circuit) -> Result<Self, Error> {
        let bad = |what: &str| Error::damaged(format!("{}: {what}", c.name));
        if c.part != "qmc" {
            return Err(bad(&format!(
                "there is no part called {} on the R16's buses",
                c.part
            )));
        }
        let bus = numbered(c.place(0)?, "TWI", 0..crate::BUSES)
            .ok_or_else(|| bad("expected a bus, TWI0 to TWI2"))?;
        let address = c
            .place(1)?
            .strip_prefix("0x")
            .and_then(|hex| u8::from_str_radix(hex, 16).ok());
        let address = address
            .filter(|a| (1..128).contains(a))
            .ok_or_else(|| bad("expected an address, 0x01 to 0x7f"))?;
        let supply = numbered(c.option("supply")?, "DLDO", 1..5)
            .ok_or_else(|| bad("expected a supply, DLDO1 to DLDO4"))?;
        Ok(Self {
            bus,
            address,
            supply,
            seed: c.number("seed")?,
            trim: c.numbers("trim")?,
            part: Characteristics {
                noise_rms_ut: c.numbers("noise_ut")?,
                offset_limit_ut: c.number("offset_ut")?,
                counts_per_ut: c.numbers("counts_per_ut")?,
                self_test_ut: c.numbers("self_test_ut")?,
                trim_step: c.number("trim_step")?,
                self_test_us: c.number("self_test_us")?,
                min_mv: c.number("min_mv")?,
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sweepersim_parts::qmc::FAMILY_ESTIMATE;

    #[test]
    fn a_compass_is_read_from_its_circuit() {
        let line = "compass qmc TWI2 0x2d supply=DLDO4 seed=18446744073709551615 trim=0,-3,15 \
                    noise_ut=0.30000000000000004,-0,2 offset_ut=1 counts_per_ut=100,25,16.66,10 \
                    self_test_ut=104,104,-260 trim_step=0.02 self_test_us=3000 min_mv=2400";
        let read = Compass::read(&line.parse().unwrap()).unwrap();
        let part = Characteristics {
            noise_rms_ut: [0.1 + 0.2, -0.0, 2.0],
            ..FAMILY_ESTIMATE
        };
        assert_eq!(
            read,
            Compass {
                bus: 2,
                address: 0x2d,
                supply: 4,
                seed: u64::MAX,
                trim: [0, -3, 15],
                part
            }
        );
        assert_eq!(
            read.part.noise_rms_ut.map(f64::to_bits),
            part.noise_rms_ut.map(f64::to_bits)
        );
        for bad in [
            "x imu TWI1 0x2c",
            "x qmc I2C1 0x2c",
            "x qmc TWI3 0x2c",
            "x qmc TWI1 0x00",
            "x qmc TWI1 0x2c",
        ] {
            assert!(Compass::read(&bad.parse().unwrap()).is_err(), "{bad}");
        }
    }
}
