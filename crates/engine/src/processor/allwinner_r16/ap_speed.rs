// SPDX-License-Identifier: Apache-2.0
//! How much guest code the emulated R16 runs per slice.

use sweepersim_error::Error;

/// Code a slice of 0.5 ms of AP time buys at `--ap-speed 1`: the scale of
/// [`ApSpeed`], not its default.
const SLICE_BYTES: i64 = 400_000;

/// The default AP speed, in thousandths: N = 4. The vendor's SLAM really runs
/// in the emulation, and at N = 1 it is starved: in a 900 s cleaning run the
/// believed position was metres off within a minute of driving and the
/// firmware gave up, while at N = 4 it stayed within about 0.2 m for the whole
/// run (one run measured per value). The real R16 has four
/// Cortex-A7 cores at 1.2 GHz; the AP is still 99-100 % busy at N = 4 in
/// navigation, so 4 is "enough not to lose the map", not a measured demand.
/// `--ap-speed 1` is the original timebase and reproduces the runs made
/// before the default changed.
const DEFAULT_AP_SPEED_MILLI: u32 = 4000;

/// How fast the emulated AP executes in virtual time (`--ap-speed N`): a
/// slice of 0.5 ms of AP time buys `SLICE_BYTES × N` bytes of guest code.
/// Exact in integers: N is a positive number of thousandths, at most 64, so
/// the budget is `400 × (1000 N)` bytes. Everything that turns executed code
/// into AP time (the `busy` of `CORE` and `MAP`) divides by the same budget,
/// so busy stays virtual seconds of AP time whatever N is. The default is
/// `DEFAULT_AP_SPEED_MILLI` (N = 4); N = 1 is the original model. The real
/// R16 has four Cortex-A7 cores at 1.2 GHz, the emulated one about 200 million
/// instructions per virtual second at N = 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ApSpeed {
    milli: u32,
}

impl Default for ApSpeed {
    fn default() -> Self {
        Self {
            milli: DEFAULT_AP_SPEED_MILLI,
        }
    }
}

impl ApSpeed {
    const MAX_MILLI: u32 = 64_000;

    /// `4`, `1.5`, `0.25`, `2.125`: digits, then at most three decimals.
    pub fn parse(text: &str) -> Result<Self, Error> {
        let bad = || {
            Error::refused(format!(
                "--ap-speed {text}: expected a number in (0, 64] with at most three decimals"
            ))
        };
        let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
        let (whole, fraction) = match text.trim().split_once('.') {
            Some((whole, fraction)) if digits(fraction) && fraction.len() <= 3 => (whole, fraction),
            Some(_) => return Err(bad()),
            None => (text.trim(), ""),
        };
        if !digits(whole) {
            return Err(bad());
        }
        let whole: u32 = whole.parse().map_err(|_| bad())?;
        let fraction: u32 = format!("{fraction:0<3}").parse().map_err(|_| bad())?;
        let milli = whole
            .checked_mul(1000)
            .and_then(|m| m.checked_add(fraction))
            .ok_or_else(bad)?;
        if milli == 0 || milli > Self::MAX_MILLI {
            return Err(bad());
        }
        Ok(Self { milli })
    }

    /// Code budget of one slice, in bytes.
    pub fn slice_bytes(self) -> i64 {
        SLICE_BYTES / 1000 * i64::from(self.milli)
    }

    /// Whether this is the default speed (N = 4), not N = 1.
    pub fn is_default(self) -> bool {
        self.milli == DEFAULT_AP_SPEED_MILLI
    }
}

impl std::fmt::Display for ApSpeed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let (whole, fraction) = (self.milli / 1000, self.milli % 1000);
        if fraction == 0 {
            write!(f, "{whole}")
        } else {
            write!(
                f,
                "{}",
                format!("{whole}.{fraction:03}").trim_end_matches('0')
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ap_speed_is_exact_in_thousandths() {
        assert_eq!(ApSpeed::default().slice_bytes(), 1_600_000);
        assert_eq!(ApSpeed::default().to_string(), "4");
        assert!(ApSpeed::default().is_default());
        assert!(!ApSpeed::parse("1").unwrap().is_default());
        assert_eq!(ApSpeed::parse("1").unwrap().slice_bytes(), 400_000);
        for (text, bytes, shown) in [
            ("1", 400_000, "1"),
            ("4", 1_600_000, "4"),
            ("1.5", 600_000, "1.5"),
            ("0.25", 100_000, "0.25"),
            ("2.125", 850_000, "2.125"),
            ("64", 25_600_000, "64"),
        ] {
            let speed = ApSpeed::parse(text).unwrap();
            assert_eq!(
                (speed.slice_bytes(), speed.to_string().as_str()),
                (bytes, shown),
                "{text}"
            );
        }
        assert!(ApSpeed::parse("4").unwrap().is_default());
        assert!(ApSpeed::parse("4.000").unwrap().is_default());
        for bad in [
            "0", "0.000", "64.001", "1.0005", "-1", "1e3", "", ".5", "5.", "x", "4x",
        ] {
            assert!(ApSpeed::parse(bad).is_err(), "{bad}");
        }
    }
}
