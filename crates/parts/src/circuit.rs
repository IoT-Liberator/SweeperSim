// SPDX-License-Identifier: Apache-2.0
//! One part wired to a chip, as a robot's description states it, whichever
//! engine emulates the chip: a name, the part, the chip's places it hangs on
//! and its options.
//!
//! ```text
//! imu     bmi160    SPI2 PB12 int=PA15
//! charger bq24773   I2C1 0x6a
//! ```
//!
//! Its points are `NAME.quantity`, in physical units.

use std::fmt;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Circuit {
    pub name: String,
    pub part: String,
    /// As the chip names them, in the order the part asks for them.
    pub places: Vec<String>,
    /// `key=value`, in the order given.
    pub options: Vec<(String, String)>,
}

impl Circuit {
    /// `name part place... key=value...`, in one line.
    pub fn parse(line: &str) -> Result<Self, String> {
        let mut words = line.split_whitespace();
        let (Some(name), Some(part)) = (words.next(), words.next()) else {
            return Err(format!("{line:?}: a part needs a name and a kind"));
        };
        let (mut places, mut options) = (Vec::new(), Vec::new());
        for word in words {
            match word.split_once('=') {
                Some((key, value)) => options.push((key.to_owned(), value.to_owned())),
                None => places.push(word.to_owned()),
            }
        }
        Ok(Self {
            name: name.to_owned(),
            part: part.to_owned(),
            places,
            options,
        })
    }

    pub fn place(&self, n: usize) -> Result<&str, String> {
        let missing = || format!("{}: {} needs more places", self.name, self.part);
        self.places.get(n).map(String::as_str).ok_or_else(missing)
    }

    pub fn option(&self, key: &str) -> Option<&str> {
        self.options
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, value)| value.as_str())
    }

    pub fn required(&self, key: &str) -> Result<&str, String> {
        self.option(key)
            .ok_or_else(|| format!("{}: {} needs {key}=", self.name, self.part))
    }
}

impl fmt::Display for Circuit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} {}", self.name, self.part)?;
        self.places
            .iter()
            .try_for_each(|place| write!(f, " {place}"))?;
        self.options
            .iter()
            .try_for_each(|(key, value)| write!(f, " {key}={value}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_says_name_part_places_and_options() {
        let line = "switch sgm48752 PA0 select=PD11,PD9";
        let circuit = Circuit::parse(line).unwrap();
        assert_eq!(
            (circuit.name.as_str(), circuit.part.as_str()),
            ("switch", "sgm48752")
        );
        assert_eq!(circuit.place(0), Ok("PA0"));
        assert_eq!(circuit.required("select"), Ok("PD11,PD9"));
        assert_eq!(
            circuit.required("int"),
            Err("switch: sgm48752 needs int=".into())
        );
        assert_eq!(circuit.to_string(), line);
        assert!(Circuit::parse("lonely").is_err());
    }
}
