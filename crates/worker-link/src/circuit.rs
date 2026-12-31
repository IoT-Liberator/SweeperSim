// SPDX-License-Identifier: MIT OR Apache-2.0
//! A circuit on a chip's board, by value: what a robot's description says of
//! it and what the engine hands to the process that emulates the chip. It is
//! one line of the board's text:
//!
//! ```text
//! imu            icm43600 I2C2 0x69 int=GPIO4_D0
//! compass_right  qmc      TWI1 0x2c supply=DLDO3 seed=1
//! ```
//!
//! The circuit's name, the part it is, the chip's places it is wired to and,
//! as `key=value`, what else the part needs to know. Its points are called
//! `name.quantity`.

use std::fmt;
use std::str::FromStr;
use sweepersim_error::Error;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Circuit {
    pub name: String,
    pub part: String,
    pub places: Vec<String>,
    pub options: Vec<(String, String)>,
}

impl Circuit {
    pub fn new(name: &str, part: &str, places: &[&str]) -> Self {
        Self {
            name: name.to_owned(),
            part: part.to_owned(),
            places: places.iter().map(|&p| p.to_owned()).collect(),
            options: Vec::new(),
        }
    }

    /// Add `key=value`; a list is written with commas.
    pub fn with(mut self, key: &str, value: impl fmt::Display) -> Self {
        self.options.push((key.to_owned(), value.to_string()));
        self
    }

    pub fn with_list<T: fmt::Display>(self, key: &str, values: &[T]) -> Self {
        let text = values
            .iter()
            .map(T::to_string)
            .collect::<Vec<_>>()
            .join(",");
        self.with(key, text)
    }

    /// The place listed `at`th, from 0.
    pub fn place(&self, at: usize) -> Result<&str, Error> {
        self.places.get(at).map(String::as_str).ok_or_else(|| {
            Error::damaged(format!("{}: {} needs more places", self.name, self.part))
        })
    }

    pub fn option(&self, key: &str) -> Result<&str, Error> {
        let found = self.options.iter().find(|(k, _)| k == key);
        found
            .map(|(_, v)| v.as_str())
            .ok_or_else(|| Error::damaged(format!("{}: {} needs {key}=", self.name, self.part)))
    }

    fn unreadable(&self, key: &str) -> Error {
        Error::damaged(format!("{}: unreadable {key}=", self.name))
    }

    pub fn number<T: FromStr>(&self, key: &str) -> Result<T, Error> {
        self.option(key)?.parse().map_err(|_| self.unreadable(key))
    }

    /// `N` numbers with commas between them.
    pub fn numbers<T: FromStr, const N: usize>(&self, key: &str) -> Result<[T; N], Error> {
        let values: Result<Vec<T>, _> = self.option(key)?.split(',').map(str::parse).collect();
        values
            .ok()
            .and_then(|v| v.try_into().ok())
            .ok_or_else(|| self.unreadable(key))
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

impl FromStr for Circuit {
    type Err = sweepersim_error::Error;

    fn from_str(line: &str) -> Result<Self, Error> {
        let mut words = line.split_ascii_whitespace();
        let (Some(name), Some(part)) = (words.next(), words.next()) else {
            return Err(Error::damaged(format!(
                "{line:?}: a circuit needs a name and a part"
            )));
        };
        let mut circuit = Self::new(name, part, &[]);
        for word in words {
            match word.split_once('=') {
                Some((key, value)) => circuit = circuit.with(key, value),
                None => circuit.places.push(word.to_owned()),
            }
        }
        Ok(circuit)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_says_the_circuit_exactly() {
        let circuit = Circuit::new("switch", "sgm48752", &["SARADC_IN4", "SARADC_IN5"])
            .with_list("select", &["GPIO1_A0", "GPIO1_A1"])
            .with("dark", 0.1 + 0.2);
        let line = "switch sgm48752 SARADC_IN4 SARADC_IN5 select=GPIO1_A0,GPIO1_A1 dark=0.30000000000000004";
        assert_eq!(circuit.to_string(), line);
        assert_eq!(line.parse::<Circuit>().unwrap(), circuit);
        assert_eq!(circuit.number::<f64>("dark").unwrap(), 0.1 + 0.2);
        assert_eq!(
            circuit.numbers::<String, 2>("select").unwrap()[1],
            "GPIO1_A1"
        );
        assert_eq!(circuit.place(1).unwrap(), "SARADC_IN5");
        assert!(circuit.place(2).is_err() && circuit.option("supply").is_err());
        assert!(
            circuit.number::<u8>("dark").is_err() && circuit.numbers::<f64, 3>("select").is_err()
        );
        assert!("imu".parse::<Circuit>().is_err());
    }
}
