// SPDX-License-Identifier: Apache-2.0
//! What is wired to an RK3308's pins and buses, as a host describes it, and the
//! points it then reaches by name. One part a line, the part's own name first:
//!
//! ```text
//! imu     icm43600    I2C2 0x69 int=GPIO4_D0
//! range   vl6180      I2C1 0x29
//! switch  sgm48752    SARADC_IN4 SARADC_IN5 select=GPIO1_A0,GPIO1_A1
//! cliff   reflective  SARADC_IN0 emitter=GPIO2_B4 dark=0.2
//! scanner camsense_x2 UART1 supply=GPIO1_A2
//! encoder pulses      GPIO4_B2
//! ```
//!
//! `select` names bit 0 first, `dark` is volts.
//!
//! Points of the chip: `GPIOn_Xk` (a pad), `PWMn`, `SARADC_INn`, `UARTn`.
//! Points of a part: `NAME.accel` and `NAME.gyro` (three numbers, m/s^2 and
//! rad/s), `NAME.range` (millimetres, open: nothing there), `NAME.in0` to
//! `NAME.in7` and `NAME.reflection` (volts), `NAME.ranges` (millimetres all
//! round from angle zero, 0 for nothing) and `NAME.rate` (pulses a second).

use crate::wired::{FloorSensor, SwitchOutput, Wired};
use std::collections::BTreeSet;
use sweepersim_chip_rockchip_rk3308::{Pin, Rk3308};
use sweepersim_parts::{CamsenseX2, Icm43600, Pulses, Reflective, Sgm48752, Vl6180};
use sweepersim_worker_link::proto::Value;

/// Converter inputs and their reference.
const ADC_CHANNELS: usize = 8;
const ADC_REFERENCE_MV: f64 = 1800.0;
const UARTS: usize = 5;
const PWMS: usize = 12;

struct Motion {
    part: Wired<Icm43600>,
    accel: [f64; 3],
    gyro: [f64; 3],
}

struct Scanner {
    part: CamsenseX2,
    port: usize,
    supply: Pin,
    ranges: Vec<f64>,
}

#[derive(Clone, Copy)]
enum Target {
    Pad(Pin),
    Pwm(usize),
    Adc(usize),
    Serial(usize),
    Accel(usize),
    Gyro(usize),
    Range(usize),
    SwitchInput(usize, usize),
    Reflection(usize),
    Ranges(usize),
    Rate(usize),
}

/// The parts on one chip.
#[derive(Default)]
pub struct Wiring {
    points: Vec<(String, Target)>,
    motions: Vec<Motion>,
    ranges: Vec<Wired<Vl6180>>,
    switches: Vec<Wired<Sgm48752>>,
    floors: Vec<Wired<Reflective>>,
    scanners: Vec<Scanner>,
    pulses: Vec<Wired<Pulses>>,
    /// Buses' addresses, pads and converter inputs that have their part.
    taken: BTreeSet<String>,
}

impl Wiring {
    /// Put the part one line describes on `chip`.
    pub fn add(&mut self, chip: &mut Rk3308, line: &str) -> Result<(), String> {
        let mut words = line.split_whitespace();
        let (Some(name), Some(kind)) = (words.next(), words.next()) else {
            return Err(format!("{line:?}: a part needs a name and a kind"));
        };
        let dotted = format!("{name}.");
        if self.points.iter().any(|(p, _)| p.starts_with(&dotted)) {
            return Err(format!("two parts called {name}"));
        }
        let (places, options): (Vec<&str>, Vec<&str>) = words.partition(|w| !w.contains('='));
        let option = |key: &str| {
            options
                .iter()
                .find_map(|o| o.strip_prefix(key)?.strip_prefix('='))
                .ok_or(format!("{name}: {kind} needs {key}="))
        };
        let place = |n: usize| {
            places
                .get(n)
                .copied()
                .ok_or(format!("{name}: {kind} needs more places"))
        };
        match kind {
            "icm43600" => {
                let (bus, address) = self.i2c(place(0)?, place(1)?)?;
                let interrupt = self.pad(option("int")?)?;
                let part = Wired::new(Icm43600::new());
                chip.attach_i2c(bus, address, Box::new(part.clone()));
                chip.connect(interrupt, Box::new(part.clone()));
                let n = self.motions.len();
                self.motions.push(Motion {
                    part,
                    accel: [0.0, 0.0, 9.806_65],
                    gyro: [0.0; 3],
                });
                self.point_of(name, "accel", Target::Accel(n));
                self.point_of(name, "gyro", Target::Gyro(n));
            }
            "vl6180" => {
                let (bus, address) = self.i2c(place(0)?, place(1)?)?;
                let part = Wired::new(Vl6180::new());
                chip.attach_i2c(bus, address, Box::new(part.clone()));
                self.point_of(name, "range", Target::Range(self.ranges.len()));
                self.ranges.push(part);
            }
            "sgm48752" => {
                let outputs = [self.input(place(0)?)?, self.input(place(1)?)?];
                let (low, high) = option("select")?
                    .split_once(',')
                    .ok_or(format!("{name}: select= takes two pads"))?;
                let select = [parse_pad(low)?, parse_pad(high)?];
                let part = Wired::new(Sgm48752::default());
                for (output, channel) in outputs.into_iter().enumerate() {
                    let source = SwitchOutput {
                        part: part.clone(),
                        output,
                        select,
                    };
                    chip.connect_analog(channel, Box::new(source));
                }
                let n = self.switches.len();
                for input in 0..8 {
                    self.point_of(name, &format!("in{input}"), Target::SwitchInput(n, input));
                }
                self.switches.push(part);
            }
            "reflective" => {
                let channel = self.input(place(0)?)?;
                let emitter = parse_pad(option("emitter")?)?;
                let dark = option("dark")?;
                let dark = dark.parse().map_err(|_| format!("{name}: dark={dark}"))?;
                let part = Wired::new(Reflective::new(dark));
                let source = FloorSensor {
                    part: part.clone(),
                    emitter,
                };
                chip.connect_analog(channel, Box::new(source));
                self.point_of(name, "reflection", Target::Reflection(self.floors.len()));
                self.floors.push(part);
            }
            "camsense_x2" => {
                let port = number(place(0)?, "UART", UARTS)?;
                self.take(place(0)?)?;
                let supply = parse_pad(option("supply")?)?;
                self.point_of(name, "ranges", Target::Ranges(self.scanners.len()));
                self.scanners.push(Scanner {
                    part: CamsenseX2::new(),
                    port,
                    supply,
                    ranges: Vec::new(),
                });
            }
            "pulses" => {
                let pad = self.pad(place(0)?)?;
                let part = Wired::new(Pulses::new(1_000_000_000, 0));
                chip.connect(pad, Box::new(part.clone()));
                self.point_of(name, "rate", Target::Rate(self.pulses.len()));
                self.pulses.push(part);
            }
            _ => return Err(format!("{name}: there is no part called {kind}")),
        }
        Ok(())
    }

    fn take(&mut self, place: &str) -> Result<(), String> {
        if self.taken.insert(place.to_owned()) {
            Ok(())
        } else {
            Err(format!("two parts on {place}"))
        }
    }

    fn pad(&mut self, name: &str) -> Result<Pin, String> {
        let pin = parse_pad(name)?;
        self.take(name)?;
        Ok(pin)
    }

    fn input(&mut self, name: &str) -> Result<usize, String> {
        let channel = number(name, "SARADC_IN", ADC_CHANNELS)?;
        self.take(name)?;
        Ok(channel)
    }

    fn i2c(&mut self, bus: &str, address: &str) -> Result<(usize, u8), String> {
        let n = number(bus, "I2C", 4)?;
        let at = address
            .strip_prefix("0x")
            .and_then(|hex| u8::from_str_radix(hex, 16).ok())
            .filter(|&at| at < 0x80)
            .ok_or(format!("{address}: not a 7-bit address"))?;
        self.take(&format!("{bus} {at:#x}"))?;
        Ok((n, at))
    }

    fn point_of(&mut self, part: &str, quantity: &str, target: Target) {
        self.points.push((format!("{part}.{quantity}"), target));
    }

    /// The number of the point of that name.
    pub fn point(&mut self, name: &str) -> Result<u32, String> {
        if let Some(at) = self.points.iter().position(|(p, _)| p == name) {
            return Ok(at as u32);
        }
        let target = parse_pad(name)
            .map(Target::Pad)
            .or_else(|_| number(name, "SARADC_IN", ADC_CHANNELS).map(Target::Adc))
            .or_else(|_| number(name, "PWM", PWMS).map(Target::Pwm))
            .or_else(|_| number(name, "UART", UARTS).map(Target::Serial))
            .map_err(|_| format!("no point called {name}"))?;
        self.points.push((name.to_owned(), target));
        Ok(self.points.len() as u32 - 1)
    }

    fn target(&self, point: u32) -> Result<(&str, Target), String> {
        self.points
            .get(point as usize)
            .map(|(name, target)| (name.as_str(), *target))
            .ok_or(format!("no point number {point}"))
    }

    /// Put `value` on a point.
    pub fn set(&mut self, chip: &mut Rk3308, point: u32, value: &Value) -> Result<(), String> {
        let (name, target) = self.target(point)?;
        let refused = || format!("{name} does not take {value:?}");
        let numbers = |count: usize| match value {
            Value::Numbers(n) if n.len() == count && n.iter().all(|v| v.is_finite()) => Ok(n),
            _ => Err(refused()),
        };
        let three = || numbers(3).map(|n| [n[0], n[1], n[2]]);
        match target {
            Target::Pad(pin) => match value {
                Value::Level(level) => chip.drive(pin, Some(*level)),
                Value::Open => chip.drive(pin, None),
                _ => return Err(refused()),
            },
            Target::Adc(channel) => match value {
                Value::Share(share) => {
                    let millivolts = share.clamp(0.0, 1.0) * ADC_REFERENCE_MV;
                    chip.set_adc(channel, millivolts.round() as u32);
                }
                _ => return Err(refused()),
            },
            Target::Pwm(_) | Target::Serial(_) => return Err(refused()),
            Target::Accel(n) | Target::Gyro(n) => {
                let values = three()?;
                let motion = &mut self.motions[n];
                if matches!(target, Target::Accel(_)) {
                    motion.accel = values;
                } else {
                    motion.gyro = values;
                }
                motion.part.part().set_motion(motion.accel, motion.gyro);
            }
            Target::Range(n) => {
                let range = match value {
                    Value::Open => None,
                    _ => Some(numbers(1)?[0].clamp(0.0, 255.0) as u8),
                };
                self.ranges[n].part().set_range(range);
            }
            Target::SwitchInput(n, input) => {
                let volts = match value {
                    Value::Open => None,
                    _ => Some(numbers(1)?[0]),
                };
                self.switches[n].part().set_input(input, volts);
            }
            Target::Reflection(n) => self.floors[n].part().set_reflection(numbers(1)?[0]),
            Target::Rate(n) => self.pulses[n].part().set_rate(numbers(1)?[0]),
            Target::Ranges(n) => match value {
                Value::Numbers(all) => self.scanners[n].ranges.clone_from(all),
                _ => return Err(refused()),
            },
        }
        Ok(())
    }

    /// What stands on a point, changing nothing. A part's own points are inputs
    /// and read open.
    pub fn get(&self, chip: &Rk3308, point: u32) -> Result<Value, String> {
        Ok(match self.target(point)?.1 {
            Target::Pad(pin) => chip.pin(pin).map_or(Value::Open, Value::Level),
            Target::Pwm(channel) => {
                let wave = chip.pwm(channel);
                if wave.enabled && wave.period_ns > 0 {
                    Value::Share(wave.duty_ns as f64 / wave.period_ns as f64)
                } else {
                    Value::Open
                }
            }
            Target::Serial(port) => Value::Level(chip.uart_listening(port)),
            _ => Value::Open,
        })
    }

    /// What the parts do by themselves until `now`, in nanoseconds: a supplied
    /// scanner turns and sends.
    pub fn step(&mut self, chip: &mut Rk3308, now: u64) {
        for scanner in &mut self.scanners {
            scanner
                .part
                .set_power(chip.pin(scanner.supply) == Some(true));
            let ranges = &scanner.ranges;
            let bytes = scanner.part.advance(now, |angle| {
                let at = (angle / 360.0 * ranges.len() as f64) as usize;
                let millimetres = *ranges.get(at)?;
                (millimetres > 0.0).then(|| millimetres.min(16383.0) as u16)
            });
            if !bytes.is_empty() {
                chip.uart_receive(scanner.port, &bytes);
            }
        }
    }
}

/// `GPIO4_D6` as a pad.
fn parse_pad(name: &str) -> Result<Pin, String> {
    let pad = || {
        let (bank, rest) = name.strip_prefix("GPIO")?.split_once('_')?;
        let mut rest = rest.chars();
        let (letter, index) = (rest.next()?, rest.next()?.to_digit(10)?);
        let bank = bank.parse().ok().filter(|&bank: &u8| bank < 5)?;
        (rest.next().is_none() && ('A'..='D').contains(&letter) && index < 8)
            .then(|| Pin::new(bank, letter, index as u8))
    };
    pad().ok_or(format!("{name}: not a pad"))
}

/// The number after `prefix`, below `count`.
fn number(name: &str, prefix: &str, count: usize) -> Result<usize, String> {
    name.strip_prefix(prefix)
        .and_then(|n| n.parse().ok())
        .filter(|&n| n < count)
        .ok_or(format!("{name}: not a {prefix}0 to {prefix}{}", count - 1))
}
