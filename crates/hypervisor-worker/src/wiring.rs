// SPDX-License-Identifier: MIT OR Apache-2.0
//! What is wired to an RK3308's pins and buses, as a host describes it, and the
//! points it then reaches by name. One part a line, the part's own name first:
//!
//! ```text
//! imu     icm43600    I2C2 0x69 int=GPIO4_D0
//! range   vl6180      I2C1 0x29
//! clock   hym8563     I2C1 0x51 int=GPIO4_A6 set=2026-01-01T12:00:00
//! switch  sgm48752    SARADC_IN4 SARADC_IN5 select=GPIO1_A0,GPIO1_A1
//! cliff   reflective  SARADC_IN0 emitter=GPIO2_B4 active=low dark=0.2
//! scanner camsense_x2 UART1 supply=GPIO1_A2
//! encoder pulses      GPIO4_B2
//! ```
//!
//! `active` is the level of the emitter's pad that lights it, `high` unless
//! said; `select` names bit 0 first, `dark` is volts, `set` is what a clock shows at
//! power-on; a clock has no points.
//!
//! Points of the chip: `GPIOn_Xk` (a pad), `PWMn`, `SARADC_INn`, `UARTn` (is it
//! listening) and `UARTn.waiting` (bytes not read yet).
//! Points of a part: `NAME.accel` and `NAME.gyro` (three numbers, m/s^2 and
//! rad/s), `NAME.range` (millimetres, open: nothing there), `NAME.in0` to
//! `NAME.in7` and `NAME.reflection` (volts), `NAME.ranges` (millimetres all
//! round from angle zero, 0 for nothing) and `NAME.rate` (pulses a second).

use crate::wired::{FloorSensor, SwitchOutput, Wired};
use std::collections::BTreeSet;
use sweepersim_chip_rockchip_rk3308::{
    self as chip, Pin, Rk3308, ADC_INPUTS, ADC_POINTS, ADC_REFERENCE_MV, CIRCUIT_POINTS,
    CIRCUIT_STRIDE, PWM_CHANNELS, PWM_POINTS, SERIAL_POINTS, SERIAL_PORTS, WAITING_POINTS,
};
use sweepersim_error::{Context, Error};
use sweepersim_parts::{
    quantities, CamsenseX2, Hym8563, Icm43600, Pulses, Reflective, Sgm48752, Vl6180,
};
use sweepersim_worker_link::circuit::Circuit;
use sweepersim_worker_link::proto::Value;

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
    Waiting(usize),
    Accel(usize),
    Gyro(usize),
    /// How late the part's own filters are, to be read.
    Latency(usize),
    Range(usize),
    SwitchInput(usize, usize),
    Reflection(usize),
    Ranges(usize),
    Rate(usize),
}

/// The parts on one chip.
#[derive(Default)]
pub struct Wiring {
    /// The parts' names and what their points reach, in the order wired.
    parts: Vec<(String, String, Vec<Target>)>,
    motions: Vec<Motion>,
    rangefinders: Vec<Wired<Vl6180>>,
    switches: Vec<Wired<Sgm48752>>,
    floors: Vec<Wired<Reflective>>,
    scanners: Vec<Scanner>,
    pulses: Vec<Wired<Pulses>>,
    /// Buses' addresses, pads and converter inputs that have their part.
    taken: BTreeSet<String>,
}

impl Wiring {
    /// Put the part one line describes on `chip`.
    pub fn add(&mut self, chip: &mut Rk3308, line: &str) -> Result<(), Error> {
        let circuit: Circuit = line.parse()?;
        let (name, kind) = (circuit.name.as_str(), circuit.part.as_str());
        if self.parts.iter().any(|(n, ..)| n == name) {
            return Err(Error::fault(format!("two parts called {name}")));
        }
        let option = |key: &str| circuit.option(key);
        let place = |n: usize| circuit.place(n);
        let mut targets = Vec::new();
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
                targets.extend([Target::Accel(n), Target::Gyro(n), Target::Latency(n)]);
            }
            "vl6180" => {
                let (bus, address) = self.i2c(place(0)?, place(1)?)?;
                let part = Wired::new(Vl6180::new());
                chip.attach_i2c(bus, address, Box::new(part.clone()));
                targets.push(Target::Range(self.rangefinders.len()));
                self.rangefinders.push(part);
            }
            "hym8563" => {
                let (bus, address) = self.i2c(place(0)?, place(1)?)?;
                let interrupt = self.pad(option("int")?)?;
                let clock = Hym8563::new(option("set")?).context(name)?;
                let part = Wired::new(clock);
                chip.attach_i2c(bus, address, Box::new(part.clone()));
                chip.connect(interrupt, Box::new(part));
            }
            "sgm48752" => {
                let outputs = [self.input(place(0)?)?, self.input(place(1)?)?];
                let (low, high) = option("select")?
                    .split_once(',')
                    .ok_or_else(|| Error::damaged(format!("{name}: select= takes two pads")))?;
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
                targets.extend((0..8).map(|input| Target::SwitchInput(n, input)));
                self.switches.push(part);
            }
            "reflective" => {
                let channel = self.input(place(0)?)?;
                let emitter = parse_pad(option("emitter")?)?;
                let lit = match option("active") {
                    Ok("low") => false,
                    Ok("high") | Err(_) => true,
                    Ok(other) => return Err(Error::fault(format!("{name}: active={other}"))),
                };
                let dark = option("dark")?;
                let dark = dark
                    .parse()
                    .map_err(|_| Error::fault(format!("{name}: dark={dark}")))?;
                let part = Wired::new(Reflective::new(dark));
                let source = FloorSensor {
                    part: part.clone(),
                    emitter,
                    lit,
                };
                chip.connect_analog(channel, Box::new(source));
                targets.push(Target::Reflection(self.floors.len()));
                self.floors.push(part);
            }
            "camsense_x2" => {
                let port = number(place(0)?, "UART", SERIAL_PORTS as usize)?;
                self.take(place(0)?)?;
                let supply = parse_pad(option("supply")?)?;
                targets.push(Target::Ranges(self.scanners.len()));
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
                targets.push(Target::Rate(self.pulses.len()));
                self.pulses.push(part);
            }
            _ => {
                return Err(Error::fault(format!(
                    "{name}: there is no part called {kind}"
                )))
            }
        }
        debug_assert_eq!(targets.len(), quantities(kind).len());
        self.parts.push((name.to_owned(), kind.to_owned(), targets));
        Ok(())
    }

    fn take(&mut self, place: &str) -> Result<(), Error> {
        if self.taken.insert(place.to_owned()) {
            Ok(())
        } else {
            Err(Error::fault(format!("two parts on {place}")))
        }
    }

    fn pad(&mut self, name: &str) -> Result<Pin, Error> {
        let pin = parse_pad(name)?;
        self.take(name)?;
        Ok(pin)
    }

    fn input(&mut self, name: &str) -> Result<usize, Error> {
        let channel = number(name, "SARADC_IN", ADC_INPUTS as usize)?;
        self.take(name)?;
        Ok(channel)
    }

    fn i2c(&mut self, bus: &str, address: &str) -> Result<(usize, u8), Error> {
        let n = number(bus, "I2C", 4)?;
        let at = address
            .strip_prefix("0x")
            .and_then(|hex| u8::from_str_radix(hex, 16).ok())
            .filter(|&at| at < 0x80)
            .ok_or_else(|| Error::damaged(format!("{address}: not a 7-bit address")))?;
        self.take(&format!("{bus} {at:#x}"))?;
        Ok((n, at))
    }

    /// The number of the point of that name: the chip's own, or `NAME.quantity`
    /// of a part.
    pub fn point(&self, name: &str) -> Result<u32, Error> {
        let part = name.split_once('.').and_then(|(part, quantity)| {
            let at = self.parts.iter().position(|(n, ..)| n == part)?;
            let (_, kind, _) = &self.parts[at];
            let nth = quantities(kind).iter().position(|q| *q == quantity)?;
            Some(CIRCUIT_POINTS + at as u32 * CIRCUIT_STRIDE + nth as u32)
        });
        part.or_else(|| chip::point(name))
            .ok_or_else(|| Error::fault(format!("no point called {name}")))
    }

    fn target(&self, point: u32) -> Result<Target, Error> {
        let within = |base: u32, count: u32| {
            point
                .checked_sub(base)
                .filter(|&n| n < count)
                .map(|n| n as usize)
        };
        let part = point.checked_sub(CIRCUIT_POINTS).and_then(|at| {
            let (.., targets) = self.parts.get((at / CIRCUIT_STRIDE) as usize)?;
            targets.get((at % CIRCUIT_STRIDE) as usize).copied()
        });
        part.or_else(|| Pin::numbered(point).map(Target::Pad))
            .or_else(|| within(PWM_POINTS, PWM_CHANNELS).map(Target::Pwm))
            .or_else(|| within(ADC_POINTS, ADC_INPUTS).map(Target::Adc))
            .or_else(|| within(SERIAL_POINTS, SERIAL_PORTS).map(Target::Serial))
            .or_else(|| within(WAITING_POINTS, SERIAL_PORTS).map(Target::Waiting))
            .ok_or_else(|| Error::fault(format!("no point number {point}")))
    }

    /// Put `value` on a point.
    pub fn set(&mut self, chip: &mut Rk3308, point: u32, value: &Value) -> Result<(), Error> {
        let target = self.target(point)?;
        let refused = || Error::damaged(format!("point {point:#x} does not take {value:?}"));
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
                    let millivolts = share.clamp(0.0, 1.0) * f64::from(ADC_REFERENCE_MV);
                    chip.set_adc(channel, millivolts.round() as u32);
                }
                _ => return Err(refused()),
            },
            Target::Pwm(_) | Target::Serial(_) | Target::Waiting(_) | Target::Latency(_) => {
                return Err(refused())
            }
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
                self.rangefinders[n].part().set_range(range);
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
    pub fn get(&self, chip: &Rk3308, point: u32) -> Result<Value, Error> {
        Ok(match self.target(point)? {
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
            Target::Waiting(port) => Value::Numbers(vec![chip.uart_waiting(port) as f64]),
            Target::Latency(n) => {
                Value::Numbers(self.motions[n].part.clone().part().latency().to_vec())
            }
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

fn parse_pad(name: &str) -> Result<Pin, Error> {
    Pin::named(name).ok_or(Error::fault(format!("{name}: not a pad")))
}

/// The number after `prefix`, below `count`.
fn number(name: &str, prefix: &str, count: usize) -> Result<usize, Error> {
    name.strip_prefix(prefix)
        .and_then(|n| n.parse().ok())
        .filter(|&n| n < count)
        .ok_or(Error::fault(format!(
            "{name}: not a {prefix}0 to {prefix}{}",
            count - 1
        )))
}
