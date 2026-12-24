// SPDX-License-Identifier: Apache-2.0
//! The STM32F103's places by name, and how a [`Point`] holds one.

use crate::processor::{Point, PointKind};
use s50_stm32::peripherals::gpio::parse_pin_name;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Pin {
    /// 0 is port A.
    pub port: u32,
    pub pin: u32,
}

impl Pin {
    /// The register at `offset` in this pin's GPIO port.
    pub(crate) fn register(self, offset: u32) -> u32 {
        0x4001_0800 + 0x400 * self.port + offset
    }

    /// Whether the pin is an input of an analog converter: PA0 to PA7, PB0,
    /// PB1 and PC0 to PC5.
    pub(crate) fn has_adc(self) -> bool {
        self.pin < [8, 2, 6, 0, 0, 0, 0][self.port as usize]
    }
}

impl std::fmt::Display for Pin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "P{}{}", char::from(b'A' + self.port as u8), self.pin)
    }
}

/// One compare channel of a timer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TimerOut {
    pub timer: u8,
    /// 1 to 4.
    pub channel: u32,
}

impl TimerOut {
    pub(crate) fn base(self) -> u32 {
        match self.timer {
            8 => 0x4001_3400,
            n => 0x4000_0000 + 0x400 * u32::from(n - 2),
        }
    }

    /// The pins it can be routed to, by default or remapped.
    fn pins(self) -> &'static [&'static str] {
        match (self.timer, self.channel) {
            (2, 1) => &["PA0", "PA15"],
            (2, 2) => &["PA1", "PB3"],
            (2, 3) => &["PA2", "PB10"],
            (2, 4) => &["PA3", "PB11"],
            (3, 1) => &["PA6", "PB4", "PC6"],
            (3, 2) => &["PA7", "PB5", "PC7"],
            (3, 3) => &["PB0", "PC8"],
            (3, 4) => &["PB1", "PC9"],
            (4, 1) => &["PB6", "PD12"],
            (4, 2) => &["PB7", "PD13"],
            (4, 3) => &["PB8", "PD14"],
            (4, 4) => &["PB9", "PD15"],
            (5, 1) => &["PA0"],
            (5, 2) => &["PA1"],
            (5, 3) => &["PA2"],
            (5, 4) => &["PA3"],
            (8, 1) => &["PC6"],
            (8, 2) => &["PC7"],
            (8, 3) => &["PC8"],
            (8, 4) => &["PC9"],
            _ => &[],
        }
    }

    pub(crate) fn reaches(self, at: Pin) -> bool {
        self.pins().contains(&at.to_string().as_str())
    }

    /// The outputs that can drive `at`.
    pub(crate) fn reaching(at: Pin) -> impl Iterator<Item = Self> {
        [2, 3, 4, 5, 8].into_iter()
            .flat_map(|timer| (1..=4).map(move |channel| Self { timer, channel }))
            .filter(move |out| out.reaches(at))
    }
}

impl std::fmt::Display for TimerOut {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TIM{}_CH{}", self.timer, self.channel)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Place {
    Pin(Pin),
    Timer(TimerOut),
    /// A pin with a timer output, as the pin shows it.
    PinTimer(Pin, TimerOut),
    /// USART1 to USART3.
    Serial(u8),
    Circuit(CircuitPoint),
}

/// What the circuits beside the chip publish.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum CircuitPoint {
    ChargeCurrent,
    ChargeVoltage,
    /// Open when the charger does not limit its input.
    InputCurrent,
    /// What the IMU takes when set, and holds.
    ImuMotion,
    /// When the next sample is due. Setting it starts the sample clock.
    ImuNextSample,
    /// Whether the due sample takes a new reading.
    ImuLatches,
    /// Whether the IMU drives its interrupt output.
    ImuInterrupting,
    ImuRate,
    ImuSamples,
    /// Interrupt edges the chip has taken from the IMU.
    ImuEdges,
    /// The source on the analog switch's output, 0 to 3 within its bank.
    SwitchSelected,
    /// Source 0 to 7, four times the bank plus the two select levels.
    SwitchSource(u8),
}

const CIRCUIT_POINTS: [(&str, CircuitPoint); 19] = {
    use CircuitPoint::*;
    [
        ("charger.charge_current", ChargeCurrent),
        ("charger.charge_voltage", ChargeVoltage),
        ("charger.input_current", InputCurrent),
        ("imu.motion", ImuMotion),
        ("imu.next_sample", ImuNextSample),
        ("imu.latches", ImuLatches),
        ("imu.interrupting", ImuInterrupting),
        ("imu.rate", ImuRate),
        ("imu.samples", ImuSamples),
        ("imu.edges", ImuEdges),
        ("analog_switch.selected", SwitchSelected),
        ("analog_switch.0", SwitchSource(0)),
        ("analog_switch.1", SwitchSource(1)),
        ("analog_switch.2", SwitchSource(2)),
        ("analog_switch.3", SwitchSource(3)),
        ("analog_switch.4", SwitchSource(4)),
        ("analog_switch.5", SwitchSource(5)),
        ("analog_switch.6", SwitchSource(6)),
        ("analog_switch.7", SwitchSource(7)),
    ]
};

fn pin(name: &str) -> Option<Pin> {
    parse_pin_name(name).map(|(port, pin)| Pin { port: port.into(), pin: pin.into() })
}

fn timer_out(name: &str) -> Option<TimerOut> {
    let (timer, channel) = name.strip_prefix("TIM")?.split_once("_CH")?;
    let (timer, channel): (u8, u32) = (timer.parse().ok()?, channel.parse().ok()?);
    (matches!(timer, 2..=5 | 8) && (1..=4).contains(&channel)).then_some(TimerOut { timer, channel })
}

impl Place {
    /// `PB1`, `TIM3_CH4`, `PB10/TIM2_CH3`, `USART2` or a circuit's name.
    pub(crate) fn parse(name: &str) -> Option<Self> {
        if let Some(&(_, point)) = CIRCUIT_POINTS.iter().find(|(known, _)| *known == name) {
            return Some(Self::Circuit(point));
        }
        if let Some((at, out)) = name.split_once('/') {
            return Some(Self::PinTimer(pin(at)?, timer_out(out)?));
        }
        if let Some(number) = name.strip_prefix("USART") {
            return matches!(number, "1" | "2" | "3").then(|| Self::Serial(number.parse().unwrap()));
        }
        timer_out(name).map(Self::Timer).or_else(|| pin(name).map(Self::Pin))
    }

    pub(crate) fn point(self) -> Point {
        let pin = |at: Pin| at.port << 4 | at.pin;
        let out = |o: TimerOut| u32::from(o.timer) << 4 | o.channel;
        Point(match self {
            Self::Pin(at) => pin(at),
            Self::Timer(o) => 1 << 16 | out(o) << 8,
            Self::PinTimer(at, o) => 2 << 16 | out(o) << 8 | pin(at),
            Self::Serial(number) => 3 << 16 | u32::from(number),
            Self::Circuit(of) => {
                4 << 16 | CIRCUIT_POINTS.iter().position(|(_, p)| *p == of).expect("listed") as u32
            }
        })
    }

    pub(crate) fn of(point: Point) -> Self {
        let at = Pin { port: (point.0 >> 4) & 15, pin: point.0 & 15 };
        let out = TimerOut { timer: (point.0 >> 12) as u8 & 15, channel: (point.0 >> 8) & 15 };
        match point.0 >> 16 {
            0 => Self::Pin(at),
            1 => Self::Timer(out),
            2 => Self::PinTimer(at, out),
            3 => Self::Serial(point.0 as u8),
            _ => Self::Circuit(CIRCUIT_POINTS[(point.0 & 0xffff) as usize].1),
        }
    }
}

/// The register base of USART1 to USART3.
pub(crate) fn serial_base(number: u8) -> u32 {
    match number {
        1 => 0x4001_3800,
        n => 0x4000_4400 + 0x400 * u32::from(n - 2),
    }
}

/// The point that `name` means, checked to be a place of this `kind`: see
/// [`crate::processor::Processor::point`].
pub(crate) fn point(name: &str, kind: PointKind) -> Result<Point, String> {
    let place = Place::parse(name)
        .filter(|place| match kind {
            PointKind::Pin | PointKind::Analog => matches!(place, Place::Pin(_)),
            PointKind::Pwm => matches!(place, Place::Timer(_)),
            PointKind::PwmPin => matches!(place, Place::PinTimer(..)),
            PointKind::Serial => matches!(place, Place::Serial(_)),
            PointKind::Circuit => matches!(place, Place::Circuit(_)),
        })
        .ok_or_else(|| format!("{name:?} is not a place for it"))?;
    match place {
        Place::Pin(at) if kind == PointKind::Analog && !at.has_adc() => Err(format!("{at} has no ADC input")),
        Place::PinTimer(at, out) if !out.reaches(at) => Err(format!("{out} does not reach {at}")),
        _ => Ok(place.point()),
    }
}

/// The pins, timer outputs and ports a point occupies: no second wire may use
/// any of them.
pub(crate) fn resources(point: Point) -> Vec<String> {
    match Place::of(point) {
        Place::Pin(pin) => vec![pin.to_string()],
        Place::Timer(out) => vec![out.to_string()],
        Place::PinTimer(pin, out) => vec![pin.to_string(), out.to_string()],
        Place::Serial(number) => vec![format!("USART{number}")],
        Place::Circuit(_) => Vec::new(),
    }
}

/// The pin itself of a point on a pin.
pub(crate) fn pin_of(point: Point) -> Point {
    match Place::of(point) {
        Place::PinTimer(at, _) => Place::Pin(at).point(),
        _ => point,
    }
}

pub(crate) fn serial_number(point: Point) -> Option<u8> {
    match Place::of(point) {
        Place::Serial(number) => Some(number),
        _ => None,
    }
}

/// The register base and channel of the timer output behind a point.
pub(crate) fn timer_channel(point: Point) -> Option<(u32, u32)> {
    match Place::of(point) {
        Place::Timer(out) | Place::PinTimer(_, out) => Some((out.base(), out.channel)),
        _ => None,
    }
}
