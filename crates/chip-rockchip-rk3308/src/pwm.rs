// SPDX-License-Identifier: MIT OR Apache-2.0
//! PWM channels as `drivers/pwm/pwm-rockchip.c` programs them: a period and a
//! duty in clock ticks, and a control word. A change takes effect at once;
//! capture, one-shot mode, interrupts, the counter and prescalers are not
//! modelled.

use crate::Pin;

const PERIOD: u32 = 0x4;
const DUTY: u32 = 0x8;
const CONTROL: u32 = 0xc;
const RUNNING: u32 = 0b11; // enable, continuous
const DUTY_POSITIVE: u32 = 1 << 3;

/// A channel's output.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Pwm {
    pub enabled: bool,
    pub period_ns: u64,
    /// The active part of the period.
    pub duty_ns: u64,
    /// Active is low.
    pub inverted: bool,
}

/// The pad and multiplexer value of a channel (`*-pinctrl` nodes of
/// `rk3308.dtsi`). PWM11's value needs the three-bit field of the B variant.
pub fn pad(channel: usize) -> Option<(Pin, u8)> {
    const PADS: [(u8, char, u8, u8); 12] = [
        (0, 'B', 5, 1),
        (0, 'B', 6, 1),
        (0, 'B', 7, 1),
        (0, 'C', 0, 1),
        (0, 'A', 1, 2),
        (0, 'C', 1, 2),
        (0, 'C', 2, 2),
        (2, 'B', 0, 2),
        (2, 'B', 2, 2),
        (2, 'B', 3, 2),
        (2, 'B', 4, 2),
        (2, 'C', 0, 4),
    ];
    let &(bank, group, index, function) = PADS.get(channel)?;
    Some((Pin::new(bank, group, index), function))
}

#[derive(Default)]
pub struct Channel {
    period: u32,
    duty: u32,
    control: u32,
}

impl Channel {
    pub fn read(&self, offset: u32) -> u32 {
        match offset {
            PERIOD => self.period,
            DUTY => self.duty,
            CONTROL => self.control,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32) {
        match offset {
            PERIOD => self.period = value,
            DUTY => self.duty = value,
            CONTROL => self.control = value,
            _ => {}
        }
    }

    pub fn waveform(&self, clock_hz: u64) -> Pwm {
        let ns = |ticks: u32| (u64::from(ticks) * 1_000_000_000).div_ceil(clock_hz.max(1));
        Pwm {
            enabled: self.control & RUNNING == RUNNING,
            period_ns: ns(self.period),
            duty_ns: ns(self.duty),
            inverted: self.control & DUTY_POSITIVE == 0,
        }
    }
}
