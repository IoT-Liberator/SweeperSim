// SPDX-License-Identifier: MIT OR Apache-2.0
//! Haoyu HYM8563, a real-time clock and calendar on I2C that is compatible
//! with the NXP PCF8563, as that part's datasheet and
//! `drivers/rtc/rtc-hym8563.c` of Linux use it: the counters, STOP and the
//! alarm with its interrupt.
//!
//! The time runs on the nanoseconds the caller gives, from the date the clock
//! was made with, and has never been lost: the voltage-low bit reads clear.
//! The timer and CLKOUT registers only hold what is written to them: nothing
//! counts down, no timer flag or interrupt rises and no clock comes out.

use sweepersim_error::Error;
const CONTROL_1: usize = 0x00;
const CONTROL_2: usize = 0x01;
const SECONDS: usize = 0x02;
const MINUTES: usize = 0x03;
const HOURS: usize = 0x04;
const DAYS: usize = 0x05;
const WEEKDAYS: usize = 0x06;
const MONTHS: usize = 0x07;
const YEARS: usize = 0x08;
const ALARM_MINUTE: usize = 0x09;
const ALARM_WEEKDAY: usize = 0x0c;
const CLKOUT: usize = 0x0d;
const TIMER_CONTROL: usize = 0x0e;
const REGISTERS: usize = 16;

/// The bits each register has.
const BITS: [u8; REGISTERS] = [
    0xa8, 0x1f, 0x7f, 0x7f, 0x3f, 0x3f, 0x07, 0x9f, 0xff, 0xff, 0xbf, 0xbf, 0x87, 0x83, 0x83, 0xff,
];
const STOP: u8 = 0x20;
const ALARM_FLAG: u8 = 0x08;
const TIMER_FLAG: u8 = 0x04;
const ALARM_INTERRUPT: u8 = 0x02;
const CENTURY: u8 = 0x80;
const ALARM_OFF: u8 = 0x80;
const SECOND: u64 = 1_000_000_000;

/// One clock, as its bus and its interrupt line see it. Times are nanoseconds.
#[derive(Clone, Debug)]
pub struct Hym8563 {
    /// As on the bus, the counters in BCD.
    registers: [u8; REGISTERS],
    pointer: usize,
    addressing: bool,
    now: u64,
    /// When the seconds count on.
    next: u64,
}

fn bcd(value: u8) -> u8 {
    value / 10 << 4 | value % 10
}

fn binary(bcd: u8) -> u8 {
    (bcd >> 4) * 10 + (bcd & 0x0f)
}

/// The chip takes every fourth year for a leap year, which holds from 2000 to
/// 2099.
fn days_in(month: u8, year: u8) -> u8 {
    match month {
        2 if year % 4 == 0 => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// Year after 2000, month, day, hour, minute and second.
fn parse(text: &str) -> Option<[u8; 6]> {
    let shape = "20dd-dd-ddTdd:dd:dd";
    let fits = text.len() == shape.len()
        && text.bytes().zip(shape.bytes()).all(|(c, s)| match s {
            b'd' => c.is_ascii_digit(),
            _ => c == s,
        });
    if !fits {
        return None;
    }
    let mut fields = [0; 6];
    for (n, field) in fields.iter_mut().enumerate() {
        *field = text[2 + 3 * n..4 + 3 * n].parse().ok()?;
    }
    let [year, month, day, hour, minute, second] = fields;
    let date = (1..=12).contains(&month) && (1..=days_in(month, year)).contains(&day);
    (date && hour < 24 && minute < 60 && second < 60).then_some(fields)
}

impl Hym8563 {
    /// A clock that shows `date`, `2000-01-01T00:00:00` to
    /// `2099-12-31T23:59:59`, at time zero.
    pub fn new(date: &str) -> Result<Self, Error> {
        let [year, month, day, hour, minute, second] = parse(date).ok_or_else(|| {
            Error::damaged(format!("{date}: not a date and time of 2000 to 2099"))
        })?;
        // 2000-01-01 was a Saturday, weekday 6 counted from Sunday.
        let days = (0..year)
            .map(|y| if y % 4 == 0 { 366 } else { 365 })
            .chain((1..month).map(|m| u32::from(days_in(m, year))))
            .sum::<u32>()
            + u32::from(day - 1);
        let mut registers = [0; REGISTERS];
        registers[CONTROL_1] = 0x08;
        for (at, value) in [
            (SECONDS, second),
            (MINUTES, minute),
            (HOURS, hour),
            (DAYS, day),
            (WEEKDAYS, ((days + 6) % 7) as u8),
            (MONTHS, month),
            (YEARS, year),
        ] {
            registers[at] = bcd(value);
        }
        registers[ALARM_MINUTE..=ALARM_WEEKDAY].fill(ALARM_OFF);
        registers[CLKOUT] = 0x80;
        registers[TIMER_CONTROL] = 0x03;
        Ok(Self {
            registers,
            pointer: 0,
            addressing: false,
            now: 0,
            next: SECOND,
        })
    }

    /// Count the counter at `at` on, from `last` back to `first`: `true` when
    /// it went back. Bits above the number stay.
    fn count(&mut self, at: usize, first: u8, last: u8) -> bool {
        let number = if at == MONTHS { !CENTURY } else { 0xff };
        let value = binary(self.registers[at] & number);
        let back = value >= last;
        let value = if back { first } else { value + 1 };
        self.registers[at] = self.registers[at] & !number | bcd(value);
        back
    }

    /// One second on.
    fn tick(&mut self) {
        if !self.count(SECONDS, 0, 59) {
            return;
        }
        if self.count(MINUTES, 0, 59) && self.count(HOURS, 0, 23) {
            self.count(WEEKDAYS, 0, 6);
            let month = binary(self.registers[MONTHS] & !CENTURY);
            let last = days_in(month, binary(self.registers[YEARS]));
            if self.count(DAYS, 1, last) && self.count(MONTHS, 1, 12) && self.count(YEARS, 0, 99) {
                self.registers[MONTHS] ^= CENTURY;
            }
        }
        if self.alarm_matches() {
            self.registers[CONTROL_2] |= ALARM_FLAG;
        }
    }

    /// The alarm's fields that are on, each with the counter it compares to.
    fn alarm(&self) -> impl Iterator<Item = (u8, u8)> + '_ {
        [MINUTES, HOURS, DAYS, WEEKDAYS]
            .into_iter()
            .zip(&self.registers[ALARM_MINUTE..=ALARM_WEEKDAY])
            .filter(|(_, &alarm)| alarm & ALARM_OFF == 0)
            .map(|(counter, &alarm)| (alarm, self.registers[counter]))
    }

    fn alarm_matches(&self) -> bool {
        self.alarm().next().is_some() && self.alarm().all(|(alarm, counter)| alarm == counter)
    }

    fn stopped(&self) -> bool {
        self.registers[CONTROL_1] & STOP != 0
    }

    /// Count the seconds that have passed by `now`.
    pub fn advance(&mut self, now: u64) {
        self.now = self.now.max(now);
        while !self.stopped() && self.next <= self.now {
            self.next += SECOND;
            self.tick();
        }
    }

    /// When the alarm can next pull the interrupt: the next full minute.
    pub fn due(&self) -> Option<u64> {
        let control = self.registers[CONTROL_2];
        let waiting = control & ALARM_INTERRUPT != 0 && control & ALARM_FLAG == 0;
        (waiting && !self.stopped() && self.alarm().next().is_some()).then(|| {
            let seconds = binary(self.registers[SECONDS]);
            self.next + u64::from(59_u8.saturating_sub(seconds)) * SECOND
        })
    }

    /// Whether the INT pin, open drain and active low, is pulled down.
    pub fn interrupt(&self) -> bool {
        let control = self.registers[CONTROL_2];
        control & ALARM_INTERRUPT != 0 && control & ALARM_FLAG != 0
    }

    fn write_register(&mut self, at: usize, value: u8) {
        let mut value = value & BITS[at];
        match at {
            // A one leaves a flag as it is.
            CONTROL_2 => {
                let flags = ALARM_FLAG | TIMER_FLAG;
                value &= self.registers[at] | !flags;
            }
            // Releasing STOP starts a whole second.
            CONTROL_1 if self.stopped() && value & STOP == 0 => self.next = self.now + SECOND,
            _ => {}
        }
        self.registers[at] = value;
    }

    pub fn start(&mut self, read: bool) {
        self.addressing = !read;
    }

    /// `true`: acknowledged.
    pub fn write(&mut self, byte: u8, now: u64) -> bool {
        self.advance(now);
        if std::mem::take(&mut self.addressing) {
            self.pointer = usize::from(byte) % REGISTERS;
        } else {
            self.write_register(self.pointer, byte);
            self.pointer = (self.pointer + 1) % REGISTERS;
        }
        true
    }

    pub fn read(&mut self, now: u64) -> u8 {
        self.advance(now);
        let byte = self.registers[self.pointer];
        self.pointer = (self.pointer + 1) % REGISTERS;
        byte
    }
}
