// SPDX-License-Identifier: MIT OR Apache-2.0
//! Temperature sensor ADC, as `drivers/thermal/rockchip_thermal.c` drives it
//! on the RK3308: in automatic mode the enabled channels are converted every
//! period and compared with an alarm and a shutdown code; in user mode software
//! starts one conversion at a time. The die stays at one temperature.
//!
//! A passed shutdown comparator is only reported: neither the CRU nor the
//! shutdown pin is asked for a reset. The debounce counts are not modelled.

const USER_CONTROL: u32 = 0x00;
const AUTO_CONTROL: u32 = 0x04;
const INTERRUPT_ENABLE: u32 = 0x08;
const INTERRUPT_PENDING: u32 = 0x0c;
const DATA: u32 = 0x20;
const ALARM: u32 = 0x30;
const SHUTDOWN: u32 = 0x40;
const ALARM_DEBOUNCE: u32 = 0x60;
const SHUTDOWN_DEBOUNCE: u32 = 0x64;
const PERIOD: u32 = 0x68;
const HOT_PERIOD: u32 = 0x6c;

const CHANNELS: usize = 2;
/// `USER_CONTROL`: the channel in bits 2:0, then these.
const POWER: u32 = 1 << 3;
const START: u32 = 1 << 4;
const BY_SOFTWARE: u32 = 1 << 5;
const BUSY: u32 = 1 << 12;
/// `AUTO_CONTROL`: automatic mode, and from bit 4 one bit per channel.
const AUTOMATIC: u32 = 1;
const FIRST_CHANNEL: u32 = 4;
/// `INTERRUPT_PENDING`: one bit per channel for the alarm, then from bit 4 for
/// the shutdown. `INTERRUPT_ENABLE` has the alarm bits in the same places.
const SHUTDOWN_PENDING: u32 = 4;
const ALARMS: u32 = (1 << CHANNELS) - 1;
/// Clocks of a conversion software starts.
const CONVERSION_CLOCKS: u32 = 13;

const DIE_MILLIDEGREES: u32 = 31_000;
/// The die temperature as the chip converts it: around room temperature its
/// curve has code 429 at 30 °C and gains 11 codes in 5 °C.
const DIE_CODE: u32 = 429 + (DIE_MILLIDEGREES - 30_000) * 11 / 5_000;

#[derive(Default)]
pub struct Tsadc {
    user: u32,
    auto: u32,
    enable: u32,
    pending: u32,
    data: [u32; CHANNELS],
    alarm: [u32; CHANNELS],
    shutdown: [u32; CHANNELS],
    debounce: [u32; 2],
    period: u32,
    hot_period: u32,
    clock_hz: u64,
    /// When the next automatic round ends.
    round: Option<u64>,
    /// When the conversion software started ends.
    single: Option<u64>,
}

impl Tsadc {
    pub fn due(&self) -> Option<u64> {
        self.round.into_iter().chain(self.single).min()
    }

    pub fn advance(&mut self, now: u64) {
        if self.single.is_some_and(|at| at <= now) {
            self.single = None;
            if let Some(data) = self.data.get_mut((self.user & 7) as usize) {
                *data = DIE_CODE;
            }
        }
        if let Some(at) = self.round.filter(|&at| at <= now) {
            let hot = self.convert_enabled();
            let period = if hot { self.hot_period } else { self.period };
            self.round = Some(self.after(at, period).max(now + 1));
        }
    }

    /// One automatic round. `true`: a channel is above its alarm code.
    fn convert_enabled(&mut self) -> bool {
        let mut hot = false;
        for n in 0..CHANNELS {
            if self.auto & 1 << (FIRST_CHANNEL + n as u32) == 0 {
                continue;
            }
            self.data[n] = DIE_CODE;
            if DIE_CODE > self.alarm[n] {
                self.pending |= 1 << n;
                hot = true;
            }
            if DIE_CODE > self.shutdown[n] {
                self.pending |= 1 << (SHUTDOWN_PENDING + n as u32);
            }
        }
        hot
    }

    /// The time `clocks` of the converter's clock after `from`.
    fn after(&self, from: u64, clocks: u32) -> u64 {
        from + (u64::from(clocks.max(1)) * 1_000_000_000).div_ceil(self.clock_hz.max(1))
    }

    pub fn irq(&self) -> bool {
        self.pending & self.enable & ALARMS != 0
    }

    pub fn read(&self, offset: u32) -> u32 {
        let channel = |values: &[u32; CHANNELS], first| values[((offset - first) / 4) as usize];
        match offset {
            USER_CONTROL => self.user | if self.single.is_some() { BUSY } else { 0 },
            AUTO_CONTROL => self.auto,
            INTERRUPT_ENABLE => self.enable,
            INTERRUPT_PENDING => self.pending,
            DATA | 0x24 => channel(&self.data, DATA),
            ALARM | 0x34 => channel(&self.alarm, ALARM),
            SHUTDOWN | 0x44 => channel(&self.shutdown, SHUTDOWN),
            ALARM_DEBOUNCE => self.debounce[0],
            SHUTDOWN_DEBOUNCE => self.debounce[1],
            PERIOD => self.period,
            HOT_PERIOD => self.hot_period,
            _ => 0,
        }
    }

    pub fn write(&mut self, offset: u32, value: u32, now: u64, clock_hz: u64) {
        self.clock_hz = clock_hz;
        match offset {
            USER_CONTROL => {
                self.user = value & !BUSY;
                let started = POWER | START | BY_SOFTWARE;
                self.single =
                    (value & started == started).then(|| self.after(now, CONVERSION_CLOCKS));
            }
            AUTO_CONTROL => {
                self.auto = value;
                if value & AUTOMATIC == 0 {
                    self.round = None;
                } else if self.round.is_none() {
                    self.round = Some(self.after(now, self.period));
                }
            }
            INTERRUPT_ENABLE => self.enable = value,
            // Writing a one clears.
            INTERRUPT_PENDING => self.pending &= !value,
            ALARM | 0x34 => self.alarm[((offset - ALARM) / 4) as usize] = value,
            SHUTDOWN | 0x44 => self.shutdown[((offset - SHUTDOWN) / 4) as usize] = value,
            ALARM_DEBOUNCE => self.debounce[0] = value,
            SHUTDOWN_DEBOUNCE => self.debounce[1] = value,
            PERIOD => self.period = value,
            HOT_PERIOD => self.hot_period = value,
            _ => {}
        }
    }
}
