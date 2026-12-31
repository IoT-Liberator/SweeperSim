// SPDX-License-Identifier: Apache-2.0
use super::*;
use sweepersim_parts::Icm43600;

const MS: u64 = tick::PER_MS;

/// A turning rate that rises by `RISE` rad/s each second.
const RISE: f64 = 2.0;

fn moment(tick: u64) -> Moment {
    let seconds = tick as f64 / tick::PER_SECOND as f64;
    Moment {
        tick,
        velocity: [0.0; 3],
        attitude: [0.0; 3],
        spin: [0.0, 0.0, RISE * seconds],
    }
}

fn late(total: [f64; 2]) -> Late {
    Late {
        total,
        own: [0.0; 2],
        past: VecDeque::new(),
    }
}

/// How late the spin given at `tick` is, seconds.
fn behind(given: f64, tick: u64) -> f64 {
    tick as f64 / tick::PER_SECOND as f64 - given / RISE
}

#[test]
fn the_delay_holds_whatever_the_steps() {
    let mut late = late([0.040, 0.013]);
    let mut tick = 0;
    // Steps of 2.5, 1, 7 and 0.3 ms.
    for k in 0..400 {
        tick += [2500, 1000, 7000, 300][k % 4] * MS / 1000;
        let live = moment(tick);
        late.push(live);
        if tick > 100 * MS {
            let [gyro, accel] = late.at(live);
            for (given, want) in [(gyro, 0.040), (accel, 0.013)] {
                let got = behind(given.spin[2], tick);
                assert!((got - want).abs() < 1e-6, "{got} for {want}");
            }
        }
    }
    assert!(late.past.len() < 60, "{}", late.past.len());
}

#[test]
fn the_chips_own_share_is_taken_off_and_never_more_than_all() {
    let mut late = late([0.040, 0.001]);
    for k in 0..100 {
        late.push(moment(k * 10 * MS));
    }
    let live = moment(990 * MS);
    late.chip([0.015, 0.004]);
    let [gyro, accel] = late.at(live);
    assert!((behind(gyro.spin[2], live.tick) - 0.025).abs() < 1e-6);
    assert_eq!(accel.spin, live.spin);
}

/// The counts the chip's gyroscope reads once a rising rate has gone on for a
/// second, given late by `late` if at all, and how late that is in all.
fn through_the_chip(total: Option<f64>, filter: u8) -> (f64, f64) {
    const NS: u64 = 1_000_000;
    let write = |part: &mut Icm43600, register: u8, value: u8| {
        part.start(false);
        part.write(register, 0);
        part.write(value, 0);
    };
    let mut part = Icm43600::new();
    write(&mut part, 0x23, filter);
    // 2000 degrees a second at full scale, low noise mode.
    write(&mut part, 0x1f, 0x0f);
    let mut delay = total.map(|total| late([total, 0.0]));
    if let Some(delay) = &mut delay {
        delay.chip(part.latency());
    }
    // The motion comes every 100 microseconds, so that holding it adds little.
    let step = MS / 10;
    let mut now = 0;
    for k in 0..10_000 {
        now = k * step;
        part.advance(k * NS / 10);
        let live = moment(now);
        let given = delay.as_mut().map_or(live, |delay| {
            delay.push(live);
            delay.at(live)[0]
        });
        part.set_motion([0.0; 3], given.spin);
    }
    let end = 10_000 * NS / 10;
    part.advance(end);
    part.start(false);
    part.write(0x09 + 12, end);
    part.start(true);
    let counts = i16::from_be_bytes([part.read(end), part.read(end)]);
    let rate = (f64::from(counts) / 16.4).to_radians();
    (behind(rate, now + step), part.latency()[0])
}

#[test]
fn the_whole_delay_through_the_chip_is_the_declared_one() {
    // 180 Hz and 16 Hz.
    for filter in [0x31, 0x37] {
        let (without, own) = through_the_chip(None, filter);
        let (with, _) = through_the_chip(Some(0.040), filter);
        assert!((without - own).abs() < 0.001, "{without} {own}");
        assert!((with - 0.040).abs() < 0.001, "{filter:#x}: {with}");
    }
}
