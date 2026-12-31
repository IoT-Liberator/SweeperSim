// SPDX-License-Identifier: MIT
//! The part as a board sees it: registers on SPI, samples on its own clock.

use sweepersim_parts::bmi160::{Bmi160, GYRO_PER_COUNT};

const HZ: u64 = 1_000_000;

fn set(part: &mut Bmi160, register: u8, value: u8) {
    part.select(true);
    part.write(register, 0);
    part.write(value, 0);
    part.select(false);
}

/// Both sensors on at 100 Hz, with `conf` in ACC_CONF and GYR_CONF, run
/// until the start-up times are over. Returns the time.
fn running(part: &mut Bmi160, conf: u8) -> u64 {
    set(part, 0x7e, 0x11);
    set(part, 0x7e, 0x15);
    set(part, 0x40, conf);
    set(part, 0x42, conf);
    set(part, 0x43, 0);
    part.transaction(0, 0);
    let mut now = 0;
    while now < 200_000 {
        now = next(part);
    }
    now
}

/// Advance to the next edge of the data-ready clock.
fn next(part: &mut Bmi160) -> u64 {
    let at = part.due().expect("a running part");
    part.advance(at, at);
    at
}

/// The gyroscope's z counts of the next sample.
fn sample(part: &mut Bmi160) -> i16 {
    let before = part.samples();
    // A sample is taken on the rising edge, the first of each two.
    next(part);
    if before % 2 == 1 {
        next(part);
    }
    part.latched().expect("a sample").0[2]
}

/// The counts of the first `n` samples after the rate steps from rest.
fn step(conf: u8, counts: i16, n: usize) -> Vec<i16> {
    let mut part = Bmi160::new(HZ);
    running(&mut part, conf);
    sample(&mut part);
    part.set_gyro([0.0, 0.0, f64::from(counts) * GYRO_PER_COUNT]);
    (0..n).map(|_| sample(&mut part)).collect()
}

/// What is left of a step `n` samples of 10 ms later, through a first order
/// filter of `hz`.
fn left(hz: f64, n: i32) -> f64 {
    (-std::f64::consts::TAU * hz * 0.01).exp().powi(n)
}

/// BST-BMI160-DS000-09 table of §2.4.2.1: 39.9 Hz at 100 Hz in normal mode,
/// half of it in OSR2 and a quarter in OSR4.
#[test]
fn the_low_pass_is_as_the_configuration_sets_it() {
    for (conf, hz) in [(0x28, 39.9), (0x18, 39.9 / 2.0), (0x08, 39.9 / 4.0)] {
        let got = step(conf, 10_000, 3);
        for (i, &value) in got.iter().enumerate() {
            let want = 10_000.0 * (1.0 - left(hz, i as i32 + 1));
            assert!(
                (f64::from(value) - want).abs() <= 1.0,
                "{conf:#x}: {got:?}, sample {i} wants {want}"
            );
        }
    }
}

/// White noise comes out smaller, by the share a first order filter passes.
#[test]
fn white_noise_comes_out_as_the_bandwidth_passes_it() {
    let mut part = Bmi160::new(HZ);
    running(&mut part, 0x08);
    let mut seed = 1_u64;
    let (mut input, mut output) = (0.0, 0.0);
    for _ in 0..20_000 {
        // xorshift, then spread evenly about zero.
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        let counts = (seed % 2001) as f64 - 1000.0;
        part.set_gyro([0.0, 0.0, counts * GYRO_PER_COUNT]);
        input += counts * counts;
        output += f64::from(sample(&mut part)).powi(2);
    }
    let a = left(39.9 / 4.0, 1);
    let want = ((1.0 - a) / (1.0 + a)).sqrt();
    let got = (output / input).sqrt();
    assert!((got / want - 1.0).abs() < 0.03, "{got} for {want}");
}

/// The chip's clock is its own: it may run fast against the board's.
#[test]
fn a_fast_clock_gives_more_samples() {
    let count = |error: f64| {
        let mut part = Bmi160::new(HZ);
        part.set_clock_error(error);
        running(&mut part, 0x28);
        let before = part.samples();
        let mut now = 0;
        while now < 100_200_000 {
            now = next(&mut part);
        }
        ((part.samples() - before) / 2, part.rate(now))
    };
    let (nominal, rate) = count(0.0);
    assert_eq!(rate, Some(100));
    let (fast, rate) = count(0.015);
    assert_eq!(rate, Some(102));
    let share = fast as f64 / nominal as f64;
    assert!((share - 1.015).abs() < 0.0005, "{share}");
}

/// The latency is how far behind its input a steadily rising value comes out.
#[test]
fn the_latency_is_the_delay_of_a_ramp() {
    for conf in [0x28, 0x18, 0x08] {
        let mut part = Bmi160::new(HZ);
        running(&mut part, conf);
        // 100 counts a sample: 10 000 counts a second.
        let got: Vec<i16> = (1..=100)
            .map(|k| {
                part.set_gyro([0.0, 0.0, f64::from(k * 100) * GYRO_PER_COUNT]);
                sample(&mut part)
            })
            .collect();
        let behind = (10_000.0 - f64::from(got[99])) / 10_000.0;
        let told = part.latency()[0];
        assert!(
            (behind - told).abs() <= 0.0001,
            "{conf:#x}: {behind} {told}"
        );
    }
    assert!(Bmi160::new(HZ).latency()[0] > 0.0);
}
