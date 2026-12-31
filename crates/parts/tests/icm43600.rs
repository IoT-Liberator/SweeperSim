// SPDX-License-Identifier: MIT OR Apache-2.0
//! The ICM-43600 through its registers, in the order InvenSense's Linux driver
//! for it uses them.

use sweepersim_parts::Icm43600;

const MS: u64 = 1_000_000;

fn write(part: &mut Icm43600, register: u8, value: u8, now: u64) {
    part.start(false);
    assert!(part.write(register, now));
    assert!(part.write(value, now));
}

fn read(part: &mut Icm43600, register: u8, length: usize, now: u64) -> Vec<u8> {
    part.start(false);
    part.write(register, now);
    part.start(true);
    let bytes = (0..length).map(|_| part.read(now)).collect();
    bytes
}

fn words(bytes: &[u8]) -> Vec<i16> {
    bytes
        .chunks(2)
        .map(|pair| i16::from_be_bytes([pair[0], pair[1]]))
        .collect()
}

/// Both sensors on in low noise mode, 100 samples a second, +/-4 g and
/// +/-500 degrees a second.
fn configured(now: u64) -> Icm43600 {
    let mut part = Icm43600::new();
    write(&mut part, 0x21, 2 << 5 | 9, now);
    write(&mut part, 0x20, 2 << 5 | 9, now);
    write(&mut part, 0x1f, 0x0f, now);
    part
}

#[test]
fn a_reset_is_reported_done_once() {
    let mut part = Icm43600::new();
    assert_eq!(read(&mut part, 0x75, 1, 0), [0x4e]);
    write(&mut part, 0x21, 0x49, 0);
    write(&mut part, 0x02, 0x10, 0);
    assert_eq!(read(&mut part, 0x3a, 1, 0), [0x10]);
    assert_eq!(read(&mut part, 0x3a, 1, 0), [0x00]);
    assert_eq!(read(&mut part, 0x21, 1, 0), [0], "back to reset values");
}

#[test]
fn registers_of_other_banks_are_reached_indirectly() {
    let mut part = Icm43600::new();
    write(&mut part, 0x79, 0x00, 0);
    write(&mut part, 0x7a, 0x01, 0);
    write(&mut part, 0x7b, 0x23, 0);
    write(&mut part, 0x7c, 0x00, 0);
    write(&mut part, 0x7d, 0x01, 0);
    assert_eq!(read(&mut part, 0x7e, 1, 0), [0x23]);
}

#[test]
fn its_data_registers_hold_the_motion() {
    let mut part = configured(0);
    part.set_motion(
        [0.0, -4.903_325, 9.806_65],
        [0.0, 0.0, 100_f64.to_radians()],
    );
    part.advance(10 * MS);
    // Temperature, accelerometer, gyroscope: 8192 counts a g, 65.5 a degree
    // a second, 25 degrees reads zero.
    let values = words(&read(&mut part, 0x09, 14, 10 * MS));
    assert_eq!(values, [0, 0, -4096, 8192, 0, 0, 6550]);
}

#[test]
fn packets_wait_in_the_fifo_until_the_watermark_interrupts() {
    let mut part = configured(0);
    part.set_motion([0.0, 0.0, 9.806_65], [100_f64.to_radians(), 0.0, 0.0]);
    // Counts in packets, high byte first; a watermark of three; stream into
    // the FIFO what both sensors give; active high interrupt on the watermark.
    write(&mut part, 0x35, 0x70, 0);
    write(&mut part, 0x29, 3, 0);
    write(&mut part, 0x79, 0x00, 0);
    write(&mut part, 0x7a, 0x01, 0);
    write(&mut part, 0x7b, 0x03, 0);
    write(&mut part, 0x28, 0x00, 0);
    write(&mut part, 0x06, 0x01, 0);
    write(&mut part, 0x2b, 0x04, 0);
    assert_eq!(part.due(), Some(10 * MS));
    part.advance(20 * MS);
    assert!(!part.interrupt());
    part.advance(30 * MS);
    assert!(part.interrupt());
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 3]);
    let packet = read(&mut part, 0x3f, 16, 30 * MS);
    assert_eq!(packet[0], 0x68, "accel, gyro and a timestamp");
    assert_eq!(words(&packet[1..13]), [0, 0, 8192, 6550, 0, 0]);
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 2]);
    assert_eq!(read(&mut part, 0x3a, 1, 30 * MS)[0] & 0x04, 0x04);
    assert!(!part.interrupt(), "read once");
    write(&mut part, 0x02, 0x04, 30 * MS);
    assert_eq!(read(&mut part, 0x3d, 2, 30 * MS), [0, 0]);
}

/// What is left of a step `ms` after it, behind a first order low-pass filter
/// of `hz`.
fn left(hz: f64, ms: f64) -> f64 {
    (-ms * 1e-3 * std::f64::consts::TAU * hz).exp()
}

/// The z turning rate and the x acceleration, in counts, of the first two
/// packets after a step of both 1 ms before the first sample.
fn stepped(part: &mut Icm43600) -> [[i16; 2]; 2] {
    write(part, 0x79, 0x00, 0);
    write(part, 0x7a, 0x01, 0);
    write(part, 0x7b, 0x03, 0);
    write(part, 0x28, 0x00, 0);
    part.advance(9 * MS);
    part.set_motion([9.806_65, 0.0, 9.806_65], [0.0, 0.0, 100_f64.to_radians()]);
    assert_eq!(part.due(), Some(10 * MS), "the filter moves no sample");
    part.advance(25 * MS);
    [(), ()].map(|()| {
        let packet = read(part, 0x3f, 16, 25 * MS);
        let values = words(&packet[1..13]);
        [values[5], values[0]]
    })
}

#[test]
fn a_step_is_late_by_the_filter_each_sensor_is_set_to() {
    // The reset values are 180 Hz; then each sensor on its own, and the
    // filters bypassed.
    for (gyro, accel, hz) in [
        (None, None, [Some(180.0), Some(180.0)]),
        (Some(0x37), None, [Some(16.0), Some(180.0)]),
        (None, Some(0x44), [Some(180.0), Some(53.0)]),
        (Some(0x30), Some(0x40), [None, None]),
    ] {
        let mut part = configured(0);
        for (register, value) in [(0x23, gyro), (0x24, accel)] {
            if let Some(value) = value {
                write(&mut part, register, value, 0);
            }
        }
        let got = stepped(&mut part);
        for (packet, ms) in got.into_iter().zip([1.0, 11.0]) {
            for ((value, whole), hz) in packet.into_iter().zip([6550.0, 8192.0]).zip(hz) {
                let want: f64 = whole * (1.0 - hz.map_or(0.0, |hz| left(hz, ms)));
                assert_eq!(value, want.round() as i16, "{hz:?} Hz after {ms} ms");
            }
        }
    }
}

#[test]
fn a_read_shows_one_moment_of_a_settling_value() {
    let mut part = configured(0);
    write(&mut part, 0x23, 0x37, 0);
    part.advance(10 * MS);
    part.set_motion([0.0, 0.0, 9.806_65], [0.0, 0.0, 100_f64.to_radians()]);
    part.start(false);
    part.write(0x09 + 12, 11 * MS);
    part.start(true);
    let early = [part.read(11 * MS), part.read(40 * MS)];
    let settled = words(&read(&mut part, 0x09 + 12, 2, 1000 * MS));
    let begun = (6550.0 * (1.0 - left(16.0, 1.0))).round() as i16;
    assert_eq!(words(&early), [begun], "as it was when the read began");
    assert_eq!(settled, [6550]);
}

#[test]
fn a_low_power_accelerometer_does_not_go_through_its_filter() {
    let mut part = configured(0);
    write(&mut part, 0x24, 0x47, 0);
    // Gyroscope in low noise mode, accelerometer in low power mode.
    write(&mut part, 0x1f, 0x0e, 0);
    let [[gyro, accel], _] = stepped(&mut part);
    assert_eq!(accel, 8192);
    assert!(gyro < 6550, "{gyro}");
}

#[test]
fn the_filters_read_their_reset_values() {
    let mut part = Icm43600::new();
    assert_eq!(read(&mut part, 0x23, 2, 0), [0x31, 0x41]);
}

#[test]
fn the_latency_is_that_of_the_filters_set_and_is_the_reset_one_after_a_reset() {
    let of = |hz: f64| 1.0 / (std::f64::consts::TAU * hz);
    let mut part = configured(0);
    assert_eq!(part.latency(), [of(180.0), of(180.0)]);
    write(&mut part, 0x23, 0x37, 0);
    write(&mut part, 0x24, 0x44, 0);
    assert_eq!(part.latency(), [of(16.0), of(53.0)]);
    // In low power mode the accelerometer is not filtered.
    write(&mut part, 0x1f, 0x0e, 0);
    assert_eq!(part.latency(), [of(16.0), 0.0]);
    write(&mut part, 0x02, 0x10, MS);
    assert_eq!(part.latency()[0], of(180.0));
}
