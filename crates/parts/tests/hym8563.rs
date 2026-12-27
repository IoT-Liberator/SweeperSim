// SPDX-License-Identifier: MIT OR Apache-2.0
//! The HYM8563 through its registers, as `drivers/rtc/rtc-hym8563.c` of Linux
//! and the PCF8563's datasheet use them.

use sweepersim_parts::Hym8563;

const S: u64 = 1_000_000_000;
const CONTROL_1: u8 = 0x00;
const CONTROL_2: u8 = 0x01;
const SECONDS: u8 = 0x02;
const ALARM_MINUTE: u8 = 0x09;

fn clock(set: &str) -> Hym8563 {
    Hym8563::new(set).unwrap()
}

fn write(part: &mut Hym8563, register: u8, values: &[u8], now: u64) {
    part.start(false);
    assert!(part.write(register, now));
    for &value in values {
        assert!(part.write(value, now));
    }
}

fn read(part: &mut Hym8563, register: u8, length: usize, now: u64) -> Vec<u8> {
    write(part, register, &[], now);
    part.start(true);
    (0..length).map(|_| part.read(now)).collect()
}

/// Seconds, minutes, hours, day, weekday, month, year.
fn time(part: &mut Hym8563, now: u64) -> Vec<u8> {
    read(part, SECONDS, 7, now)
}

#[test]
fn it_shows_what_it_was_set_to_and_runs_from_there() {
    let mut part = clock("2026-01-01T12:00:00");
    // A Thursday; the voltage-low bit is clear.
    assert_eq!(time(&mut part, 0), [0, 0, 0x12, 1, 4, 1, 0x26]);
    assert_eq!(time(&mut part, S - 1)[0], 0);
    assert_eq!(time(&mut part, 3_723 * S), [3, 2, 0x13, 1, 4, 1, 0x26]);
}

#[test]
fn midnight_carries_through_months_leap_days_and_the_century() {
    for (set, after) in [
        ("2028-02-28T23:59:59", [0, 0, 0, 0x29, 2, 2, 0x28]),
        ("2026-02-28T23:59:59", [0, 0, 0, 1, 0, 3, 0x26]),
        ("2026-04-30T23:59:59", [0, 0, 0, 1, 5, 5, 0x26]),
        ("2026-12-31T23:59:59", [0, 0, 0, 1, 5, 1, 0x27]),
        ("2099-12-31T23:59:59", [0, 0, 0, 1, 5, 0x81, 0]),
    ] {
        assert_eq!(time(&mut clock(set), S), after, "after {set}");
    }
}

#[test]
fn what_is_written_is_the_time_from_then_on() {
    let mut part = clock("2026-01-01T12:00:00");
    write(
        &mut part,
        SECONDS,
        &[0x58, 0x59, 0x23, 0x31, 6, 0x12, 0x30],
        5 * S,
    );
    assert_eq!(time(&mut part, 7 * S), [0, 0, 0, 1, 0, 1, 0x31]);
}

#[test]
fn stop_holds_the_time() {
    let mut part = clock("2026-01-01T12:00:00");
    write(&mut part, CONTROL_1, &[0x20], 2 * S);
    assert_eq!(time(&mut part, 60 * S)[0], 2);
    write(&mut part, CONTROL_1, &[0], 60 * S + S / 2);
    assert_eq!(time(&mut part, 61 * S)[0], 2);
    assert_eq!(time(&mut part, 61 * S + S / 2)[0], 3);
}

#[test]
fn the_alarm_pulls_the_interrupt_until_its_flag_is_cleared() {
    let mut part = clock("2026-01-01T12:00:00");
    // At minute 2 of any hour, with the interrupt on.
    write(&mut part, ALARM_MINUTE, &[0x02, 0x80, 0x80, 0x80], 0);
    write(&mut part, CONTROL_2, &[0x02], 0);
    assert_eq!(part.due(), Some(60 * S));
    part.advance(120 * S - 1);
    assert!(!part.interrupt());
    assert_eq!(part.due(), Some(120 * S));
    part.advance(120 * S);
    assert!(part.interrupt());
    assert_eq!(part.due(), None);
    assert_eq!(read(&mut part, CONTROL_2, 1, 121 * S), [0x0a]);
    // Writing a one leaves the flag, a zero clears it.
    write(&mut part, CONTROL_2, &[0x0a], 121 * S);
    assert!(part.interrupt());
    write(&mut part, CONTROL_2, &[0x02], 121 * S);
    assert!(!part.interrupt());
}

#[test]
fn an_alarm_that_is_off_or_not_let_through_leaves_the_pin() {
    let mut part = clock("2026-01-01T12:00:00");
    write(&mut part, CONTROL_2, &[0x02], 0);
    assert_eq!(part.due(), None, "every field disabled");
    part.advance(3_600 * S);
    assert!(!part.interrupt());
    write(&mut part, CONTROL_2, &[0], 3_600 * S);
    write(&mut part, ALARM_MINUTE, &[0x01], 3_600 * S);
    part.advance(3_660 * S);
    assert_eq!(read(&mut part, CONTROL_2, 1, 3_660 * S), [0x08]);
    assert!(!part.interrupt() && part.due().is_none());
}

#[test]
fn the_pointer_runs_on_and_wraps() {
    let mut part = clock("2026-01-01T12:00:00");
    // CLKOUT, timer control and count, then the control registers again.
    write(&mut part, 0x0d, &[0x83, 0x82, 0x55, 0x20], 0);
    assert_eq!(read(&mut part, 0x0d, 4, 0), [0x83, 0x82, 0x55, 0x20]);
}

#[test]
fn only_a_date_and_time_of_this_century_sets_it() {
    for set in [
        "2026-01-01",
        "1999-01-01T00:00:00",
        "2026-02-29T00:00:00",
        "2026-13-01T00:00:00",
        "2026-01-01T24:00:00",
        "2026-01-01T12:00:00Z",
    ] {
        assert!(Hym8563::new(set).is_err(), "{set}");
    }
}
