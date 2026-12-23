// SPDX-License-Identifier: Apache-2.0
//! A pulse train on a pad, as a tachometer or an encoder channel gives one.

use sweepersim_chip_rockchip_rk3308::Signal;
use sweepersim_hypervisor_worker::parts::pulses::Pulses;

const MS: u64 = 1_000_000;

#[test]
fn it_holds_still_until_it_has_a_rate() {
    let mut pulses = Pulses::new();
    pulses.advance(10 * MS);
    assert_eq!(pulses.due(), None);
    assert_eq!(pulses.level(), Some(false));
}

#[test]
fn each_period_is_one_rise_and_one_fall() {
    let mut pulses = Pulses::new();
    pulses.set_rate(500.0);
    let mut edges = 0;
    let mut level = false;
    let mut now = 0;
    while let Some(due) = pulses.due().filter(|&due| due <= 10 * MS) {
        assert!(due > now);
        now = due;
        pulses.advance(now);
        edges += usize::from(pulses.level() != Some(level));
        level = pulses.level() == Some(true);
    }
    assert_eq!(edges, 10, "five periods of 2 ms");
    pulses.set_rate(0.0);
    assert_eq!(pulses.due(), None);
}
