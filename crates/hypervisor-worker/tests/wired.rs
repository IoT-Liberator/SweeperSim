// SPDX-License-Identifier: MIT OR Apache-2.0
//! Parts on an RK3308's pads and converter inputs: what is the adapters' own.

use sweepersim_chip_rockchip_rk3308::{Pin, Rk3308, Signal};
use sweepersim_hypervisor_worker::wired::{FloorSensor, SwitchOutput, Wired};
use sweepersim_parts::{Pulses, Reflective, Sgm48752};

const MS: u64 = 1_000_000;
const GPIO1: u64 = 0xff23_0000;
const GPIO2: u64 = 0xff24_0000;
const SARADC: u64 = 0xff1e_0000;

fn set(c: &mut Rk3308, at: u64, value: u32) {
    assert!(c.write(at, 4, value));
}

fn convert(c: &mut Rk3308, channel: u32, now: u64) -> u32 {
    set(c, SARADC + 0x08, 0);
    set(c, SARADC + 0x08, 0x28 | channel);
    c.advance(now);
    c.read(SARADC, 4).unwrap()
}

fn counts(millivolts: u32) -> u32 {
    millivolts * 1024 / 1800
}

#[test]
fn a_late_call_gets_every_edge_one_at_a_time() {
    let mut pulses = Wired::new(Pulses::new(1_000_000_000, 0));
    pulses.part().set_rate(500.0);
    // Served 9 ms late: every call gives the next edge until none is overdue.
    let (mut edges, mut level) = (0, false);
    while pulses.due().is_some_and(|due| due <= 10 * MS) {
        pulses.advance(10 * MS);
        edges += usize::from(pulses.level() != Some(level));
        level = pulses.level() == Some(true);
        assert!(edges <= 10);
    }
    assert_eq!(edges, 10, "five periods of 2 ms");
}

#[test]
fn a_floor_sensor_is_bright_while_its_emitter_pad_is_high() {
    let mut c = Rk3308::new();
    let sensor = Wired::new(Reflective::new(0.2));
    let part = sensor.clone();
    let emitter = Pin::new(2, 'B', 4);
    let lit = true;
    c.connect_analog(3, Box::new(FloorSensor { part, emitter, lit }));
    sensor.part().set_reflection(1.4);
    assert_eq!(convert(&mut c, 3, MS), counts(200));
    set(&mut c, GPIO2 + 0x04, 1 << 12);
    set(&mut c, GPIO2, 1 << 12);
    assert_eq!(convert(&mut c, 3, 2 * MS), counts(1400));
}

#[test]
fn a_lamp_lit_by_a_low_pad_is_dark_while_the_pad_is_high() {
    let mut c = Rk3308::new();
    let sensor = Wired::new(Reflective::new(0.2));
    let part = sensor.clone();
    let emitter = Pin::new(2, 'B', 4);
    let lit = false;
    c.connect_analog(3, Box::new(FloorSensor { part, emitter, lit }));
    sensor.part().set_reflection(1.4);
    set(&mut c, GPIO2 + 0x04, 1 << 12);
    assert_eq!(convert(&mut c, 3, MS), counts(1400));
    set(&mut c, GPIO2, 1 << 12);
    assert_eq!(convert(&mut c, 3, 2 * MS), counts(200));
}

#[test]
fn a_switch_output_follows_its_select_pads() {
    let mut c = Rk3308::new();
    let switch = Wired::new(Sgm48752::default());
    let select = [Pin::new(1, 'A', 1), Pin::new(1, 'A', 0)];
    let part = switch.clone();
    c.connect_analog(
        5,
        Box::new(SwitchOutput {
            part,
            output: 1,
            select,
        }),
    );
    switch.part().set_input(6, Some(0.9));
    set(&mut c, GPIO1 + 0x04, 0b11);
    set(&mut c, GPIO1, 0b01);
    assert_eq!(convert(&mut c, 5, MS), counts(900));
}
