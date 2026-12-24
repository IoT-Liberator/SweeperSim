// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{dock::fixture, robot};
use rapier3d_f64::prelude::Pose;

fn electrical() -> battery::Config {
    robot::s50().charging.as_ref().unwrap().power.clone()
}

fn circuit() -> PowerCircuit {
    robot::s50().power_circuit.clone().unwrap()
}

fn pinout() -> Pinout {
    Pinout::resolve(robot::s50()).unwrap()
}

fn power() -> PowerSection {
    PowerSection::new(electrical(), circuit(), &pinout()).unwrap()
}

fn parse(xml: &str) -> Result<PowerCircuit, String> {
    let doc = roxmltree::Document::parse(xml).unwrap();
    PowerCircuit::parse(doc.descendants().find(|n| n.has_tag_name("model")).unwrap())
}

#[test]
fn board_profile_controls_pins_and_phases() {
    const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");
    let xml = S50
        .replace("\"pack_voltage\">mcu:PA6<", "\"pack_voltage\">mcu:PA1<")
        .replace("<sim:id_phase>0 1", "<sim:id_phase>1 0");
    assert!(parse(&xml).is_err(), "two sources in one phase");
    let xml = xml.replace("<sim:current_phase>1 0", "<sim:current_phase>0 1");
    let moved = Pinout::resolve(&robot::Robot::parse(&xml).unwrap()).unwrap();
    let mut board = PowerSection::new(electrical(), parse(&xml).unwrap(), &moved).unwrap();
    assert_eq!(board.switched([false, true], false), Some(0));
    assert!(board.switched([true, false], false).unwrap() > 0);
    let mut mcu = Mcu::default();
    mcu.init();
    board.sample(&mcu, 0, 0.);
    assert!(mcu.sys().p.gpio.borrow().analog_pin_value(0, 1).unwrap() > 0);
    let shared = robot::Robot::parse(&S50.replace("<sim:id_phase>0 1", "<sim:id_phase>0 0")).unwrap();
    let wall = PowerSection::new(electrical(), shared.power_circuit.clone().unwrap(), &pinout());
    assert!(wall.err().is_some_and(|why| why.contains("the wall shares")));
}

#[test]
fn pilot_requires_unbroken_contact_and_gate_for_load() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    let mut b = power();
    b.connect(&mcu, 0);
    b.place(&mcu, Some(&dock));
    let voltage = [true, true];
    let current = [true, false];
    let mut sample = |ms, seated| {
        b.charging.seated = seated;
        b.sample(&mcu, ms * crate::tick::PER_MS, 0.);
        (
            mcu.gpio_read_input(4, 3),
            b.switched(voltage, false).unwrap(),
            b.switched(current, false).unwrap(),
        )
    };
    let pilot = (false, 1303, 0); // 4.2 V / 4 on the 3.3 V ADC
    assert_eq!(sample(0, true), pilot);
    assert_eq!(sample(149, true), pilot);
    assert_eq!(sample(150, false), (false, 0, 0));
    assert_eq!(sample(160, true), pilot);
    assert_eq!(sample(309, true), pilot);
    assert_eq!(sample(310, true), (true, 4095, 0));
    // Opening the physical circuit removes the detector voltage too.
    assert_eq!(sample(311, false), (false, 0, 0));
}

#[test]
fn mcu_reset_preserves_elapsed_time_on_the_external_dock() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
    let mut mcu = Mcu::default();
    mcu.init();
    let mut b = power();
    b.connect(&mcu, 0);
    b.place(&mcu, Some(&dock));
    b.charging.seated = true;
    b.sample(&mcu, 10 * crate::tick::PER_MS, 0.);
    b.retain(&mcu);
    mcu.init();
    b.connect(&mcu, 110 * crate::tick::PER_MS);
    assert_eq!(b.switched([true, true], false), Some(1303));
    assert!(!mcu.gpio_read_input(4, 3));
    b.sample(&mcu, 160 * crate::tick::PER_MS, 0.);
    assert!(mcu.gpio_read_input(4, 3));
    assert_eq!(b.switched([true, false], false), Some(0));
}

#[test]
fn backup_tests_preserve_dr_and_subsecond_phase_only_on_warm_reset() {
    let initial = circuit().rtc_epoch;
    let mut board = power();
    let mut mcu = Mcu::default();
    mcu.init();
    board.connect(&mcu, 0);
    let count = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    mcu.periph_write(0x4002_101c, 4, 3 << 27);
    mcu.periph_write(0x420e_0020, 4, 1);
    for id in 1..=7 {
        mcu.periph_write(0x4000_6c00 + 4 * id, 2, 0x2300 + id);
    }
    mcu.step_batch(10 * 72_000_000 + 35_999_999);
    assert_eq!(count(&mcu), initial + 10);
    board.retain(&mcu);
    mcu.init();
    board.connect(&mcu, 755_999_999);
    for id in 1..=7 {
        assert_eq!(mcu.periph_read(0x4000_6c00 + 4 * id, 2), 0x2300 + id);
    }
    mcu.step_batch(36_000_000);
    assert_eq!(count(&mcu), initial + 10);
    mcu.step_batch(1);
    assert_eq!(count(&mcu), initial + 11);
    mcu.init();
    power().connect(&mcu, 0);
    assert_eq!(count(&mcu), initial);
    assert_eq!(mcu.periph_read(0x4000_6c08, 2), 0);
}

#[test]
fn backup_tests_watchdog_uses_virtual_seconds_even_on_hsi() {
    let mut mcu = Mcu::default();
    mcu.init();
    power().connect(&mcu, 0);
    let kr = 0x4000_3000;
    mcu.periph_write(kr, 2, 0x5555);
    mcu.periph_write(kr + 4, 2, 6);
    mcu.periph_write(kr + 8, 2, 4095);
    mcu.periph_write(kr, 2, 0xcccc);
    assert_eq!(mcu.step_batch(1_887_436_800 - 1), 0); // 26.2144 s at 72 MHz
    assert_eq!(mcu.step_batch(1), 1);
}

#[test]
fn backup_calendar_runs_at_virtual_seconds_and_survives_reset() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut board = power();
    let mut mcu = Mcu::default();
    mcu.init();
    board.connect(&mcu, 0);
    board.place(&mcu, Some(&dock));
    let initial = circuit().rtc_epoch;
    let calendar = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    for _ in 0..1000 {
        mcu.step_batch(crate::tick::PER_MS as u32);
    }
    board.retain(&mcu);
    assert_eq!(calendar(&mcu), initial + 1);
    mcu.init();
    board.connect(&mcu, 1000 * crate::tick::PER_MS);
    board.retain(&mcu);
    board.sample(&mcu, 1000 * crate::tick::PER_MS, 0.);
    assert_eq!(calendar(&mcu), initial + 1);
}

#[test]
fn a_robot_without_a_pack_model_stands_off_the_dock() {
    let mut mcu = Mcu::default();
    mcu.init();
    connect_without_pack(&mcu, &pinout());
    let gpio = mcu.sys().p.gpio.borrow();
    assert_eq!([2, 5, 6].map(|pin| gpio.analog_pin_value(0, pin).unwrap()), [2070, 106, 3608]);
}
