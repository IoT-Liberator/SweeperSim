// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::robot_classes::roborock_s50::wiring::circuits::{s50_chip, ChargerPoints};
use crate::{
    description,
    dock::{self, fixture, Dock},
    processor::{stm32f103::F103, Processor, ResetCause},
};
use cortexsim_core::Mcu;
use rapier3d_f64::prelude::Pose;

fn electrical() -> battery::Config {
    description::s50().charging.as_ref().unwrap().power.clone()
}

fn circuit() -> PowerCircuit {
    description::s50().power_circuit.clone().unwrap()
}

fn pinout() -> Pinout {
    Pinout::resolve(description::s50()).unwrap()
}

fn points() -> ChargerPoints {
    s50_chip().1.charger.unwrap()
}

fn power() -> Side {
    Side::new(PowerSection::new(&electrical(), circuit(), &pinout(), points()).unwrap())
}

/// The S50's chip with a program to reset to.
fn chip_with_program() -> F103 {
    let (mut chip, _) = s50_chip();
    chip.boot(
        &[0x2001_0000u32.to_le_bytes(), 0x0800_0009u32.to_le_bytes()].concat(),
        64,
    );
    chip
}

/// The S50's wiring of a charging side, with the side itself.
struct Side {
    power: PowerSection,
    charging: dock::Charging,
}

impl Side {
    fn new(power: PowerSection) -> Self {
        Self {
            power,
            charging: dock::Charging::new(electrical()),
        }
    }

    fn connect(&mut self, chip: &mut F103, now: u64) {
        self.idle(chip);
        self.power.connect(chip);
        self.sample(chip, now);
    }

    fn idle(&mut self, chip: &mut F103) {
        (0..3).for_each(|side| self.power.receive(chip, side, true));
        self.charging.ir.idle();
    }

    fn place(&mut self, chip: &mut F103, station: &Dock) {
        if self.charging.place(Some(station)) {
            self.idle(chip);
        }
    }

    fn sample(&mut self, chip: &mut F103, now: u64) {
        let (limits, supply_on) = self.power.charger(chip);
        let contact = self.charging.sample(now, 0., limits, supply_on);
        self.power.show(chip, &self.charging, contact);
    }

    fn switched(&self, phase: [bool; 2]) -> Option<u16> {
        self.power.switched(&self.charging.battery, phase, false)
    }
}

fn parse(xml: &str) -> Result<PowerCircuit, sweepersim_error::Error> {
    let doc = roxmltree::Document::parse(xml).unwrap();
    PowerCircuit::parse(doc.descendants().find(|n| n.has_tag_name("model")).unwrap())
}

#[test]
fn board_profile_controls_pins_and_phases() {
    const S50: &str = include_str!("../../../../../../../robots/s50/robot.sdf");
    let xml = S50
        .replace("\"pack_voltage\">mcu:PA6<", "\"pack_voltage\">mcu:PA1<")
        .replace("<sim:id_phase>0 1", "<sim:id_phase>1 0");
    assert!(parse(&xml).is_err(), "two sources in one phase");
    let xml = xml.replace("<sim:current_phase>1 0", "<sim:current_phase>0 1");
    let moved = Pinout::resolve(&description::Robot::parse(&xml).unwrap()).unwrap();
    let mut board = Side::new(
        PowerSection::new(&electrical(), parse(&xml).unwrap(), &moved, points()).unwrap(),
    );
    assert_eq!(board.switched([false, true]), Some(0));
    assert!(board.switched([true, false]).unwrap() > 0);
    let (mut chip, _) = s50_chip();
    board.sample(&mut chip, 0);
    assert!(
        chip.mcu
            .sys()
            .p
            .gpio
            .borrow()
            .analog_pin_value(0, 1)
            .unwrap()
            > 0
    );
    let shared =
        description::Robot::parse(&S50.replace("<sim:id_phase>0 1", "<sim:id_phase>0 0")).unwrap();
    let wall = PowerSection::new(
        &electrical(),
        shared.power_circuit.clone().unwrap(),
        &pinout(),
        points(),
    );
    assert!(wall
        .err()
        .is_some_and(|why| why.to_string().contains("the wall shares")));
}

#[test]
fn pilot_requires_unbroken_contact_and_gate_for_load() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let (mut chip, _) = s50_chip();
    let mut b = power();
    b.connect(&mut chip, 0);
    b.place(&mut chip, &dock);
    let voltage = [true, true];
    let current = [true, false];
    let mut sample = |ms, seated| {
        b.charging.seated = seated;
        b.sample(&mut chip, ms * crate::tick::PER_MS);
        (
            chip.mcu.gpio_read_input(4, 3),
            b.switched(voltage).unwrap(),
            b.switched(current).unwrap(),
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
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut chip = chip_with_program();
    let mut b = power();
    b.connect(&mut chip, 0);
    b.place(&mut chip, &dock);
    b.charging.seated = true;
    b.sample(&mut chip, 10 * crate::tick::PER_MS);
    chip.reset(ResetCause::Software).unwrap();
    b.connect(&mut chip, 110 * crate::tick::PER_MS);
    assert_eq!(b.switched([true, true]), Some(1303));
    assert!(!chip.mcu.gpio_read_input(4, 3));
    b.sample(&mut chip, 160 * crate::tick::PER_MS);
    assert!(chip.mcu.gpio_read_input(4, 3));
    assert_eq!(b.switched([true, false]), Some(0));
}

#[test]
fn backup_tests_preserve_dr_and_subsecond_phase_only_on_warm_reset() {
    let initial = circuit().rtc_epoch;
    let mut board = power();
    let mut chip = chip_with_program();
    board.power.fit_clock(&mut chip);
    board.connect(&mut chip, 0);
    let count = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    chip.mcu.periph_write(0x4002_101c, 4, 3 << 27);
    chip.mcu.periph_write(0x420e_0020, 4, 1);
    for id in 1..=7 {
        chip.mcu.periph_write(0x4000_6c00 + 4 * id, 2, 0x2300 + id);
    }
    chip.mcu.step_batch(10 * 72_000_000 + 35_999_999);
    assert_eq!(count(&chip.mcu), initial + 10);
    chip.reset(ResetCause::Software).unwrap();
    board.connect(&mut chip, 755_999_999);
    for id in 1..=7 {
        assert_eq!(chip.mcu.periph_read(0x4000_6c00 + 4 * id, 2), 0x2300 + id);
    }
    chip.mcu.step_batch(36_000_000);
    assert_eq!(count(&chip.mcu), initial + 10);
    chip.mcu.step_batch(1);
    assert_eq!(count(&chip.mcu), initial + 11);
    chip.boot(&[], 64);
    let mut fresh = power();
    fresh.power.fit_clock(&mut chip);
    fresh.connect(&mut chip, 0);
    assert_eq!(count(&chip.mcu), initial);
    assert_eq!(chip.mcu.periph_read(0x4000_6c08, 2), 0);
}

#[test]
fn backup_tests_watchdog_uses_virtual_seconds_even_on_hsi() {
    let (mut chip, _) = s50_chip();
    power().connect(&mut chip, 0);
    let kr = 0x4000_3000;
    chip.mcu.periph_write(kr, 2, 0x5555);
    chip.mcu.periph_write(kr + 4, 2, 6);
    chip.mcu.periph_write(kr + 8, 2, 4095);
    chip.mcu.periph_write(kr, 2, 0xcccc);
    assert_eq!(chip.mcu.step_batch(1_887_436_800 - 1), 0); // 26.2144 s at 72 MHz
    assert_eq!(chip.mcu.step_batch(1), 1);
}

#[test]
fn backup_calendar_runs_at_virtual_seconds_and_survives_reset() {
    let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    let mut board = power();
    let mut chip = chip_with_program();
    board.power.fit_clock(&mut chip);
    board.connect(&mut chip, 0);
    board.place(&mut chip, &dock);
    let initial = circuit().rtc_epoch;
    let calendar = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
    for _ in 0..1000 {
        chip.mcu.step_batch(crate::tick::PER_MS as u32);
    }
    assert_eq!(calendar(&chip.mcu), initial + 1);
    chip.reset(ResetCause::Software).unwrap();
    board.connect(&mut chip, 1000 * crate::tick::PER_MS);
    board.sample(&mut chip, 1000 * crate::tick::PER_MS);
    assert_eq!(calendar(&chip.mcu), initial + 1);
}

#[test]
fn a_robot_without_a_pack_model_stands_off_the_dock() {
    let (mut chip, _) = s50_chip();
    connect_without_pack(&mut chip, &pinout());
    let gpio = chip.mcu.sys().p.gpio.borrow();
    assert_eq!(
        [2, 5, 6].map(|pin| gpio.analog_pin_value(0, pin).unwrap()),
        [2070, 106, 3608]
    );
}
