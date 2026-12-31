// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    description,
    processor::stm32f103::F103,
    robot_classes::roborock_s50::wiring::circuits::{s50_chip, Points},
};
use cortexsim_core::Mcu;

const GPIOD_CRH: u32 = 0x4001_1404;
const GPIOD_BSRR: u32 = 0x4001_1410;

fn response() -> description::WallResponse {
    description::s50()
        .model
        .sensors
        .iter()
        .find_map(|s| s.wall.clone())
        .unwrap()
}

fn pinout() -> crate::robot_classes::roborock_s50::wiring::pinout::Pinout {
    crate::robot_classes::roborock_s50::wiring::pinout::Pinout::resolve(description::s50()).unwrap()
}

/// What PA0 carries: the analog source, none when unwired.
fn pin(mcu: &Mcu) -> Option<u16> {
    mcu.sys().p.gpio.borrow().analog_pin_value(0, 0)
}

/// The MCU's select outputs, as the firmware's phase writes put them:
/// GPIOD clocked, PD9 and PD11 push-pull outputs at `select`.
fn select(mcu: &Mcu, pd9: bool, pd11: bool) {
    mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 5));
    mcu.periph_write(
        GPIOD_CRH,
        4,
        (mcu.periph_read(GPIOD_CRH, 4) & !0xf0f0) | 0x2020,
    );
    let bit = |level: bool, pin: u32| if level { 1 << pin } else { 1 << (pin + 16) };
    mcu.periph_write(GPIOD_BSRR, 4, bit(pd9, 9) | bit(pd11, 11));
}

#[test]
fn mux_changes_on_gpio_writes_without_an_intervening_batch() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.attach_scene(
        (60, 60, 0.05),
        &".".repeat(3600),
        [1.232, 1.5, std::f64::consts::PI],
        None,
        &crate::dock::fixture([1., 1.5, 0.]),
    )
    .unwrap();
    b.advance_motion(true);
    assert!(b.world.charging.as_ref().unwrap().seated);
    b.motion.as_mut().unwrap().wall.set(2759);
    b.update_wall();
    let mcu = &b.chip.mcu;
    select(mcu, false, false);
    assert_eq!(pin(mcu), Some(2759));
    select(mcu, false, true);
    let id = pin(mcu).unwrap();
    assert!((3400..=3600).contains(&id));
    select(mcu, true, false);
    assert_eq!(pin(mcu), Some(0)); // pilot cannot feed the load
    select(mcu, true, true);
    assert_eq!(pin(mcu), Some(1303));
    b.sample_power(150 * PER_MS, 0.);
    b.update_wall();
    let mcu = &b.chip.mcu;
    assert_eq!(pin(mcu), Some(4095));
    mcu.periph_write(0x4002_1018, 4, mcu.periph_read(0x4002_1018, 4) | (1 << 6));
    mcu.periph_write(0x4001_1804, 4, 0x4442_4444);
    mcu.periph_write(0x4001_1810, 4, 1 << 12);
    assert!((2220..=2230).contains(&pin(mcu).unwrap()));
    b.sample_power(153 * PER_MS, 0.);
    b.update_wall();
    let mcu = &b.chip.mcu;
    select(mcu, true, false);
    assert!(matches!(pin(mcu), Some(1..=4094)));
    select(mcu, false, false);
    assert_eq!(pin(mcu), Some(2759));
    mcu.periph_write(GPIOD_CRH, 4, 0x4444_4444);
    assert_eq!(pin(mcu), None);
    assert_eq!(mcu.sys().instruction_count(), 0);
}

#[test]
fn a_scene_changes_the_supply_but_never_reseeds_the_pack_or_the_clock() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    b.drive(0., 0.);
    let adc = |b: &McuHalf| {
        b.chip
            .mcu
            .sys()
            .p
            .gpio
            .borrow()
            .analog_pin_value(0, 6)
            .unwrap()
    };
    let initial = adc(&b);
    let grid = ".".repeat(3600);
    let at = [1.232, 1.5, std::f64::consts::PI];
    let station = crate::dock::fixture([1., 1.5, 0.]);
    b.chip.mcu.periph_write(0x4000_7000, 4, 1 << 8); // DBP
    b.chip.mcu.periph_write(0x4000_6c04, 2, 0x4321);
    b.chip.mcu.periph_write(0x4000_2804, 2, 1 << 4); // CNF
    b.chip.mcu.periph_write(0x4000_281c, 2, 0x2468);
    b.chip.mcu.periph_write(0x4000_2804, 2, 0);
    // Accumulate a readily observable amount of discharge without
    // stepping the CPU. Sampling earlier must not undo elapsed time.
    b.ticks = 300_000 * PER_MS;
    b.sample_power(b.ticks, 1200.);
    b.sample_power(b.ticks - 1, 0.);
    let drained = adc(&b);
    assert!(drained < initial);
    for spec in [&station, &Default::default(), &station, &Default::default()] {
        b.attach_scene((60, 60, 0.05), &grid, at, None, spec)
            .unwrap();
        b.advance_motion(true);
        assert_eq!(b.chip.mcu.periph_read(0x4000_6c04, 2), 0x4321);
        assert_eq!(b.chip.mcu.periph_read(0x4000_281c, 2), 0x2468);
        assert_eq!(
            b.world.charging.as_ref().unwrap().seated,
            spec.dock.is_some()
        );
        assert!(!b.chip.mcu.gpio_read_input(4, 3)); // fresh pilot or no station
        if spec.dock.is_none() {
            assert_eq!(adc(&b), drained);
            assert!(b.world.charging.as_ref().unwrap().ir.next.is_none());
            for [p, n] in [[2, 6], [4, 0], [1, 5]] {
                assert!(b.chip.mcu.gpio_read_input(p, n));
            }
            for sel in [[true, false], [true, true]] {
                select(&b.chip.mcu, sel[0], sel[1]);
                assert_eq!(pin(&b.chip.mcu), Some(0));
            }
        }
    }
}

#[test]
fn the_code_is_on_the_pin_only_in_the_wall_phase() {
    let (mut chip, points) = s50_chip();
    let mut wall = Wall::new(Some(response()));
    // No code yet: nothing to apply.
    select(&chip.mcu, false, false);
    wall.update(&mut chip, &pinout(), &points, None);
    assert_eq!(pin(&chip.mcu), None);
    wall.set(1794);
    // The MCU's three-way selector and the fourth combination, in the
    // firmware's order and out of it.
    for (pd9, pd11, want) in [
        (false, false, Some(1794)),
        (true, false, None),
        (true, true, None),
        (false, true, None),
        (false, false, Some(1794)),
        (true, true, None),
    ] {
        select(&chip.mcu, pd9, pd11);
        wall.update(&mut chip, &pinout(), &points, None);
        assert_eq!(pin(&chip.mcu), want, "PD9 {pd9} PD11 {pd11}");
    }
    // A new code while in the phase is applied at once, and held after
    // the next update with the same inputs.
    select(&chip.mcu, false, false);
    wall.set(1500);
    wall.update(&mut chip, &pinout(), &points, None);
    wall.update(&mut chip, &pinout(), &points, None);
    assert_eq!(pin(&chip.mcu), Some(1500));
    // The pins as inputs, as at reset: the MCU drives no select.
    chip.mcu.periph_write(GPIOD_CRH, 4, 0x4444_4444);
    wall.update(&mut chip, &pinout(), &points, None);
    assert_eq!(pin(&chip.mcu), None);
}

#[test]
fn a_model_without_the_response_leaves_the_pin_alone() {
    // No switch beside this chip: the pin shows what is put there.
    let mut chip = F103::default();
    chip.boot(&[], 64);
    let points = Points::default();
    chip.mcu.gpio_set_analog(0, 0, 777);
    let mut wall = Wall::new(None);
    wall.set(1794);
    for (pd9, pd11) in [(false, false), (true, false), (true, true), (false, true)] {
        select(&chip.mcu, pd9, pd11);
        wall.update(&mut chip, &pinout(), &points, None);
        assert_eq!(pin(&chip.mcu), Some(777));
    }
}

/// Run the bench to `end` as advance_batch does, minus the CPU: act at
/// every deadline, on batches of at most 128 ticks like the board's.
fn run(bench: &mut McuHalf, end: u64) {
    while bench.ticks < end {
        bench.advance_motion(true);
        let deadline = bench.deadline(end).min(bench.ticks + 128);
        assert!(deadline > bench.ticks);
        bench.ticks = deadline;
    }
}

#[test]
fn the_ray_reaches_pa0_through_the_events_in_the_wall_phase() {
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench.drive(0.0, 0.0);
    let grid: String = (0..40)
        .flat_map(|j| (0..40).map(move |i| (i, j)))
        .map(|(i, j)| {
            if i == 0 || j == 0 || i == 39 || j == 39 {
                '#'
            } else {
                '.'
            }
        })
        .collect();
    // The south wall's face at y = 0.05, 10 mm from the shell.
    bench
        .attach_scene(
            (40, 40, 0.05),
            &grid,
            [1.0, 0.05 + 0.1765 + 0.010, 0.0],
            None,
            &Default::default(),
        )
        .unwrap();
    select(&bench.chip.mcu, true, false);
    run(&mut bench, 20 * physics::SPAN);
    // The code is in the MCU thread, the pin waits for the phase.
    let held = bench.motion.as_ref().unwrap().wall.code.unwrap();
    assert!((i32::from(held) - 2278).abs() <= 1, "{held}");
    assert_eq!(pin(&bench.chip.mcu), Some(0));
    select(&bench.chip.mcu, false, false);
    run(&mut bench, 21 * physics::SPAN);
    assert_eq!(pin(&bench.chip.mcu), Some(held));
    select(&bench.chip.mcu, true, true);
    run(&mut bench, 22 * physics::SPAN);
    assert_eq!(pin(&bench.chip.mcu), Some(0));
    // A board that restarted holds nothing until the worker reports the
    // code again.
    bench.chip.boot(&[], 64);
    bench.restart_motion();
    assert_eq!(bench.motion.as_ref().unwrap().wall.code, None);
    select(&bench.chip.mcu, false, false);
    run(&mut bench, 40 * physics::SPAN);
    assert_eq!(
        pin(&bench.chip.mcu),
        bench.motion.as_ref().unwrap().wall.code
    );
    assert!(pin(&bench.chip.mcu).is_some());
}

#[test]
fn robot_live_ledge_and_wall_match_the_analog_pins_in_both_phases() {
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    let grid: String = (0..40 * 40)
        .map(|n| if n < 40 { '#' } else { '.' })
        .collect();
    // South wall 10 mm from the shell, pit 5 mm behind the front pair.
    bench
        .attach_scene(
            (40, 40, 0.05),
            &grid,
            [1.0, 0.05 + 0.1765 + 0.010, 0.0],
            Some([1.15, 0.05, 1.15, 1.5]),
            &Default::default(),
        )
        .unwrap();
    for (tick, lit, want) in [
        (0, true, [300, 300, 2300, 2300]),
        (physics::SPAN, false, [300; 4]),
    ] {
        select(&bench.chip.mcu, !lit, false);
        bench
            .chip
            .mcu
            .periph_write(GPIOD_BSRR, 4, if lit { 1 << 15 } else { 1 << 31 });
        run(&mut bench, tick + 1);
        let row = bench.take_robot_live().unwrap();
        assert_eq!(row.ticks, tick);
        assert_eq!(row.cliff, 0b0011);
        assert_ne!(row.flags & latest_io::CLIFF_ADC, 0);
        assert_eq!(row.cliff_adc, want);
        let gpio = bench.chip.mcu.sys().p.gpio.borrow();
        let pins = [(2, 5), (0, 4), (2, 4), (0, 7)];
        assert_eq!(
            pins.map(|(p, n)| gpio.analog_pin_value(p, n)),
            want.map(Some)
        );
        assert_ne!(row.flags & latest_io::HAS_WALL, 0);
        assert_ne!(row.flags & latest_io::WALL_VALID, 0);
        assert_eq!(row.flags & latest_io::WALL_SELECTED != 0, lit);
        assert!(row.wall.abs_diff(2278) <= 1, "wall code {}", row.wall);
        assert_eq!(
            pin(&bench.chip.mcu),
            Some(if lit { row.wall as u16 } else { 0 })
        );
    }
}
