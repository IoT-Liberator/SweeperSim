// SPDX-License-Identifier: Apache-2.0
//! The station's infrared and contacts as the bench shows them.
use super::*;

#[test]
fn robot_live_dock_masks_follow_visibility_and_clear_on_detach() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    let mut sample = |x: f64, yaw: f64, attached: bool| {
        let spec = if attached {
            crate::dock::fixture([1., 1.5, 0.])
        } else {
            Default::default()
        };
        b.attach_scene(
            (120, 60, 0.05),
            &".".repeat(7200),
            [1. + x, 1.5, yaw],
            None,
            &spec,
        )
        .unwrap();
        let end = b.ticks + physics::SPAN;
        run(&mut b, end);
        let row = b.take_robot_live().unwrap();
        assert_eq!(row.size, 184);
        assert_eq!(row.abi, 1);
        assert!(b.take_robot_live().is_none());
        row.flags & 0x0fff_1000
    };
    use std::f64::consts::PI;
    assert_eq!(sample(0.60, PI, true), 0x0231_1000);
    assert_eq!(sample(0.60, 0., true), 0x0030_1000);
    assert_eq!(sample(4., PI, true), latest_io::HAS_DOCK_IR);
    assert_eq!(sample(0.60, PI, false), 0);
}

#[test]
fn robot_live_dock_contact_pilot_and_current_are_independent() {
    let mut b = McuHalf::default();
    b.chip.boot(&[], 64);
    let grid = ".".repeat(3600);
    let pose = [1.232, 1.5, std::f64::consts::PI];
    let station = crate::dock::fixture([1., 1.5, 0.]);
    b.attach_scene((60, 60, 0.05), &grid, pose, None, &station)
        .unwrap();
    let sample = |b: &mut McuHalf, ms: u64| {
        run(b, ms * PER_MS);
        let row = b.take_robot_live().unwrap();
        let battery = &b.world.charging.as_ref().unwrap().battery;
        let fields = row.flags & 0x3000_e000;
        let ir = row.flags & 0x0fff_1000;
        eprintln!(
            "t={ms} ms dock={fields:08x} ir={ir:08x} A={:.6} SOC={:.10}",
            battery.cell_a, battery.soc
        );
        (fields, ir, battery.cell_a, battery.soc)
    };
    let pilot = sample(&mut b, 100);
    assert_eq!((pilot.0, pilot.1), (0x0000_e000, 0x0231_1000));
    let rated = sample(&mut b, 200);
    assert_eq!((rated.0, rated.1), (0x1000_6000, pilot.1));
    assert!(rated.2 < 0.); // detector high but supply gate off

    // Bare MCU only. Program the model's charger DACs through I2C1,
    // then close the S50 supply gate through GPIOE. Do not patch the
    // contact, charger state, sampled current or generated live flags.
    let mcu = &b.chip.mcu;
    for (reg, bit) in [(0x4002_1018, 6), (0x4002_101c, 21)] {
        mcu.periph_write(reg, 4, mcu.periph_read(reg, 4) | (1 << bit));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 8));
    assert_eq!(mcu.periph_read(0x4000_5414, 4), 1);
    mcu.periph_write(0x4000_5410, 4, 0x6a << 1);
    assert_eq!(mcu.periph_read(0x4000_5414, 4), 2);
    mcu.periph_read(0x4000_5418, 4);
    for byte in [10]
        .into_iter()
        .chain(1472_u16.to_le_bytes())
        .chain(16480_u16.to_le_bytes())
    {
        mcu.periph_write(0x4000_5410, 4, u32::from(byte));
    }
    mcu.periph_write(0x4000_5400, 4, 1 | (1 << 9));
    let crh = mcu.periph_read(0x4001_1804, 4);
    mcu.periph_write(0x4001_1804, 4, (crh & !(15 << 16)) | (2 << 16));
    mcu.periph_write(0x4001_1810, 4, 1 << 12);
    assert!(mcu.gpio_read_output(4, 12));
    let charging = sample(&mut b, 250);
    assert_eq!((charging.0, charging.1), (0x3000_6000, pilot.1));
    assert!(charging.2 > 0. && charging.3 > rated.3);

    // Move the scene away while the same MCU and charger remain on.
    b.attach_scene(
        (60, 60, 0.05),
        &grid,
        [1.6, pose[1], pose[2]],
        None,
        &station,
    )
    .unwrap();
    let separated = sample(&mut b, 300);
    assert_eq!((separated.0, separated.1), (0x0000_2000, pilot.1));
    assert!(separated.2 < 0. && separated.3 < charging.3);
    b.attach_scene((60, 60, 0.05), &grid, pose, None, &Default::default())
        .unwrap();
    let absent = sample(&mut b, 350);
    assert_eq!((absent.0, absent.1), (0, 0));
}

#[test]
fn observing_dock_ir_does_not_change_the_pin_timeline() {
    let trial = |observe: bool| {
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
        let mut pins = Vec::new();
        let end = 320 * PER_MS;
        while b.ticks < end {
            b.advance_motion(true);
            if observe {
                if let Some(row) = b.take_robot_live() {
                    assert_eq!(row.flags & 0x0fff_1000, 0x0231_1000);
                }
            }
            let levels =
                [(2, 6), (4, 0), (1, 5), (4, 3)].map(|(p, n)| b.chip.mcu.gpio_read_input(p, n));
            let adc = [2, 5, 6].map(|n| b.chip.mcu.sys().p.gpio.borrow().analog_pin_value(0, n));
            pins.push((b.ticks, levels, adc));
            b.ticks = b.deadline(end);
        }
        pins
    };
    let observed = trial(true);
    assert!(observed
        .iter()
        .any(|(_, pins, _)| *pins == [false, false, true, true]));
    assert!(observed
        .iter()
        .any(|(_, pins, _)| *pins == [true, false, false, true]));
    assert_eq!(observed, trial(false));
}
