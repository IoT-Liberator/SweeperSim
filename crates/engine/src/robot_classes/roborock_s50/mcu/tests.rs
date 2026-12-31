// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::processor::ResetCause;
use crate::session::Removable;
use crate::tick::PER_MS;

fn bench() -> McuHalf {
    let mut bench = McuHalf::default();
    bench.chip.boot(&[], 64);
    bench
}

#[test]
fn warm_resets_preserve_only_this_boards_completed_flash_writes() {
    let opts = Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    // Synthetic image. STRH r1,[r0] is the only instruction we run.
    let mut image = vec![0xff; 0x8100];
    image[0..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
    image[4..8].copy_from_slice(&(FLASH + 9).to_le_bytes());
    image[8..10].copy_from_slice(&0x8001u16.to_le_bytes());
    image[0x7000] = 0x12;
    image[0x8000] = 0x34;
    let mut b = McuHalf::boot(&opts, &image, crate::description::s50().clone()).unwrap();
    let other = McuHalf::boot(&opts, &image, crate::description::s50().clone()).unwrap();
    let regs = 0x4002_2000;
    let m = &mut b.chip.mcu;
    let mut profile = m.sys().p.flash_profile();
    profile.options[4] = 0x807f; // protect 0x7000..0x7fff
    profile.synthetic_uid = [9, 8, 7];
    m.sys().p.restore_flash_profile(profile);
    for key in [0x4567_0123, 0xcdef_89ab] {
        m.periph_write(regs + 4, 4, key);
    }
    m.periph_write(regs + 16, 4, 1);
    m.rustcpu_set_reg(0, FLASH + 0x3e800);
    m.rustcpu_set_reg(1, 0x1234);
    let done = m.board_step(1);
    assert_eq!(done, 1);
    m.process_batch(done);
    m.step_batch(3_779);
    b.ticks += 3_780;
    for cause in [
        ResetCause::Software,
        ResetCause::Watchdog,
        ResetCause::WindowWatchdog,
    ] {
        b.system_reset(cause).unwrap();
        let m = &b.chip.mcu;
        assert_eq!(m.periph_read(regs + 16, 4), 128);
        assert_eq!(m.periph_read(regs + 32, 4), 0xffff_ff7f);
        assert_eq!(m.rustcpu_mem_read(0x1fff_f7e8, 4), 9u32.to_le_bytes());
        assert_eq!(m.rustcpu_mem_read(0x7000, 1), [0x12]);
        assert_eq!(m.rustcpu_mem_read(FLASH + 0x8000, 1), [0x34]);
        assert_eq!(
            m.rustcpu_mem_read(FLASH + 0x3e800, 2),
            0x1234u16.to_le_bytes()
        );
    }
    let fresh = McuHalf::boot(&opts, &image, crate::description::s50().clone()).unwrap();
    for m in [&other.chip.mcu, &fresh.chip.mcu] {
        assert_eq!(m.rustcpu_mem_read(FLASH + 0x3e800, 2), [0xff; 2]);
        assert_eq!(m.periph_read(regs + 32, 4), u32::MAX);
        assert_ne!(m.rustcpu_mem_read(0x1fff_f7e8, 4), 9u32.to_le_bytes());
    }
}

#[test]
fn backup_tests_software_and_watchdog_reset_relock_the_backed_calendar() {
    let opts = Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    // A synthetic vector table suffices. No image or instruction fetch.
    let vectors = [0x2001_0000u32.to_le_bytes(), (FLASH + 9).to_le_bytes()].concat();
    let mut b = McuHalf::boot(&opts, &vectors, crate::description::s50().clone()).unwrap();
    let csr = 0x4002_1024;
    for (cause, flag) in [
        (ResetCause::Software, 28),
        (ResetCause::Watchdog, 29),
        (ResetCause::WindowWatchdog, 30),
    ] {
        let m = &b.chip.mcu;
        m.periph_write(csr, 4, 1 << 24); // acknowledge previous flags
        m.periph_write(0x4002_101c, 4, 3 << 27);
        m.periph_write(0x420e_0020, 4, 1);
        m.periph_write(0x4000_6c0c, 2, 0x100 + flag);
        m.periph_write(0x4000_2800, 2, 2);
        m.step_batch(10_000_000);
        let div = m.periph_read(0x4000_2814, 2);
        b.ticks += 10_000_000;
        b.system_reset(cause).unwrap();
        let m = &b.chip.mcu;
        assert_eq!(m.periph_read(csr, 4) >> 26, 1 | (1 << (flag - 26)));
        assert_eq!(m.periph_read(0x4000_7000, 4) & (1 << 8), 0);
        m.periph_write(0x4000_6c0c, 2, 0xffff);
        assert_eq!(m.periph_read(0x4000_6c0c, 2), 0x100 + flag);
        assert_eq!(m.periph_read(0x4000_2814, 2), div);
        assert_eq!(m.periph_read(0x4000_2800, 2), 0);
        assert_eq!(m.rustcpu_regs()[17], 0);
    }
}

fn pin_events(bench: &McuHalf, channel: u64) -> Vec<[u64; 4]> {
    bench
        .events
        .iter()
        .copied()
        .filter(|e| e[1] == channel)
        .collect()
}

#[test]
fn panel_keys_trace_as_a_mask_of_the_pressed_keys() {
    let mut bench = bench();
    bench.ready = Some(1);
    crate::robot_classes::roborock_s50::wiring::switches::idle_keys(&mut bench.chip, &bench.pinout);
    bench.ticks = 10;
    bench.watch_pins();
    assert!(
        pin_events(&bench, 8).is_empty(),
        "idle keys are not pressed"
    );

    bench.ticks = 20;
    bench.press_key(0, 250);
    bench.watch_pins();
    bench.watch_pins(); // no change, no event
    bench.ticks = 21;
    bench.press_key(2, 250);
    bench.watch_pins();
    bench.ticks = 20 + 250 * PER_MS;
    let due = bench.world.switches.advance(bench.ticks);
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut bench.chip,
        &bench.pinout,
        due,
    );
    bench.watch_pins();
    bench.ticks += 2 * PER_MS;
    let due = bench.world.switches.advance(bench.ticks);
    crate::robot_classes::roborock_s50::wiring::switches::apply(
        &mut bench.chip,
        &bench.pinout,
        due,
    );
    bench.watch_pins();
    assert_eq!(
        pin_events(&bench, 8),
        [
            [20, 8, 1, 0],
            [21, 8, 5, 0],
            [20 + 250 * PER_MS, 8, 4, 0],
            [20 + 252 * PER_MS, 8, 0, 0]
        ]
    );
}

#[test]
fn keys_count_as_released_until_the_board_is_ready() {
    let mut bench = bench();
    // After a reset the pins read low until `idle_keys`: not a press.
    bench.watch_pins();
    assert!(pin_events(&bench, 8).is_empty());
}

#[test]
fn bumper_switches_trace_as_a_mask_with_left_in_bit_0() {
    let mut bench = bench();
    bench.watch_pins();
    assert!(pin_events(&bench, 9).is_empty());
    for (tick, pin, closed) in [(5, 10, true), (6, 8, true), (7, 10, false), (9, 8, false)] {
        bench.ticks = tick;
        bench.chip.mcu.gpio_set_input(3, pin, closed);
        bench.watch_pins();
    }
    assert_eq!(
        pin_events(&bench, 9),
        [[5, 9, 2, 0], [6, 9, 3, 0], [7, 9, 1, 0], [9, 9, 0, 0]]
    );
}

/// The body and the parts no chip holds are the bench's world, not fields of
/// its own.
#[test]
fn a_bench_hands_out_its_world() {
    let mut bench = bench();
    bench.drive(0.0, 0.0);
    bench.fit(Removable::DustBin, false);
    let world: &crate::world::World = &bench.world;
    assert!(
        !world.switches.fitted(Removable::DustBin) && world.is_moving() && world.charging.is_some()
    );
}

/// The S50 bench's batches, and with them its recordings, do not move for a
/// panel key's release or for the fan's tachometer: it sees both at the end of
/// its batch.
#[test]
fn a_key_release_and_a_tachometer_edge_move_no_batch() {
    const TIM4: u32 = 0x4000_0800;
    const TIM5: u32 = 0x4000_0c00;
    let opts = Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    let end = 8 * PER_MS;
    // The tick after every batch, with the fan running and keys pressed or not.
    let stops = |fan: bool, key: bool| {
        // Firmware that only loops: a batch needs a processor that runs.
        let mut image = vec![0; 16];
        image[0..4].copy_from_slice(&0x2001_0000u32.to_le_bytes());
        image[4..8].copy_from_slice(&(FLASH + 9).to_le_bytes());
        image[8..10].copy_from_slice(&0xe7feu16.to_le_bytes());
        let mut b = McuHalf::boot(&opts, &image, crate::description::s50().clone()).unwrap();
        b.drive(0.0, 0.0);
        if fan {
            // The fan and both brushes at 60 %, powered.
            let m = &mut b.chip.mcu;
            m.periph_write(
                0x4002_1018,
                4,
                m.periph_read(0x4002_1018, 4) | (1 << 2) | (1 << 4) | (1 << 6),
            );
            m.periph_write(0x4002_101c, 4, 0b1100);
            m.periph_write(0x4001_080c, 4, 1 << 11);
            m.periph_write(0x4001_180c, 4, 4);
            for timer in [TIM4, TIM5] {
                m.periph_write(timer + 0x2c, 4, 99);
                m.periph_write(timer + 0x20, 4, 0x110);
                m.periph_write(timer + 0x38, 4, 60);
                m.periph_write(timer + 0x3c, 4, 60);
                m.periph_write(timer, 4, 1);
            }
        }
        if key {
            b.press_key(0, 1);
        }
        let mut seen = Vec::new();
        while b.ticks < end {
            b.advance_batch(&opts, end).unwrap();
            seen.push(b.ticks);
        }
        assert_eq!(b.world.motors.fan_hz > 0, fan);
        seen
    };
    let quiet = stops(false, false);
    assert_eq!(stops(false, true), quiet, "a key's release");
    assert_eq!(stops(true, false), quiet, "the tachometer's edges");
}
