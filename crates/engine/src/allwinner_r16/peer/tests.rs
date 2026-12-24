// SPDX-License-Identifier: Apache-2.0
use super::*;

fn synthetic_board() -> (Bench, Options) {
    let opts = Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
        end: 0,
        imu: false,
        trace: false,
        trace_duty: false,
        live: true,
    };
    // A hand-assembled Thumb loop that samples GPIOA_IDR into r1.
    let mut program = 0x2001_0000u32.to_le_bytes().to_vec();
    program.extend_from_slice(&(crate::FLASH + 9).to_le_bytes());
    for op in [0x4801u16, 0x6801, 0xe7fd, 0xbf00] { // ldr r0, =IDR; ldr r1, [r0]; b -6; nop
        program.extend_from_slice(&op.to_le_bytes());
    }
    program.extend_from_slice(&0x4001_0808u32.to_le_bytes());
    (Bench::boot(&opts, &program, crate::robot::s50().clone()).unwrap(), opts)
}

#[test]
fn pg13_same_tick_pulse_latches_exti_and_held_level_survives_reset() {
    let (mut bench, opts) = synthetic_board();
    const EXTI: u32 = 0x4001_0400;
    const LINE: u32 = 1 << 12;
    bench.chip.mcu.periph_write(EXTI, 4, LINE);
    bench.chip.mcu.periph_write(EXTI + 12, 4, LINE); // falling only
    let mut ap = ApInputs::default();
    for high in [true, false, true] {
        ap.push(Event::mcu_idle(400, high), 0);
    }
    assert!(ap.has_edges());
    assert_eq!(ap.uart, 0);
    ap.take(400).advance(&mut bench, &opts, 0).unwrap();
    assert_eq!(bench.ticks, 0);
    assert!(bench.chip.mcu.gpio_read_input(0, 12));
    assert_ne!(bench.chip.mcu.periph_read(EXTI + 20, 4) & LINE, 0);
    bench.system_reset(&opts, crate::processor::ResetCause::Software).unwrap();
    assert!(bench.chip.mcu.gpio_read_input(0, 12));
    assert_eq!(bench.chip.mcu.periph_read(EXTI + 20, 4) & LINE, 0);
    ap.push(Event::mcu_idle(400, false), 0);
    ap.take(400).advance(&mut bench, &opts, 0).unwrap();
    assert!(!bench.chip.mcu.gpio_read_input(0, 12));
}

#[test]
fn pg13_preserves_timer_offsets_and_uart_order_in_both_transport_phases() {
    for phase in [0, 12_000, 30] {
        let (mut bench, opts) = synthetic_board();
        let mut ap = ApInputs::default();
        // The first timer read adds 48 AP ticks. A second one separates
        // the two writes, much less time than a serial character.
        ap.push(Event::uart_tx(12_048, 2, 41), phase);
        ap.push(Event::mcu_idle(12_048, true), phase);
        ap.push(Event::uart_tx(12_096, 2, 42), phase);
        ap.push(Event::mcu_idle(12_096, false), phase);
        ap.push(Event::uart_tx(12_096, 1, 43), phase);
        assert_eq!(ap.uart, 2);
        ap.take(12_000 + phase).advance(&mut bench, &opts, 1200).unwrap();
        assert!(ap.is_empty());
        assert_eq!(bench.events, [[144, 3, 41, 0], [144 + crate::CHAR_TICKS, 3, 42, 0]]);
        assert!(!bench.chip.mcu.gpio_read_input(0, 12));
    }
}

#[test]
fn pg13_at_the_parallel_boundary_preserves_the_interior_high_interval() {
    let (mut bench, opts) = synthetic_board();
    let mut ap = ApInputs::default();
    ap.push(Event::mcu_idle(12_048, true), 12_000);
    ap.push(Event::mcu_idle(12_096, false), 12_000);
    ap.take(24_000).advance(&mut bench, &opts, 288).unwrap();
    // Just before the boundary the CPU saw high. At it, the input
    // is low, before the MCU executes another instruction.
    assert_ne!(bench.chip.mcu.rustcpu_regs()[1] & (1 << 12), 0);
    assert!(!bench.chip.mcu.gpio_read_input(0, 12));
    assert_eq!(bench.ticks, 288);
}

#[test]
fn pg13_uart_only_keeps_existing_interval_start_and_backlog_deadline() {
    let (mut bench, opts) = synthetic_board();
    bench.enqueue(36, [40]);
    let mut ap = ApInputs::default();
    ap.push(Event::uart_tx(12_048, 2, 41), 12_000);
    ap.push(Event::uart_tx(12_096, 2, 42), 12_000);
    assert!(!ap.has_edges());
    ap.take(24_000).advance(&mut bench, &opts, 1440).unwrap();
    assert_eq!(bench.events, [[36, 3, 40, 0], [661, 3, 41, 0], [1286, 3, 42, 0]]);
}

#[test]
fn scene_accepts_optional_finite_edge_only() {
    let line = "lidar 2 1 0.5 0.25 0.25 0 .#";
    let scene = Scene::parse(line).unwrap();
    assert_eq!((scene.width, scene.height), (2, 1));
    assert_eq!(scene.grid, ".#");
    assert_eq!(scene.edge, None);
    assert_eq!(
        Scene::parse(&format!("{line} 0 1 2 3")).unwrap().edge,
        Some([0.0, 1.0, 2.0, 3.0])
    );
    for suffix in [" 0", " 0 1 2 NaN", " 0 1 2 3 extra"] {
        assert!(Scene::parse(&format!("{line}{suffix}")).is_none());
    }
    assert!(Scene::parse("step 123").is_none());
}
