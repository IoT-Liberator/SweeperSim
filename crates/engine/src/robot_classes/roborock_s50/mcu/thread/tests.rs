// SPDX-License-Identifier: Apache-2.0
use super::*;

fn synthetic_board() -> (McuHalf, Options) {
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
    (McuHalf::boot(&opts, &program, crate::robot::s50().clone()).unwrap(), opts)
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
        ap.idle(400, high);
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
    ap.idle(400, false);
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
        ap.byte(12_048 + phase, 41);
        ap.idle(12_048 + phase, true);
        ap.byte(12_096 + phase, 42);
        ap.idle(12_096 + phase, false);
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
    ap.idle(24_048, true);
    ap.idle(24_096, false);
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
    ap.byte(24_048, 41);
    ap.byte(24_096, 42);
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

#[path = "../../../../../tests/common/echo.rs"]
mod echo;

/// The motion half runs with nothing on the other end of its serial link: what
/// it is sent comes back in its report.
#[test]
fn the_mcu_half_echoes_alone() {
    let image = std::env::temp_dir().join(format!("sweepersim-echo-{}.bin", std::process::id()));
    std::fs::write(&image, echo::echo()).unwrap();
    let wall = "#".repeat(80);
    let grid = wall.clone() + &format!("#{}#", ".".repeat(78)).repeat(58) + &wall;
    let scene = format!("lidar 80 60 0.05 2 1.5 0 {grid}");
    let mut half = McuThread::open(&image, &Default::default(), crate::robot::s50().clone(), &scene, false, None).unwrap();
    std::fs::remove_file(image).unwrap();
    let still = Table { driven: false, rpm: 0.0 };
    half.step(72_000, ApInputs::default(), still).unwrap();
    let mut sent = ApInputs::default();
    sent.byte(0, b'x');
    let report = half.step(720_000, sent.take(0), still).unwrap();
    assert!(report.events.iter().any(|&[_, channel, byte, _]| (channel, byte) == (2, b'x'.into())), "{:?}", report.events);
    assert_eq!(report.ticks, 792_000);
}
