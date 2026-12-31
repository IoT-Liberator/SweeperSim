// SPDX-License-Identifier: Apache-2.0
use crate::{McuHalf, Options, CHAR_TICKS, USART2};

const USART1: u32 = 0x4001_3800;

fn setup() -> (McuHalf, Options) {
    let mut bench = McuHalf::default();
    let m = &mut bench.chip.mcu;
    m.init();
    m.periph_write(0x4002_1018, 4, 1 << 14);
    m.periph_write(0x4002_101c, 4, 1 << 17);
    for port in [USART1, USART2] {
        m.periph_write(port + 12, 4, 0x2004);
    }
    let opts = Options {
        external: true,
        image: Default::default(),
        ram_kib: 64,
    };
    (bench, opts)
}

#[test]
fn command_silence_and_separate_receive_deadlines() {
    let (mut b, opts) = setup();
    let tick = 72_000;
    assert_eq!(b.deadline(tick), tick);
    b.ticks = tick;
    b.inject(&opts).unwrap();
    assert_eq!(b.rx_count, 0);
    assert!(b.events.is_empty());
    for port in [USART1, USART2] {
        assert_eq!(b.chip.mcu.uart_rx_pending(port), 0);
    }
    assert!(b
        .service
        .enqueue(&b.chip, b.pinout.service_console, tick, vec![1])
        .is_err());
    b.chip.mcu.periph_write(USART1 + 8, 4, 78);
    b.service
        .enqueue(&b.chip, b.pinout.service_console, tick, vec![11])
        .unwrap();
    b.service
        .enqueue(&b.chip, b.pinout.service_console, tick, vec![22])
        .unwrap();
    b.enqueue(tick, [33, 44]);
    b.inject(&opts).unwrap();
    assert_eq!(b.chip.mcu.periph_read(USART2 + 4, 4), 33);
    assert_eq!(b.deadline(u64::MAX), tick + CHAR_TICKS);
    b.ticks += CHAR_TICKS;
    b.inject(&opts).unwrap();
    assert_eq!(b.chip.mcu.periph_read(USART2 + 4, 4), 44);
    assert_eq!(b.chip.mcu.uart_rx_pending(USART1), 0);
    for (elapsed, byte) in [(780, 11), (1560, 22)] {
        assert_eq!(b.deadline(u64::MAX), tick + elapsed);
        b.ticks = tick + elapsed;
        b.inject(&opts).unwrap();
        assert_eq!(b.chip.mcu.periph_read(USART1 + 4, 4), byte);
    }
    assert_eq!(b.rx_count, 2);
    assert_eq!(b.events, [[tick, 3, 33, 0], [tick + CHAR_TICKS, 3, 44, 0]]);
}

#[test]
fn command_divisor_and_disabled_receivers_do_not_replay_stale_bytes() {
    let (mut b, opts) = setup();
    b.chip.mcu.periph_write(0x4002_1004, 4, 4 << 11); // APB2 prescaler /2
    b.chip.mcu.periph_write(USART1 + 8, 4, 625);
    b.service
        .enqueue(&b.chip, b.pinout.service_console, 0, vec![1])
        .unwrap();
    assert_eq!(b.service.deadline(), Some(12_500));
    b.enqueue(12_500, [2]);
    b.ticks = 12_500;
    for port in [USART1, USART2] {
        b.chip.mcu.periph_write(port + 12, 4, 0);
    }
    b.inject(&opts).unwrap();
    assert_eq!((b.service.inactive, b.rx_inactive), (1, 1));
    for port in [USART1, USART2] {
        b.chip.mcu.periph_write(port + 12, 4, 0x2004);
        assert_eq!(b.chip.mcu.uart_rx_pending(port), 0);
    }
    assert_eq!(b.service.deadline(), None);
    assert_eq!(b.next_rx, None);
}

#[test]
fn stopped_usarts_cannot_replay_bytes_from_the_sleep_interval() {
    let (mut b, opts) = setup();
    b.chip.mcu.periph_write(USART1 + 8, 4, 78);
    // Keep one byte already received, then send through STOP and wake.
    b.service
        .enqueue(&b.chip, b.pinout.service_console, 0, vec![1, 2, 3])
        .unwrap();
    b.enqueue(CHAR_TICKS, [4, 5, 6]);
    for (i, (sleeping, deep)) in [(false, true), (true, true), (true, false)]
        .into_iter()
        .enumerate()
    {
        b.chip
            .mcu
            .periph_write(0xe000_ed10, 4, if deep { 4 } else { 0 });
        b.chip.mcu.sys().cpu_sleeping.set(sleeping);
        // The service and AP cables have different baud rates.
        let until = (i as u64 + 1) * 780;
        while b.ticks < until {
            b.ticks = b.deadline(until);
            b.inject(&opts).unwrap();
        }
    }
    assert_eq!((b.service.inactive, b.rx_inactive), (1, 1));
    assert_eq!(b.rx_count, 3);
    assert_eq!((b.next_rx, b.service.deadline()), (None, None));
    for (port, first, last) in [(USART1, 1, 3), (USART2, 4, 6)] {
        assert_eq!(b.chip.mcu.uart_rx_pending(port), 2);
        assert_eq!(b.chip.mcu.periph_read(port + 4, 4), first);
        assert_eq!(b.chip.mcu.periph_read(port + 4, 4), last);
    }
}

#[test]
fn both_receive_buffers_hold_sixteen_then_overrun_without_host_retries() {
    let (mut b, opts) = setup();
    b.chip.mcu.periph_write(USART1 + 8, 4, 78);
    b.service
        .enqueue(&b.chip, b.pinout.service_console, 0, (0..17).collect())
        .unwrap();
    b.enqueue(0, 0..17);
    while b.next_rx.is_some() || b.service.deadline().is_some() {
        b.ticks = b.deadline(u64::MAX);
        b.inject(&opts).unwrap();
    }
    assert_eq!(b.rx_count, 17);
    for port in [USART1, USART2] {
        assert_eq!(b.chip.mcu.uart_rx_pending(port), 16);
        assert_eq!(b.chip.mcu.periph_peek(port).unwrap() & 0x28, 0x28);
        assert_eq!(b.chip.mcu.periph_read(port + 4, 4), 0);
        assert_eq!(b.chip.mcu.periph_read(port, 4) & 8, 8);
        for byte in 1..16 {
            assert_eq!(b.chip.mcu.periph_read(port + 4, 4), byte);
        }
        assert_eq!(b.chip.mcu.periph_peek(port).unwrap() & 0x28, 0);
        assert_eq!(b.chip.mcu.uart_rx_pending(port), 0);
    }
}
