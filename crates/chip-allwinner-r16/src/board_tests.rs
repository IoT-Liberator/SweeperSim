// SPDX-License-Identifier: MIT OR Apache-2.0
//! Exercise the path from an ARM mailbox doorbell through the power rail to
//! actual TWI transfers, including IRQ acknowledge and end-of-interrupt.
use super::*;

const BOX: u32 = 0x01c1_7000;
const FRAME: usize = 0x53000;
const OFFSET: u32 = 0x13000;
const IAR: u32 = GIC_BASE + 0x100c;
const EOI: u32 = GIC_BASE + 0x1010;
const TWI1: u32 = TWI_BASE + TWI_STRIDE;
const CTL: u32 = TWI1 + 12;
const DATA: u32 = TWI1 + 8;

/// Two compasses on TWI1 behind DLDO3.
fn wire(io: &mut DeviceIo, trim: [[i8; 3]; 2], parts: [sweepersim_parts::qmc::Characteristics; 2]) {
    for (name, address, seed, trim, part) in [
        ("right", 0x2c, 4, trim[0], parts[0]),
        ("left", 0x2d, 5, trim[1], parts[1]),
    ] {
        io.wire(&testing::compass(name, 1, address, 3, seed, trim, part))
            .unwrap();
    }
}

fn board() -> (DeviceIo, Vec<u8>) {
    let mut io = DeviceIo::new();
    let mut low = vec![0; arisc::LOW_SIZE];
    io.write(GIC_BASE, 1);
    io.write(GIC_BASE + 0x1000, 1);
    io.write(GIC_BASE + 0x104, 0b111 << 6);
    io.write(GIC_BASE + 0x108, 1 << 17);
    io.write_arisc(0x01f0_1c00, 1, &mut low);
    assert_eq!(io.read(BOX + 0x188), OFFSET);
    io.write_arisc(BOX + 0x70, 0x10, &mut low);
    io.write_arisc(BOX + 0x18c, OFFSET, &mut low);
    io.write_arisc(BOX + 0x60, 0x11, &mut low);
    assert_eq!(io.read(IAR), 1023);
    (io, low)
}

fn send(io: &mut DeviceIo, low: &mut [u8], service: u8, params: &[u32]) {
    let frame = &mut low[FRAME..FRAME + 64];
    frame.fill(0);
    frame[..3].copy_from_slice(&[2, 1, service]);
    for (word, param) in frame[20..].chunks_exact_mut(4).zip(params) {
        word.copy_from_slice(&param.to_le_bytes());
    }
    io.write_arisc(BOX + 0x184, OFFSET, low);
    assert_eq!(io.read(IAR), 81);
    assert_eq!(io.read(BOX + 0x180), OFFSET);
    assert_eq!(low[FRAME], 5);
    assert_eq!(low[FRAME + 3], 0);
    io.write_arisc(BOX + 0x70, 1, low);
    io.write(EOI, 81);
    assert_eq!(io.read(IAR), 1023);
}

// Interrupt-driven master: mask IE, stage command, W1C IF, then unmask.
fn interrupt(io: &mut DeviceIo, status: u8) -> u8 {
    let id = io.read(IAR);
    assert_eq!(id, 39);
    let sample = io.twi_ack(IAR, id).unwrap();
    assert_eq!((sample.bus, sample.status), (1, status));
    assert_eq!(io.read(TWI1 + 16), u32::from(status));
    assert_ne!(io.read(CTL) & 8, 0);
    io.write(CTL, 0x40);
    sample.byte
}

fn next(io: &mut DeviceIo, command: u32) {
    io.write(CTL, 0x40 | command);
    io.write(CTL, 0x48 | (command & 4));
    if command != 0x10 {
        io.write(CTL, 0xc0);
    }
    io.write(EOI, 39);
}

fn start(io: &mut DeviceIo, address: u8, found: bool) {
    io.write(TWI1 + 24, 1);
    io.write(CTL, 0xe0);
    interrupt(io, 8);
    io.write(DATA, u32::from(address) << 1);
    next(io, 0);
    interrupt(io, if found { 0x18 } else { 0x20 });
}

fn byte(io: &mut DeviceIo, v: u8) {
    io.write(DATA, u32::from(v));
    next(io, 0);
    interrupt(io, 0x28);
}

fn stop(io: &mut DeviceIo) {
    next(io, 0x10);
    assert_eq!(io.read(IAR), 1023);
    assert_eq!(io.read(TWI1 + 16), 0xf8);
    assert_eq!(io.read(TWI1 + 32), 0x3a);
}

fn read<const N: usize>(io: &mut DeviceIo, address: u8, reg: u8) -> [u8; N] {
    start(io, address, true);
    byte(io, reg);
    next(io, 0x20);
    interrupt(io, 0x10);
    io.write(DATA, u32::from(address) << 1 | 1);
    next(io, 0);
    interrupt(io, 0x40);
    let bytes = std::array::from_fn(|i| {
        let last = i + 1 == N;
        next(io, if last { 0 } else { 4 });
        let value = interrupt(io, if last { 0x58 } else { 0x50 });
        assert_eq!(io.read(DATA), u32::from(value));
        value
    });
    stop(io);
    bytes
}

#[test]
fn arisc_powers_both_compasses_and_irq39_delivers_samples() {
    let (mut io, mut low) = board();
    wire(
        &mut io,
        [[0, 1, 0], [0, -3, 15]],
        [sweepersim_parts::qmc::FAMILY_ESTIMATE; 2],
    );
    assert_eq!(io.dldo3_mv(), 0);
    for address in [0x2c, 0x2d] {
        start(&mut io, address, false);
        stop(&mut io);
    }
    send(&mut io, &mut low, 0x81, &[0x10002, 0x2d, 0x1217, 26, 0x38]);
    assert_eq!(io.dldo3_mv(), 3300);
    for old in [0x0c, 0x0d] {
        for _ in 0..3 {
            start(&mut io, old, false);
            stop(&mut io);
        }
    }
    for address in [0x2c, 0x2d] {
        assert_eq!(read::<1>(&mut io, address, 0x0d), [0x32]);
        start(&mut io, address, true);
        byte(&mut io, 9);
        byte(&mut io, 0xdd);
        stop(&mut io);
    }
    let field = [[30., 0., -40.], [-30., 0., -40.]];
    io.set_time(120_000);
    for (circuit, field) in field.iter().enumerate() {
        io.set(CIRCUIT_POINTS + circuit as u32, field);
    }
    for (address, sign) in [(0x2c, 1), (0x2d, -1)] {
        assert_eq!(read::<1>(&mut io, address, 6), [1]);
        let xyz = read::<6>(&mut io, address, 0);
        let x = i16::from_le_bytes([xyz[0], xyz[1]]);
        assert!((x - sign * 750).abs() < 60);
        assert_eq!(read::<1>(&mut io, address, 6), [0]);
    }
    send(&mut io, &mut low, 0x81, &[0x10001, 0x2d, 0x12, 0x18]);
    assert_eq!(io.dldo3_mv(), 0);
    for address in [0x2c, 0x2d] {
        start(&mut io, address, false);
        stop(&mut io);
    }
}

#[test]
fn shared_rail_respects_each_compass_supply_requirement() {
    let (mut io, mut low) = board();
    let mut parts = [sweepersim_parts::qmc::FAMILY_ESTIMATE; 2];
    parts[1].min_mv = 2600;
    wire(&mut io, [[0; 3]; 2], parts);
    for (selector, mv, right, left) in [
        (16, 2300, false, false),
        (17, 2400, true, false),
        (19, 2600, true, true),
        (18, 2500, true, false),
    ] {
        send(
            &mut io,
            &mut low,
            0x81,
            &[0x10002, 0x2d, 0x1217, selector, 0x38],
        );
        assert_eq!(io.dldo3_mv(), mv);
        for (addr, powered) in [(0x2c, right), (0x2d, left)] {
            start(&mut io, addr, powered);
            stop(&mut io);
        }
    }
}

#[test]
fn dvfs_pll_and_voltage_read_back_together() {
    let (mut io, mut low) = board();
    assert_eq!(io.read(CCU_BASE + 0x50) >> 16 & 3, 2);
    send(&mut io, &mut low, 0x31, &[0, 1_200_000_000, 1360]);
    send(&mut io, &mut low, 0x30, &[1_200_000, 1]);
    let pll = io.read(CCU_BASE);
    assert_eq!(pll >> 31, 1);
    assert_eq!((pll >> 28) & 1, 1);
    let out = 24_000 * (1 + (pll >> 8 & 31)) * (1 + (pll >> 4 & 3))
        / (1 + (pll & 3))
        / (1 << (pll >> 16 & 3));
    assert_eq!(out, 1_200_000);
    send(&mut io, &mut low, 0x80, &[0x10001, 0x2d, 0x23]);
    assert_eq!(600 + u32::from(low[FRAME + 32]) * 20, 1360);
}

#[test]
fn a_part_answers_on_the_bus_it_is_wired_to() {
    let (mut io, mut low) = board();
    let compass = testing::compass(
        "other",
        0,
        0x2c,
        3,
        1,
        [0; 3],
        sweepersim_parts::qmc::FAMILY_ESTIMATE,
    );
    io.wire(&compass).unwrap();
    assert!(io.wire(&compass).is_err(), "one part per place");
    send(&mut io, &mut low, 0x81, &[0x10002, 0x2d, 0x1217, 26, 0x38]);
    start(&mut io, 0x2c, false);
    stop(&mut io);
    const TWI0: u32 = TWI_BASE;
    io.write(TWI0 + 12, 0xe0);
    assert_eq!(io.read(IAR), 38);
    assert_eq!(
        io.twi_ack(IAR, 38).map(|ack| (ack.bus, ack.status)),
        Some((0, 8))
    );
    io.write(TWI0 + 8, 0x2c << 1);
    io.write(TWI0 + 12, 0x40);
    io.write(TWI0 + 12, 0x48);
    assert_eq!(io.read(TWI0 + 16), 0x18);
}
