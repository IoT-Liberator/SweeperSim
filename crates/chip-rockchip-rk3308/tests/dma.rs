// SPDX-License-Identifier: MIT OR Apache-2.0
//! The two PL330 DMA controllers, driven with the programs and register
//! accesses of `drivers/dma/pl330.c`.

use sweepersim_chip_rockchip_rk3308::Rk3308;
use sweepersim_cpu::GuestRam;

const DMAC0: u64 = 0xff2c_0000;
const UART1: u64 = 0xff0b_0000;
const RAM: u64 = 0x20_0000;
const CODE: usize = 0;
const FROM: usize = 0x1000;
const TO: usize = 0x2000;

struct Bench {
    chip: Rk3308,
    ram: Vec<u8>,
}

impl Bench {
    fn new() -> Self {
        Self {
            chip: Rk3308::new(),
            ram: vec![0; 0x4000],
        }
    }

    fn get(&mut self, at: u64) -> u32 {
        self.chip
            .read(at, 4)
            .unwrap_or_else(|| panic!("nothing at {at:#x}"))
    }

    fn set(&mut self, at: u64, value: u32) {
        assert!(self.chip.write(at, 4, value), "nothing at {at:#x}");
        self.run();
    }

    fn run(&mut self) {
        self.chip.transfer(&mut GuestRam::new(&mut self.ram, RAM));
    }

    /// `_execute_DBGINSN`.
    fn debug(&mut self, instruction: [u8; 6], channel: Option<u32>) {
        assert_eq!(self.get(DMAC0 + 0xd00) & 1, 0, "debug busy");
        let [a, b, c, d, e, f] = instruction;
        let mut first = u32::from(a) << 16 | u32::from(b) << 24;
        if let Some(channel) = channel {
            first |= 1 | channel << 8;
        }
        self.set(DMAC0 + 0xd08, first);
        self.set(DMAC0 + 0xd0c, u32::from_le_bytes([c, d, e, f]));
        self.set(DMAC0 + 0xd04, 0);
    }

    fn go(&mut self, channel: u8, program: &[u8]) {
        self.ram[CODE..CODE + program.len()].copy_from_slice(program);
        let [a, b, c, d] = (RAM as u32 + CODE as u32).to_le_bytes();
        self.debug([0xa2, channel, a, b, c, d], None);
    }
}

fn mov(register: u8, value: u32) -> Vec<u8> {
    [&[0xbc, register][..], &value.to_le_bytes()].concat()
}
const SAR: u8 = 0;
const CCR: u8 = 1;
const DAR: u8 = 2;

/// Source and destination of `beats` bytes a burst, incrementing as asked.
fn control(beats: u32, source_moves: bool, destination_moves: bool) -> u32 {
    let burst = (beats - 1) << 4 | (beats - 1) << 18;
    burst | u32::from(source_moves) | u32::from(destination_moves) << 14
}

#[test]
fn the_controller_describes_itself_as_the_driver_probes_it() {
    let mut b = Bench::new();
    for (dmac, id) in [(DMAC0, 0), (0xff2d_0000, 0)] {
        let bytes = |b: &mut Bench, at: u64| {
            (0..4).fold(id, |all, n| {
                all | (b.get(dmac + at + n * 4) & 0xff) << (8 * n)
            })
        };
        // The bus reads the identity at the end of the 16 KiB the tree gives.
        assert_eq!(bytes(&mut b, 0x3fe0), 0x0024_1330, "PrimeCell PL330 r1p1");
        assert_eq!(bytes(&mut b, 0x3ff0), 0xb105_f00d);
        let cr0 = b.get(dmac + 0xe00);
        assert_eq!(cr0 & 1, 1, "peripheral requests");
        assert_eq!((cr0 >> 4 & 7) + 1, 8, "channels");
        assert_eq!((cr0 >> 12 & 0x1f) + 1, 32, "requests");
        assert_eq!((cr0 >> 17 & 0x1f) + 1, 16, "events");
    }
}

#[test]
fn a_memory_copy_runs_to_its_event_and_interrupt() {
    let mut b = Bench::new();
    b.ram[FROM..FROM + 512]
        .iter_mut()
        .enumerate()
        .for_each(|(i, byte)| *byte = (i * 7) as u8);
    let mut program = mov(CCR, control(4, true, true) | 2 << 1 | 2 << 15);
    program.extend(mov(SAR, (RAM as usize + FROM) as u32));
    program.extend(mov(DAR, (RAM as usize + TO) as u32));
    // 32 bursts of four words: LP, LD, ST, LPEND, SEV 3, END.
    program.extend([0x20, 31, 0x04, 0x08, 0x38, 2, 0x34, 3 << 3, 0x00]);
    b.set(DMAC0 + 0x20, 1 << 3);
    b.go(5, &program);
    assert_eq!(b.ram[TO..TO + 512], b.ram[FROM..FROM + 512]);
    assert_eq!(b.get(DMAC0 + 0x100 + 5 * 8) & 0xf, 0, "stopped");
    assert_eq!(b.get(DMAC0 + 0x28), 1 << 3, "INTSTATUS");
    assert_eq!(b.get(DMAC0 + 0x24), 1 << 3, "ES");
    assert!(b.chip.irq(0));
    b.set(DMAC0 + 0x2c, 1 << 3);
    assert!(!b.chip.irq(0));
    assert_eq!(b.get(DMAC0 + 0x24), 0);
}

#[test]
fn a_transfer_to_and_from_a_uart_waits_for_its_requests() {
    let mut b = Bench::new();
    // UART1's requests are 6 (transmit) and 7 (receive).
    b.ram[FROM..FROM + 5].copy_from_slice(b"robot");
    let mut send = mov(CCR, control(1, true, false));
    send.extend(mov(SAR, (RAM as usize + FROM) as u32));
    send.extend(mov(DAR, UART1 as u32));
    // LP 5: WFPB, LD, STPB, FLUSHP, LPEND; SEV 0, END.
    send.extend([0x20, 4, 0x32, 6 << 3, 0x04, 0x2b, 6 << 3, 0x35, 6 << 3]);
    send.extend([0x38, 7, 0x34, 0, 0x00]);
    b.set(DMAC0 + 0x20, 0b11);
    b.go(0, &send);
    let sent: Vec<u8> = b.chip.uart_take(1).iter().map(|&(_, c)| c).collect();
    assert_eq!(sent, b"robot");

    let mut receive = mov(CCR, control(1, false, true));
    receive.extend(mov(SAR, UART1 as u32));
    receive.extend(mov(DAR, (RAM as usize + TO) as u32));
    // LP 8: WFPB, LDPB, ST, FLUSHP, LPEND; SEV 1, END.
    receive.extend([0x20, 7, 0x32, 7 << 3, 0x27, 7 << 3, 0x08, 0x35, 7 << 3]);
    receive.extend([0x38, 7, 0x34, 1 << 3, 0x00]);
    b.go(1, &receive);
    assert_eq!(b.get(DMAC0 + 0x108) & 0xf, 7, "waiting for the peripheral");
    b.chip.uart_receive(1, b"ok");
    b.run();
    assert_eq!(&b.ram[TO..TO + 3], b"ok\0");
    // The driver reads how far it got and kills the channel.
    assert_eq!(
        b.get(DMAC0 + 0x400 + 0x20 + 4),
        (RAM as usize + TO + 2) as u32
    );
    b.debug([0x01, 0, 0, 0, 0, 0], Some(1));
    assert_eq!(b.get(DMAC0 + 0x108) & 0xf, 0);
    b.chip.uart_receive(1, b"x");
    b.run();
    assert_eq!(b.chip.uart_waiting(1), 1, "nobody takes it any more");
}

#[test]
fn a_program_the_model_does_not_know_faults_its_channel() {
    let mut b = Bench::new();
    b.set(DMAC0 + 0x20, 1);
    b.go(2, &[0xff]);
    assert_eq!(b.get(DMAC0 + 0x110) & 0xf, 0xf, "faulting");
    assert_eq!(b.get(DMAC0 + 0x34), 1 << 2, "FSC");
    assert!(b.chip.irq(1), "the abort line");
    b.debug([0x01, 0, 0, 0, 0, 0], Some(2));
    assert_eq!(b.get(DMAC0 + 0x34), 0);
    assert!(!b.chip.irq(1));
}

#[test]
fn the_second_controllers_requests_are_its_own() {
    let mut b = Bench::new();
    // Its request 7 is an I2S, not the UART1 receiver of the first.
    let mut receive = mov(CCR, control(1, false, true));
    receive.extend(mov(SAR, UART1 as u32));
    receive.extend(mov(DAR, (RAM as usize + TO) as u32));
    receive.extend([0x32, 7 << 3, 0x27, 7 << 3, 0x00]);
    b.chip.uart_receive(1, b"x");
    b.ram[CODE..CODE + receive.len()].copy_from_slice(&receive);
    let [a, b0, c, d] = (RAM as u32).to_le_bytes();
    b.set(0xff2d_0d08, u32::from_le_bytes([0, 0, 0xa2, 0]));
    b.set(0xff2d_0d0c, u32::from_le_bytes([a, b0, c, d]));
    b.set(0xff2d_0d04, 0);
    assert_eq!(b.get(0xff2d_0100) & 0xf, 7, "waiting");
    assert_eq!(b.chip.uart_waiting(1), 1);
}

const SPI0: u64 = 0xff12_0000;

/// SPI0 by DMA as the driver does it, both directions on the first controller:
/// `bursts` bursts of `beats` words of `size` bytes, received into `TO` with one call to
/// `transfer` once both channels stand.
fn spi_exchange(b: &mut Bench, bursts: u8, beats: u32, size: u32) {
    let length = usize::from(bursts) * (beats * size) as usize;
    let burst =
        control(beats, false, false) | size.trailing_zeros() << 1 | size.trailing_zeros() << 15;
    let program = |from: u32, to: u32, request: u8, moves: u32| {
        let mut p = mov(CCR, burst | moves);
        p.extend(mov(SAR, from));
        p.extend(mov(DAR, to));
        let [wait, move_one, store] = if request == 0 {
            [0x32, 0x04, 0x2b]
        } else {
            [0x32, 0x27, 0x08]
        };
        p.extend([0x20, bursts - 1, wait, request << 3, move_one]);
        if move_one == 0x27 {
            p.push(request << 3);
        }
        p.push(store);
        if store == 0x2b {
            p.push(request << 3);
        }
        let length = p.len() as u8;
        // Back to the WFP, which follows the three moves and the loop count.
        let body = length - 20;
        p.extend([0x38, body, 0x00]);
        p
    };
    let ram = RAM as u32;
    let send = program(ram + FROM as u32, SPI0 as u32 + 0x400, 0, 1);
    let receive = program(SPI0 as u32 + 0x800, ram + TO as u32, 1, 1 << 14);
    for (n, byte) in b.ram[FROM..FROM + length].iter_mut().enumerate() {
        *byte = n as u8 ^ 0x5a;
    }
    b.ram[0x100..0x100 + receive.len()].copy_from_slice(&receive);
    // Frames of one or two bytes, a chip select and the block enabled; the
    // DMA requests stay off until both channels wait.
    b.set(SPI0, u32::from(size == 2) + 1);
    b.set(SPI0 + 0x0c, 1);
    b.set(SPI0 + 0x08, 1);
    b.go(0, &send);
    let [a, b1, c, d] = (ram + 0x100).to_le_bytes();
    b.debug([0xa2, 1, a, b1, c, d], None);
    assert!(b.chip.write(SPI0 + 0x3c, 4, 3));
    b.run();
}

/// What comes back is what went out: a device that answers what it is sent.
struct Echo;

impl sweepersim_chip_rockchip_rk3308::SpiDevice for Echo {
    fn select(&mut self, _selected: bool) {}
    fn transfer(&mut self, word: u16, _now: u64) -> u16 {
        word
    }
}

fn echoing() -> Bench {
    let mut b = Bench::new();
    b.chip.attach_spi(0, 0, Box::new(Echo));
    b
}

#[test]
fn spi_moves_sixteen_bit_words_by_dma() {
    let b = &mut echoing();
    spi_exchange(b, 40, 1, 2);
    for _ in 0..100 {
        b.run();
    }
    assert_eq!(b.ram[TO..TO + 80], b.ram[FROM..FROM + 80]);
}

#[test]
fn one_call_moves_until_nothing_moves() {
    let b = &mut echoing();
    spi_exchange(b, 255, 8, 1);
    assert_eq!(b.ram[TO..TO + 2040], b.ram[FROM..FROM + 2040]);
}

#[test]
fn loads_beyond_the_line_buffers_fault_the_channel() {
    let mut b = Bench::new();
    // Bursts of 16 beats of 8 bytes: eight fill the 1 KiB, a ninth does not fit.
    let mut program = mov(CCR, control(16, true, true) | 3 << 1 | 3 << 15);
    program.extend(mov(SAR, (RAM as usize + FROM) as u32));
    program.extend([0x20, 7, 0x04, 0x38, 1]);
    let full = program.len() as u32;
    program.extend([0x04, 0x00]);
    b.go(0, &program);
    assert_eq!(b.get(DMAC0 + 0x100) & 0xf, 0xf, "faulting");
    assert_eq!(b.get(DMAC0 + 0x104), RAM as u32 + full, "at the ninth load");
    assert_eq!(b.get(DMAC0 + 0x40), 1 << 12, "no room in the MFIFO");
}

#[test]
fn wfe_and_conditional_loop_ends_nobody_sends_fault() {
    for op in [0x33, 0x36, 0x37] {
        let mut b = Bench::new();
        b.go(0, &[0x20, 1, op, 0, 0x00]);
        assert_eq!(b.get(DMAC0 + 0x100) & 0xf, 0xf, "{op:#x}");
    }
}

#[test]
fn a_loop_back_past_address_zero_faults() {
    let mut b = Bench::new();
    // At address 0: LP 2, then LPEND five bytes back.
    b.ram[..4].copy_from_slice(&[0x20, 1, 0x38, 5]);
    assert!(b.chip.write(DMAC0 + 0xd08, 4, 0xa2 << 16));
    assert!(b.chip.write(DMAC0 + 0xd0c, 4, 0));
    assert!(b.chip.write(DMAC0 + 0xd04, 4, 0));
    b.chip.transfer(&mut GuestRam::new(&mut b.ram, 0));
    assert_eq!(b.get(DMAC0 + 0x100) & 0xf, 0xf);
}

#[test]
fn a_uart_asks_for_bursts_only_from_its_trigger_level() {
    let mut b = Bench::new();
    // FIFOs on, trigger at half of 64 bytes; interrupts for received data.
    b.set(UART1 + 8, 0x81);
    b.set(UART1 + 4, 0x01);
    let mut receive = mov(CCR, control(16, false, true));
    receive.extend(mov(SAR, UART1 as u32));
    receive.extend(mov(DAR, (RAM as usize + TO) as u32));
    receive.extend([0x20, 3, 0x32, 7 << 3, 0x27, 7 << 3, 0x0b, 0x38, 5, 0x00]);
    b.go(0, &receive);
    b.chip.uart_receive(1, &[b'a'; 32]);
    b.run();
    // One burst brings the level below the trigger; the rest is left for the
    // character timeout, on which the driver takes over.
    assert_eq!(b.chip.uart_waiting(1), 16);
    assert_eq!(b.get(UART1 + 8) & 0x0f, 0x0c);
}
