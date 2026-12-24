// SPDX-License-Identifier: MIT OR Apache-2.0
//! The interrupt controller seen by several CPUs, through its registers, as
//! Linux's `irq-gic.c` uses them.

use sweepersim_chip_allwinner_r16::Gic;

const SPURIOUS: u32 = 1023;
const ACK: u32 = 0x100c;
const END: u32 = 0x1010;
const SGIR: u32 = 0xf00;

/// Distributor on, every CPU interface on.
fn gic(cpus: usize) -> Gic {
    let mut gic = Gic::for_cpus(cpus);
    gic.write_by(0, 0, 1);
    for cpu in 0..cpus {
        gic.write_by(cpu, 0x1000, 1);
    }
    gic
}

#[test]
fn each_cpu_reads_its_own_target_byte_and_the_number_of_cpus() {
    let mut gic = gic(4);
    assert_eq!(gic.read_by(2, 0x800), 0x0404_0404);
    assert_eq!(gic.read_by(0, 0x004) >> 5 & 7, 3);
    assert_eq!(gic.read(0x800), 0x0101_0101);
}

#[test]
fn a_software_interrupt_reaches_its_targets_and_names_its_sender() {
    let mut gic = gic(4);
    gic.write_by(1, SGIR, 0b1100 << 16 | 3);
    assert_eq!(gic.best_for(0), SPURIOUS as usize);
    assert_eq!(gic.best_for(1), SPURIOUS as usize);
    for cpu in [2, 3] {
        assert_eq!(gic.read_by(cpu, ACK), 1 << 10 | 3);
        assert_eq!(gic.read_by(cpu, ACK), SPURIOUS);
        gic.write_by(cpu, END, 1 << 10 | 3);
    }
    // All but the sender, then only the sender.
    gic.write_by(2, SGIR, 1 << 24 | 1);
    assert_eq!(gic.best_for(2), SPURIOUS as usize);
    for cpu in [0, 1, 3] {
        assert_eq!(gic.read_by(cpu, ACK), 2 << 10 | 1);
        gic.write_by(cpu, END, 2 << 10 | 1);
    }
    gic.write_by(3, SGIR, 2 << 24 | 2);
    assert_eq!(gic.read_by(3, ACK), 3 << 10 | 2);
    assert_eq!(gic.best_for(0), SPURIOUS as usize);
}

#[test]
fn private_interrupts_are_enabled_and_raised_per_cpu() {
    let mut gic = gic(2);
    gic.write_by(1, 0x100, 1 << 27);
    gic.private_line(0, 27, true);
    gic.private_line(1, 27, true);
    assert_eq!(gic.best_for(0), SPURIOUS as usize);
    assert_eq!(gic.best_for(1), 27);
}

#[test]
fn a_shared_interrupt_goes_to_its_target_and_to_one_cpu_at_a_time() {
    let mut gic = gic(4);
    gic.write_by(0, 0x104, 1); // SPI 32
    gic.line(32, true);
    assert_eq!(gic.best_for(0), SPURIOUS as usize, "no target yet");
    gic.write_by(0, 0x820, 0b0110);
    assert_eq!(gic.read_by(3, 0x820), 0b0110);
    assert_eq!(gic.best_for(0), SPURIOUS as usize);
    assert_eq!(gic.read_by(2, ACK), 32);
    // The line still stands: no other CPU takes it while one serves it.
    gic.line(32, true);
    assert_eq!(gic.best_for(1), SPURIOUS as usize);
    gic.write_by(2, END, 32);
    assert_eq!(gic.best_for(1), 32);
}

/// Linux's `gic_set_affinity` stores one byte: the lines beside it keep
/// their CPU, the console's among them.
#[test]
fn a_byte_stored_is_one_interrupts_target_or_priority() {
    let mut gic = gic(2);
    gic.write_by(0, 0x834, 0x0101_0101); // SPIs 52..55
    gic.store_by(0, 0x833, 1, 0x02);
    assert_eq!(gic.read_by(0, 0x834), 0x0101_0101);
    assert_eq!(gic.read_by(0, 0x833) & 0xff, 0x02);
    gic.write_by(0, 0x434, 0x4040_4040);
    gic.store_by(0, 0x433, 1, 0x80);
    assert_eq!(gic.read_by(0, 0x434), 0x4040_4040);
    gic.write_by(1, 0x404, 0x4040_4040);
    gic.store_by(1, 0x403, 1, 0x80);
    assert_eq!(gic.read_by(1, 0x404), 0x4040_4040);
}

#[test]
fn priorities_read_back_as_written() {
    let mut gic = gic(2);
    gic.write_by(1, 0x418, 0x1020_3040);
    gic.write_by(1, 0x420, 0x5060_7080);
    gic.write_by(1, 0x49c, 0x90a0_b0c0);
    assert_eq!(gic.read_by(1, 0x418), 0x1020_3040);
    assert_eq!(gic.read_by(0, 0x418), 0, "private ones are per CPU");
    assert_eq!(gic.read_by(0, 0x420), 0x5060_7080);
    assert_eq!(gic.read_by(0, 0x49c), 0x90a0_b0c0);
}
