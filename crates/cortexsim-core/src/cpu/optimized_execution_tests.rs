// SPDX-License-Identifier: MIT
//! Compare optimized Thumb execution with its reference path from the same
//! initial state. The snapshots cover registers, status flags, faults,
//! scratch RAM and invalid memory addresses.

use super::{
    mem::{FlatMemory, Memory},
    Cpu,
};

fn xorshift(s: &mut u32) -> u32 {
    let mut x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    x
}

struct Snap {
    regs: [u32; 16],
    xpsr: u32,
    fault: Option<(u32, u16, u16, u8)>,
    ram_hash: u64,
    bad: Option<u32>,
}

fn snap_of(cpu: &Cpu, mem: &FlatMemory) -> Snap {
    let mut h: u64 = 0xcbf29ce484222325;
    for a in (0x20003000..0x20003100).step_by(4) {
        h ^= mem.read32(a) as u64;
        h = h.wrapping_mul(0x100000001b3);
    }
    Snap {
        regs: cpu.regs.r,
        xpsr: cpu.regs.xpsr,
        fault: cpu.fault.as_ref().map(|f| (f.pc, f.op1, f.op2, f.len)),
        ram_hash: h,
        bad: mem.bad.get(),
    }
}

fn snap_eq(a: &Snap, b: &Snap) -> bool {
    a.regs == b.regs
        && a.xpsr == b.xpsr
        && a.fault == b.fault
        && a.ram_hash == b.ram_hash
        && a.bad == b.bad
}

/// Compare the first two halfwords with optimizations enabled and disabled.
/// Two self-branches follow them at 0x20002004 and 0x20002006, then twelve
/// halfwords for literal loads. Register-relative loads use the seeded
/// scratch range starting at 0x20003000.
fn run_pair_both(
    sys: &crate::system::WasmSystem,
    op1: u16,
    op2: u16,
    regs: &[(usize, u32)],
    flags: u32,
    seed: u32,
) -> (Snap, Snap) {
    let mut out = Vec::new();
    for fused in [true, false] {
        super::thumb::fusion_off(!fused);
        super::thumb::hoist_off(!fused);
        super::thumb::bulk_off(!fused);
        let mut cpu = Cpu::new(0x20008000, 0x20002001);
        cpu.dsp = false;
        cpu.deliver_irqs = false;
        let mut mem = crate::test_util::flat_memory(0x1000, 0x10000);
        let mut code = vec![op1, op2, 0xE7FE, 0xE7FE];
        let mut s = seed;
        for _ in 0..12 {
            code.push((xorshift(&mut s) & 0xFFFF) as u16);
        }
        for (i, w) in code.iter().enumerate() {
            mem.write16(0x20002000 + (i as u32) * 2, *w);
        }
        for r in 0..8 {
            cpu.regs.r[r] = xorshift(&mut s);
        }
        for r in 8..13 {
            cpu.regs.r[r] = 0xAA000000 + (r as u32);
        }
        cpu.regs.r[14] = 0xDEADBEEF;
        for &(r, v) in regs {
            cpu.regs.r[r] = v;
        }
        cpu.regs.xpsr = (cpu.regs.xpsr & !0xF0000000) | (flags & 0xF0000000);
        s = seed ^ 0x9E3779B9;
        for a in (0x20003000..0x20003100).step_by(2) {
            mem.write16(a, (xorshift(&mut s) & 0xFFFF) as u16);
        }
        cpu.run(sys, &mut mem, 8);
        out.push(snap_of(&cpu, &mem));
    }
    super::thumb::fusion_off(false);
    super::thumb::hoist_off(false);
    super::thumb::bulk_off(false);
    (out.remove(0), out.remove(0))
}

fn check_pair(
    sys: &crate::system::WasmSystem,
    op1: u16,
    op2: u16,
    regs: &[(usize, u32)],
    flags: u32,
    seed: u32,
    what: &str,
) {
    let (a, b) = run_pair_both(sys, op1, op2, regs, flags, seed);
    assert!(
        snap_eq(&a, &b),
        "optimized and reference execution diverge for {}: op1={:04x} op2={:04x}",
        what,
        op1,
        op2
    );
}

// Instruction encoders and seeded operands.

fn op_str(rn: usize, rt: usize, imm5: u32) -> u16 {
    0x6000 | (((imm5 & 31) as u16) << 6) | (((rn & 7) as u16) << 3) | ((rt & 7) as u16)
}

fn op_ldri(rn: usize, rt: usize, imm5: u32) -> u16 {
    0x6800 | (((imm5 & 31) as u16) << 6) | (((rn & 7) as u16) << 3) | ((rt & 7) as u16)
}

fn op_mov(rd: usize, imm: u32) -> u16 {
    0x2000 | (((rd & 7) as u16) << 8) | ((imm & 0xFF) as u16)
}

fn op_lsl(rd: usize, rs: usize, imm5: u32) -> u16 {
    (((imm5 & 31) as u16) << 6) | (((rs & 7) as u16) << 3) | ((rd & 7) as u16)
}

fn op_lit(rt: usize, imm8: u32) -> u16 {
    0x4800 | (((rt & 7) as u16) << 8) | ((imm8 & 0xFF) as u16)
}

fn op_cmp(rn: usize, imm: u32) -> u16 {
    0x2800 | (((rn & 7) as u16) << 8) | ((imm & 0xFF) as u16)
}

fn op_subsi(rd: usize, rn: usize, im3: u32) -> u16 {
    0x1E00 | (((im3 & 7) as u16) << 6) | (((rn & 7) as u16) << 3) | ((rd & 7) as u16)
}

fn op_b(off: i32) -> u16 {
    0xE000 | ((off as u16) & 0x7FF)
}

fn op_cbz(rn: usize, cbnz: bool) -> u16 {
    // nz = 0 -> fallthrough parks in the b-self landing; rn selects taken.
    0xB100 | ((rn & 7) as u16) | if cbnz { 0x800 } else { 0 }
}

fn op_bcc(cc: u32, off: i32) -> u16 {
    if cc == 0xE {
        0xDE00 | ((off as u16) & 0xFF)
    } else if cc == 0xF {
        0xDF00 | ((off as u16) & 0xFF)
    } else {
        0xD000 | (((cc & 15) as u16) << 8) | ((off as u16) & 0xFF)
    }
}

fn op_himov(rd: usize, rs: usize) -> u16 {
    0x4600 | (((rs & 15) as u16) << 3) | ((rd & 7) as u16) | ((((rd >> 3) & 1) as u16) << 7)
}

fn op_hiadd(rd: usize, rs: usize) -> u16 {
    0x4400 | (((rs & 15) as u16) << 3) | ((rd & 7) as u16) | ((((rd >> 3) & 1) as u16) << 7)
}

fn op_bx(rs: usize, blx: bool) -> u16 {
    0x4700 | (((rs & 15) as u16) << 3) | if blx { 0x80 } else { 0 }
}

fn op_push(list9: u32) -> u16 {
    0xB400 | ((list9 & 0x1FF) as u16)
}

fn op_pop(list8: u32) -> u16 {
    0xBC00 | ((list8 & 0xFF) as u16)
}

fn op_adds(rd: usize, imm: u32) -> u16 {
    0x3000 | (((rd & 7) as u16) << 8) | ((imm & 0xFF) as u16)
}

fn op_ext(rd: usize, rs: usize, extop: u32) -> u16 {
    0xB200 | (((extop & 3) as u16) << 6) | (((rs & 7) as u16) << 3) | ((rd & 7) as u16)
}

fn op_cmpr(rd: usize, rs: usize) -> u16 {
    0x4000 | (10u16 << 6) | (((rs & 7) as u16) << 3) | ((rd & 7) as u16)
}

fn op_ldrb(rn: usize, rt: usize, imm5: u32) -> u16 {
    0x7800 | (((imm5 & 31) as u16) << 6) | (((rn & 7) as u16) << 3) | ((rt & 7) as u16)
}

fn op_strsp(rt: usize, imm8: u32) -> u16 {
    0x9000 | (((rt & 7) as u16) << 8) | ((imm8 & 0xFF) as u16)
}

fn op_ldrsp(rt: usize, imm8: u32) -> u16 {
    0x9800 | (((rt & 7) as u16) << 8) | ((imm8 & 0xFF) as u16)
}

fn scratch(rn: usize) -> (usize, u32) {
    (rn, 0x20003000 + (rn as u32) * 16)
}

// Fused pairs beginning with register operations.

/// Fused (SUBreg, CMP-reg): full rd/rs/rn cube x CMP rs2/rd2 subset x flags.
#[test]
fn fused_sub_register_cmp_register_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd in 0..8 {
        for rs in 0..8 {
            for rn in 0..8 {
                for rs2 in 0..4 {
                    for rd2 in 0..4 {
                        for &flags in &[0x00000000u32, 0xF0000000, 0x20000000, 0x60000000] {
                            let op1 =
                                0x1A00 | ((rn as u16) << 6) | ((rs as u16) << 3) | (rd as u16);
                            // CMP-reg: ALU arm, sop == 10
                            let op2 = 0x4000 | (10u16 << 6) | ((rs2 as u16) << 3) | (rd2 as u16);
                            check_pair(sys, op1, op2, &[], flags, 0x2000 + n, "sub-cmp");
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n > 30000);
}

#[test]
fn fused_subs_immediate_cmp_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd in 0..8 {
        for rn in 0..8 {
            for &im3 in &[0u32, 7] {
                for rn2 in 0..8 {
                    for &imm in &[0u32, 255] {
                        for &flags in &[0u32, 0xF0000000] {
                            check_pair(
                                sys,
                                op_subsi(rd, rn, im3),
                                op_cmp(rn2, imm),
                                &[],
                                flags,
                                0x6200 + (n & 0xFFFF),
                                "subsi-cmp",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

/// Fused (CMP-imm, Bcc): rn x imm x cc (ALL 16, incl. E/F with DF00/DE00
/// trap shapes to prove the exclusion) x taken/untaken x flags.
#[test]
fn fused_cmp_immediate_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    let mut taken = 0;
    let mut untaken = 0;
    for rn in 0..8 {
        for &imm in &[0u32, 1, 127, 255, 0x80, 0x7F, 0xFE, 0x01] {
            for cc in 0..16 {
                for taken_case in [false, true] {
                    for &flags in &[
                        0x00000000u32,
                        0xF0000000,
                        0x20000000,
                        0x40000000,
                        0x80000000,
                        0x60000000,
                        0xA0000000,
                        0xC0000000,
                    ] {
                        let op1 = 0x2800 | ((rn as u16) << 8) | (imm as u16);
                        // Bcc offset: reach the b-self landing (taken) or sail past (untaken via flags)
                        let off: i32 = if taken_case { -4 } else { 100 };
                        let o2 = if cc == 0xE {
                            0xDE00 | ((off as u16) & 0xFF)
                        } else if cc == 0xF {
                            0xDF00 | ((off as u16) & 0xFF)
                        } else {
                            0xD000 | ((cc as u16) << 8) | ((off as u16) & 0xFF)
                        };
                        let (a, b) = run_pair_both(sys, op1, o2, &[], flags, 0x3000 + n);
                        assert!(
                            snap_eq(&a, &b),
                            "optimized and reference execution diverge for cmp-bcc: {:04x} {:04x}",
                            op1,
                            o2
                        );
                        // Untaken parks in the b-self landing at +4; anything
                        // else means the branch was taken (forward pads or
                        // backward RAM zeros — both deterministic).
                        if (a.regs[15] & !1) == 0x20002004 {
                            untaken += 1;
                        } else {
                            taken += 1;
                        }
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(
        taken > 100 && untaken > 100,
        "must exercise both directions (taken={}, untaken={})",
        taken,
        untaken
    );
    assert!(n > 15000);
}

#[test]
fn fused_cmp_register_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for rs in 0..8 {
        for rd in 0..8 {
            for cc in 0..16 {
                for taken_case in [false, true] {
                    for &flags in &[0u32, 0xF0000000] {
                        let off: i32 = if taken_case { -4 } else { 100 };
                        let (a, b) = run_pair_both(
                            sys,
                            op_cmpr(rd, rs),
                            op_bcc(cc, off),
                            &[],
                            flags,
                            0x7000 + n,
                        );
                        assert!(
                            snap_eq(&a, &b),
                            "optimized and reference execution diverge for cmpr-bcc cc={}",
                            cc
                        );
                        if (a.regs[15] & !1) == 0x20002004 {
                            untaken += 1;
                        } else {
                            taken += 1;
                        }
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(taken > 100 && untaken > 100);
    assert!(n == 4096);
}

/// Fused (LSL-imm, Bcc): rd x rs x imm5 (incl. 0/31 edges) x cc subset x
/// taken/untaken x flags.
#[test]
fn fused_lsl_immediate_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd in 0..8 {
        for rs in 0..8 {
            for &imm5 in &[0u32, 1, 2, 15, 16, 30, 31, 5] {
                for cc in [0u32, 1, 4, 14] {
                    for taken_case in [false, true] {
                        for &flags in &[0x00000000u32, 0xF0000000, 0x20000000, 0x80000000] {
                            let op1 = ((imm5 as u16) << 6) | ((rs as u16) << 3) | (rd as u16);
                            let off: i32 = if taken_case { -4 } else { 100 };
                            let o2 = 0xD000 | ((cc as u16) << 8) | ((off as u16) & 0xFF);
                            check_pair(sys, op1, o2, &[], flags, 0x4000 + n, "lsl-bcc");
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n > 15000);
}

#[test]
fn fused_lsl_immediate_mov_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd in 0..8 {
        for rs in 0..8 {
            for &i5 in &[0u32, 1, 31] {
                for &flags in &[0u32, 0x20000000] {
                    for rd2 in 0..8 {
                        for &imm in &[0u32, 1, 127, 255] {
                            check_pair(
                                sys,
                                op_lsl(rd, rs, i5),
                                op_mov(rd2, imm),
                                &[],
                                flags,
                                0x5E00 + (n & 0xFFFF),
                                "lsl-mov",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 12288);
}

#[test]
fn fused_lsl_immediate_lsl_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rd in 0..8 {
        for rs in 0..8 {
            for &i5 in &[0u32, 31] {
                for &flags in &[0u32, 0x20000000] {
                    for rd2 in 0..8 {
                        for rs2 in 0..8 {
                            for &j5 in &[0u32, 31] {
                                check_pair(
                                    sys,
                                    op_lsl(rd, rs, i5),
                                    op_lsl(rd2, rs2, j5),
                                    &[],
                                    flags,
                                    0x5F00 + (n & 0xFFFFFF),
                                    "lsl-lsl",
                                );
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(n == 32768);
}

#[test]
fn fused_mov_immediate_b_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd1 in 0..8 {
        for &imm in &[0u32, 1, 127, 255, 128] {
            for &off in &[-4i32, 100] {
                for &flags in &[0u32, 0xF0000000] {
                    check_pair(
                        sys,
                        op_mov(rd1, imm),
                        op_b(off),
                        &[],
                        flags,
                        0x5900 + n,
                        "mov-b",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 160);
}

#[test]
fn fused_mov_immediate_ldr_literal_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd1 in 0..8 {
        for &imm in &[0u32, 1, 127, 255] {
            for rt2 in 0..8 {
                for &imm8 in &[0u32, 1, 2, 3] {
                    for &flags in &[0u32, 0x20000000] {
                        check_pair(
                            sys,
                            op_mov(rd1, imm),
                            op_lit(rt2, imm8),
                            &[],
                            flags,
                            0x5A00 + n,
                            "mov-lit",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 2048);
}

#[test]
fn fused_mov_immediate_mov_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd1 in 0..8 {
        for &imm in &[0u32, 1, 127, 255] {
            for rd2 in 0..8 {
                for &imm2 in &[0u32, 1, 127, 255] {
                    for &flags in &[0u32, 0xF0000000, 0x20000000] {
                        check_pair(
                            sys,
                            op_mov(rd1, imm),
                            op_mov(rd2, imm2),
                            &[],
                            flags,
                            0x5B00 + (n & 0xFFFF),
                            "mov-mov",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 3072);
}

#[test]
fn fused_mov_immediate_str_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd1 in 0..8 {
        for &imm in &[0u32, 1, 127, 255] {
            for rn2 in 0..8 {
                for rt2 in 0..8 {
                    for &j5 in &[0u32, 31] {
                        check_pair(
                            sys,
                            op_mov(rd1, imm),
                            op_str(rn2, rt2, j5),
                            &[scratch(rn2)],
                            0,
                            0x5C00 + (n & 0xFFFF),
                            "mov-str",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_mov_immediate_ldr_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd1 in 0..8 {
        for &imm in &[0u32, 1, 127, 255] {
            for rn2 in 0..8 {
                for rt2 in 0..8 {
                    for &j5 in &[0u32, 31] {
                        check_pair(
                            sys,
                            op_mov(rd1, imm),
                            op_ldri(rn2, rt2, j5),
                            &[scratch(rn2)],
                            0,
                            0x5D00 + (n & 0xFFFF),
                            "mov-ldri",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_mov_high_register_mov_high_register_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    // Full 0-15 cubes: rd == 15 firsts must NOT fuse (branch), and the
    // differential proves the guard by executing both modes identically.
    for rd1 in 0..16 {
        for rs1 in 0..16 {
            for rd2 in 0..16 {
                for rs2 in 0..16 {
                    check_pair(
                        sys,
                        op_himov(rd1, rs1),
                        op_himov(rd2, rs2),
                        &[],
                        0,
                        0x7100 + (n & 0xFFFFFF),
                        "himov-himov",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 65536);
}

#[test]
fn fused_mov_high_register_adds_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rd1 in 0..16 {
        for rs1 in 0..16 {
            for rd2 in 0..8 {
                for &imm in &[0u32, 1, 127, 255] {
                    for &flags in &[0u32, 0xF0000000] {
                        check_pair(
                            sys,
                            op_himov(rd1, rs1),
                            op_adds(rd2, imm),
                            &[],
                            flags,
                            0x7300 + (n & 0xFFFFFF),
                            "himov-adds",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 16384);
}

#[test]
fn fused_adds_immediate_cbz_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rd in 0..8 {
        for &imm in &[0u32, 1, 127, 255] {
            for rn2 in 0..8 {
                for cbnz in [false, true] {
                    for &rv in &[0u32, 5] {
                        check_pair(
                            sys,
                            op_adds(rd, imm),
                            op_cbz(rn2, cbnz),
                            &[(rn2, rv)],
                            0,
                            0x7800 + n,
                            "adds-cbz",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 1024);
}

#[test]
fn fused_add_high_register_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for rd1 in 0..16 {
        for rs1 in 0..16 {
            for cc in 0..16 {
                for taken_case in [false, true] {
                    let off: i32 = if taken_case { -4 } else { 100 };
                    let (a, b) = run_pair_both(
                        sys,
                        op_hiadd(rd1, rs1),
                        op_bcc(cc, off),
                        &[],
                        0,
                        0x7A00 + (n & 0xFFFFFF),
                    );
                    assert!(
                        snap_eq(&a, &b),
                        "optimized and reference execution diverge for hiadd-bcc cc={}",
                        cc
                    );
                    if (a.regs[15] & !1) == 0x20002004 {
                        untaken += 1;
                    } else {
                        taken += 1;
                    }
                    n += 1;
                }
            }
        }
    }
    assert!(taken > 100 && untaken > 100);
    assert!(n == 8192);
}

#[test]
fn fused_extend_register_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for rs in 0..8 {
        for rd in 0..8 {
            for extop in 0..4 {
                for cc in 0..16 {
                    for taken_case in [false, true] {
                        let off: i32 = if taken_case { -4 } else { 100 };
                        let (a, b) = run_pair_both(
                            sys,
                            op_ext(rd, rs, extop),
                            op_bcc(cc, off),
                            &[],
                            0,
                            0x7B00 + (n & 0xFFFFFF),
                        );
                        assert!(
                            snap_eq(&a, &b),
                            "optimized and reference execution diverge for ext-bcc cc={}",
                            cc
                        );
                        if (a.regs[15] & !1) == 0x20002004 {
                            untaken += 1;
                        } else {
                            taken += 1;
                        }
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(taken > 100 && untaken > 100);
    assert!(n == 8192);
}

// Fused pairs beginning with memory accesses.

/// Fused (LDRlit, LDR-imm): rt1 x imm8 x rn2 x rt2 x imm5, overlapping
/// registers included (rt1 == rn2 / rt2), literals + RAM seeded.
#[test]
fn fused_ldr_literal_ldr_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 1, 2, 3] {
            for rn2 in 0..8 {
                for rt2 in 0..8 {
                    for &imm5 in &[0u32, 31] {
                        // scratch base for rn2 (4-aligned), distinct per rn2
                        let base = 0x20003000 + (rn2 as u32) * 16;
                        let op1 = 0x4800 | ((rt1 as u16) << 8) | (imm8 as u16);
                        let op2 =
                            0x6800 | ((imm5 as u16) << 6) | ((rn2 as u16) << 3) | (rt2 as u16);
                        check_pair(sys, op1, op2, &[(rn2, base)], 0, 0x1000 + n, "ldr-ldr");
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n > 2000);
}

#[test]
fn fused_ldr_literal_ldr_literal_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 1, 2, 3] {
            for rt2 in 0..8 {
                for &imm8b in &[0u32, 1, 2, 3] {
                    check_pair(
                        sys,
                        op_lit(rt1, imm8),
                        op_lit(rt2, imm8b),
                        &[],
                        0,
                        0x6000 + n,
                        "lit-lit",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 1024);
}

#[test]
fn fused_ldr_literal_str_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 1, 2, 3] {
            for rn2 in 0..8 {
                for rt2 in 0..8 {
                    for &j5 in &[0u32, 31] {
                        check_pair(
                            sys,
                            op_lit(rt1, imm8),
                            op_str(rn2, rt2, j5),
                            &[scratch(rn2)],
                            0,
                            0x6100 + (n & 0xFFFF),
                            "lit-str",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_ldr_literal_cbz_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 1, 2, 3] {
            for rn2 in 0..8 {
                for cbnz in [false, true] {
                    for &rv in &[0u32, 5] {
                        check_pair(
                            sys,
                            op_lit(rt1, imm8),
                            op_cbz(rn2, cbnz),
                            &[(rn2, rv)],
                            0,
                            0x7700 + n,
                            "lit-cbz",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 1024);
}

#[test]
fn fused_ldr_immediate_lsl_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rd2 in 0..8 {
                    for rs2 in 0..8 {
                        for &j5 in &[0u32, 31] {
                            for &flags in &[0u32, 0x20000000] {
                                check_pair(
                                    sys,
                                    op_ldri(rn1, rt1, i5),
                                    op_lsl(rd2, rs2, j5),
                                    &[scratch(rn1)],
                                    flags,
                                    0x5400 + (n & 0xFFFF),
                                    "ldri-lsl",
                                );
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(n == 32768);
}

#[test]
fn fused_ldr_immediate_ldr_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rn2 in 0..8 {
                    for rt2 in 0..8 {
                        for &j5 in &[0u32, 31] {
                            check_pair(
                                sys,
                                op_ldri(rn1, rt1, i5),
                                op_ldri(rn2, rt2, j5),
                                &[scratch(rn1), scratch(rn2)],
                                0,
                                0x5500 + (n & 0xFFFF),
                                "ldri-ldri",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 16384);
}

#[test]
fn fused_ldr_immediate_cbz_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rn2 in 0..8 {
                    for cbnz in [false, true] {
                        // Use zero and nonzero operands to exercise branch and fallthrough.
                        for &rv in &[0u32, 5] {
                            let mut regs = vec![scratch(rn1)];
                            regs.push((rn2, rv));
                            check_pair(
                                sys,
                                op_ldri(rn1, rt1, i5),
                                op_cbz(rn2, cbnz),
                                &regs,
                                0,
                                0x5600 + n,
                                "ldri-cbz",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_ldr_immediate_cmp_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rn in 0..8 {
                    for &imm in &[0u32, 255] {
                        for &flags in &[0u32, 0xF0000000] {
                            check_pair(
                                sys,
                                op_ldri(rn1, rt1, i5),
                                op_cmp(rn, imm),
                                &[scratch(rn1)],
                                flags,
                                0x5700 + (n & 0xFFFF),
                                "ldri-cmp",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_ldr_immediate_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for cc in 0..16 {
                    for taken_case in [false, true] {
                        for &flags in &[0u32, 0xF0000000] {
                            let off: i32 = if taken_case { -4 } else { 100 };
                            let (a, b) = run_pair_both(
                                sys,
                                op_ldri(rn1, rt1, i5),
                                op_bcc(cc, off),
                                &[scratch(rn1)],
                                flags,
                                0x5800 + n,
                            );
                            assert!(
                                snap_eq(&a, &b),
                                "optimized and reference execution diverge for ldri-bcc cc={}",
                                cc
                            );
                            if (a.regs[15] & !1) == 0x20002004 {
                                untaken += 1;
                            } else {
                                taken += 1;
                            }
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(taken > 100 && untaken > 100);
    assert!(n == 8192);
}

#[test]
fn fused_ldr_immediate_bx_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rs2 in 0..16 {
                    for blx in [false, true] {
                        // Skip rt1 == rs2: the load clobbers the branch target with a
                        // scratch-RAM word, so post-branch wandering can't converge
                        // under fixed steps (same harness rationale as above). The
                        // overlap ordering itself is sequential-verbatim by
                        // construction (load completes before the BX reads Rs).
                        if rt1 == rs2 {
                            continue;
                        }
                        // BX targets park in the b-self landing (spins convergently);
                        // random-reg targets would wander pattern with different fused/
                        // step budgets in the sequential test harness.
                        // EXC_RETURN + even-target shapes get explicit rows below.
                        check_pair(
                            sys,
                            op_ldri(rn1, rt1, i5),
                            op_bx(rs2, blx),
                            &[scratch(rn1), (rs2, 0x20002005)],
                            0,
                            0x7600 + (n & 0xFFFFFF),
                            "ldri-bx",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 3840);
    // EXC_RETURN reshapes + even-target faults retire exactly (count 0,
    // pc2 fault record) on both paths.
    for &lr in &[0xFFFFFFF9u32, 0xFFFFFFFDu32] {
        check_pair(
            sys,
            op_ldri(0, 1, 0),
            op_bx(14, false),
            &[scratch(0), (14, lr)],
            0,
            0x76E0,
            "ldri-bx-exc",
        );
    }
    check_pair(
        sys,
        op_ldri(0, 1, 0),
        op_bx(2, false),
        &[scratch(0), (2, 0x20002000)],
        0,
        0x76E1,
        "ldri-bx-even",
    );
}

#[test]
fn fused_ldr_immediate_str_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rn2 in 0..8 {
                    for rt2 in 0..8 {
                        for &j5 in &[0u32, 31] {
                            check_pair(
                                sys,
                                op_ldri(rn1, rt1, i5),
                                op_str(rn2, rt2, j5),
                                &[scratch(rn1), scratch(rn2)],
                                0,
                                0x8000 + (n & 0xFFFF),
                                "ldri-str",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 16384);
}

#[test]
fn fused_ldrb_immediate_mov_high_register_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rd2 in 0..16 {
                    for rs2 in [0, 1, 2, 3, 4, 5, 6, 7, 15] {
                        check_pair(
                            sys,
                            op_ldrb(rn1, rt1, i5),
                            op_himov(rd2, rs2),
                            &[scratch(rn1)],
                            0,
                            0x7900 + (n & 0xFFFFFF),
                            "ldrb-himov",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 18432);
}

#[test]
fn fused_str_immediate_ldr_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rn2 in 0..8 {
                    for rt2 in 0..8 {
                        for &j5 in &[0u32, 31] {
                            check_pair(
                                sys,
                                op_str(rn1, rt1, i5),
                                op_ldri(rn2, rt2, j5),
                                &[scratch(rn1), scratch(rn2)],
                                0,
                                0x5000 + n,
                                "str-ldri",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 16384);
}

#[test]
fn fused_str_immediate_mov_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rd2 in 0..8 {
                    for &imm in &[0u32, 1, 127, 255] {
                        for &flags in &[0u32, 0xF0000000] {
                            check_pair(
                                sys,
                                op_str(rn1, rt1, i5),
                                op_mov(rd2, imm),
                                &[scratch(rn1)],
                                flags,
                                0x5100 + n,
                                "str-mov",
                            );
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(n == 8192);
}

#[test]
fn fused_str_immediate_b_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for &off in &[-4i32, 100] {
                    check_pair(
                        sys,
                        op_str(rn1, rt1, i5),
                        op_b(off),
                        &[scratch(rn1)],
                        0,
                        0x5200 + n,
                        "str-b",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 256);
}

#[test]
fn fused_str_immediate_ldr_literal_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rt2 in 0..8 {
                    for &imm8 in &[0u32, 1, 2, 3] {
                        check_pair(
                            sys,
                            op_str(rn1, rt1, i5),
                            op_lit(rt2, imm8),
                            &[scratch(rn1)],
                            0,
                            0x5300 + n,
                            "str-lit",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 4096);
}

#[test]
fn fused_str_immediate_mov_high_register_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for rn1 in 0..8 {
        for rt1 in 0..8 {
            for &i5 in &[0u32, 31] {
                for rd2 in 0..16 {
                    for rs2 in [0, 1, 2, 3, 4, 5, 6, 7, 15] {
                        check_pair(
                            sys,
                            op_str(rn1, rt1, i5),
                            op_himov(rd2, rs2),
                            &[scratch(rn1)],
                            0,
                            0x7200 + (n & 0xFFFFFF),
                            "str-himov",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 18432);
}

#[test]
fn fused_str_sp_relative_ldr_sp_relative_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 1, 63, 255] {
            for rt2 in 0..8 {
                for &imm8b in &[0u32, 1, 63, 255] {
                    check_pair(
                        sys,
                        op_strsp(rt1, imm8),
                        op_ldrsp(rt2, imm8b),
                        &[],
                        0,
                        0x8300 + n,
                        "strsp-ldrsp",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 1024);
}

#[test]
fn fused_push_ldr_literal_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for &list in &[0u32, 0x008, 0x038, 0x0F0, 0x0FF] {
        for &lr in &[0u32, 0x100] {
            for rt2 in 0..8 {
                for &imm8 in &[0u32, 1, 2, 3] {
                    check_pair(
                        sys,
                        op_push(list | lr),
                        op_lit(rt2, imm8),
                        &[],
                        0,
                        0x7400 + n,
                        "push-lit",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 320);
}

#[test]
fn fused_push_mov_high_register_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &list in &[0u32, 0x008, 0x038, 0x0F0, 0x0FF] {
        for &lr in &[0u32, 0x100] {
            for rd2 in 0..16 {
                for rs2 in [0, 1, 2, 3, 4, 5, 6, 7, 15] {
                    check_pair(
                        sys,
                        op_push(list | lr),
                        op_himov(rd2, rs2),
                        &[],
                        0,
                        0x8100 + (n & 0xFFFF),
                        "push-himov",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 1440);
}

#[test]
fn fused_push_ldr_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &list in &[0u32, 0x008, 0x038, 0x0F0, 0x0FF] {
        for &lr in &[0u32, 0x100] {
            for rn2 in 0..8 {
                for rt2 in 0..8 {
                    for &j5 in &[0u32, 31] {
                        check_pair(
                            sys,
                            op_push(list | lr),
                            op_ldri(rn2, rt2, j5),
                            &[scratch(rn2)],
                            0,
                            0x8200 + (n & 0xFFFF),
                            "push-ldri",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 1280);
}

#[test]
fn fused_pop_without_pc_lsl_immediate_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for &list in &[0u32, 0x08, 0x38, 0xF0, 0xFF] {
        for rd2 in 0..8 {
            for rs2 in 0..8 {
                for &j5 in &[0u32, 31] {
                    for &flags in &[0u32, 0x20000000] {
                        check_pair(
                            sys,
                            op_pop(list),
                            op_lsl(rd2, rs2, j5),
                            &[],
                            flags,
                            0x7500 + n,
                            "pop-lsl",
                        );
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(n == 1280);
}

// Conditional execution gates instruction fusion.

/// Inside an IT block, candidate pairs execute one instruction at a time
/// so conditional flag suppression is preserved.
#[test]
fn fusible_pairs_in_an_it_block_execute_sequentially() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    // ITE MI (0xBF0C): cmp then bne, first suppressed when N==0.
    // v2 pairs exercise the same it_n == 0 gate in every new first-arm.
    for flags in [0x00000000u32, 0x80000000] {
        for op_pair in [
            (0x42A3u16, 0xD101u16),
            (0x6019u16, 0x6821u16),
            (0x2001u16, 0xE7FEu16),
            (0x4802u16, 0x4903u16),
            (0x4283u16, 0xD101u16),
            (0xB214u16, 0xD101u16),
            (0xB508u16, 0x4903u16),
            (0xBD08u16, 0x0000u16),
            (0x4621u16, 0x4628u16),
            (0xB508u16, 0x6811u16),
            (0x9001u16, 0x9802u16),
        ] {
            let mut out = Vec::new();
            for fused in [true, false] {
                super::thumb::fusion_off(!fused);
                super::thumb::hoist_off(!fused);
                super::thumb::bulk_off(!fused);
                let mut cpu = Cpu::new(0x20008000, 0x20002001);
                cpu.dsp = false;
                cpu.deliver_irqs = false;
                let mut mem = crate::test_util::flat_memory(0x1000, 0x10000);
                // IT(0xBF0C) at 0x20002000, pair at 0x20002002, landing pads.
                let code = [0xBF0Cu16, op_pair.0, op_pair.1, 0xE7FE, 0xE7FE, 0xE7FE];
                for (i, w) in code.iter().enumerate() {
                    mem.write16(0x20002000 + (i as u32) * 2, *w);
                }
                cpu.regs.r[0] = 0;
                cpu.regs.r[1] = 0xAB;
                cpu.regs.r[3] = 0x20003000;
                cpu.regs.r[4] = 0x20003010;
                cpu.regs.r[8] = 0x20003020;
                cpu.regs.r[9] = 7;
                cpu.regs.xpsr = (cpu.regs.xpsr & !0xF0000000) | (flags & 0xF0000000);
                cpu.regs.r[15] = 0x20002001;
                cpu.run(sys, &mut mem, 8);
                out.push(snap_of(&cpu, &mem));
            }
            super::thumb::fusion_off(false);
            super::thumb::hoist_off(false);
            super::thumb::bulk_off(false);
            assert!(
                snap_eq(&out[0], &out[1]),
                "IT fallback diverges at flags {:08x}",
                flags
            );
        }
    }
}

// Fused triples with a conditional branch.
// Taken branches land in a branch-to-self pad. The untaken path falls
// through to a different pad, so the final PC distinguishes the paths.

fn op_cbz_nz(rn: usize, cbnz: bool, imm5: u32, hi: u32) -> u16 {
    0xB100
        | ((rn & 7) as u16)
        | if cbnz { 0x800 } else { 0 }
        | (((imm5 & 31) as u16) << 3)
        | (((hi & 1) as u16) << 9)
}

/// Compare three halfwords with fusion enabled and disabled. The stack
/// pointer starts inside the hashed RAM range. The caller supplies the
/// registers tested by CBZ or CBNZ and checks the branch destinations.
fn run_triple_both(
    sys: &crate::system::WasmSystem,
    op1: u16,
    op2: u16,
    op3: u16,
    regs: &[(usize, u32)],
    flags: u32,
    seed: u32,
) -> (Snap, Snap) {
    let mut out = Vec::new();
    for fused in [true, false] {
        super::thumb::fusion_off(!fused);
        let mut cpu = Cpu::new(0x20008000, 0x20002001);
        cpu.dsp = false;
        cpu.deliver_irqs = false;
        let mut mem = crate::test_util::flat_memory(0x1000, 0x10000);
        let mut code = vec![op1, op2, op3, 0xE7FE, 0xE7FE];
        let mut s = seed;
        for _ in 0..10 {
            code.push((xorshift(&mut s) & 0xFFFF) as u16);
        }
        for (i, w) in code.iter().enumerate() {
            mem.write16(0x20002000 + (i as u32) * 2, *w);
        }
        for r in 0..8 {
            cpu.regs.r[r] = xorshift(&mut s);
        }
        for r in 8..13 {
            cpu.regs.r[r] = 0xAA000000 + (r as u32);
        }
        cpu.regs.r[13] = 0x200030C0;
        cpu.regs.r[14] = 0xDEADBEEF;
        for &(r, v) in regs {
            cpu.regs.r[r] = v;
        }
        cpu.regs.xpsr = (cpu.regs.xpsr & !0xF0000000) | (flags & 0xF0000000);
        s = seed ^ 0x9E3779B9;
        for a in (0x20003000..0x20003100).step_by(2) {
            mem.write16(a, (xorshift(&mut s) & 0xFFFF) as u16);
        }
        cpu.run(sys, &mut mem, 8);
        out.push(snap_of(&cpu, &mem));
    }
    super::thumb::fusion_off(false);
    (out.remove(0), out.remove(0))
}

#[test]
fn fused_push_ldr_literal_cbz_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for &list in &[0x08u32, 0x38, 0x108, 0x1FF] {
        for rt2 in 0..8 {
            for &imm8 in &[0u32, 3] {
                for rn3 in 0..8 {
                    for cbnz in [false, true] {
                        for &rv in &[0u32, 5] {
                            let (a, b) = run_triple_both(
                                sys,
                                op_push(list),
                                op_lit(rt2, imm8),
                                op_cbz_nz(rn3, cbnz, 0, 0),
                                &[(rn3, rv)],
                                0,
                                0xD000 + n,
                            );
                            assert!(
                                snap_eq(&a, &b),
                                "triple diverges: list={:03x} rt2={} rn3={}",
                                list,
                                rt2,
                                rn3
                            );
                            if (a.regs[15] & !1) == 0x20002008 {
                                taken += 1;
                            } else {
                                untaken += 1;
                            }
                            n += 1;
                        }
                    }
                }
            }
        }
    }
    assert!(
        taken > 10 && untaken > 10,
        "must exercise both CBZ directions"
    );
    assert!(n == 2048);
}

#[test]
fn fused_ldr_literal_cbz_ldr_literal_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for rt1 in 0..8 {
        for &imm8 in &[0u32, 3] {
            for rn2 in 0..8 {
                for cbnz in [false, true] {
                    for &rv in &[0u32, 5] {
                        for rt3 in 0..8 {
                            for &imm8b in &[0u32, 3] {
                                // nz=2 puts the taken landing one pad past fallthrough.
                                let (a, b) = run_triple_both(
                                    sys,
                                    op_lit(rt1, imm8),
                                    op_cbz_nz(rn2, cbnz, 1, 0),
                                    op_lit(rt3, imm8b),
                                    &[(rn2, rv)],
                                    0,
                                    0xD100 + (n & 0xFFFF),
                                );
                                assert!(
                                    snap_eq(&a, &b),
                                    "triple diverges: rt1={} rn2={} rt3={}",
                                    rt1,
                                    rn2,
                                    rt3
                                );
                                if (a.regs[15] & !1) == 0x20002008 {
                                    taken += 1;
                                } else {
                                    untaken += 1;
                                }
                                n += 1;
                            }
                        }
                    }
                }
            }
        }
    }
    assert!(
        taken > 100 && untaken > 100,
        "must exercise both CBZ directions"
    );
    assert!(n == 8192);
}

fn op_subsr(rd: usize, rs: usize, rn: usize) -> u16 {
    0x1A00 | (((rn & 7) as u16) << 6) | (((rs & 7) as u16) << 3) | ((rd & 7) as u16)
}

fn op_subs8(rd: usize, imm8: u32) -> u16 {
    0x3800 | (((rd & 7) as u16) << 8) | ((imm8 & 0xFF) as u16)
}

fn op_subsalu(rd: usize, rs: usize) -> u16 {
    0x4000 | (6u16 << 6) | (((rs & 7) as u16) << 3) | ((rd & 7) as u16)
}

/// The countdown loop tail preserves both branch directions for every
/// combination of SUBS form, CMP form and valid condition code.
#[test]
fn fused_subs_cmp_bcc_matches_sequential_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    // Check both branch destinations for the exact STM32duino delay() encodings.
    // subs r3,r0,r5 (1000-900=100 < 200 -> taken) / (1200-900=300 -> not).
    for &(r0, want_taken) in &[(1000u32, true), (1200, false)] {
        let (a, b) = run_triple_both(
            sys,
            0x1B43,
            0x42A3,
            op_bcc(3, 0),
            &[(0, r0), (5, 900), (4, 200)],
            0,
            0xD200,
        );
        assert!(snap_eq(&a, &b), "delay-shape triple diverges");
        if want_taken {
            assert_eq!(
                a.regs[15] & !1,
                0x20002008,
                "delay-shape must take the branch"
            );
            taken += 1;
        } else {
            assert_eq!(a.regs[15] & !1, 0x20002006, "delay-shape must fall through");
            untaken += 1;
        }
        n += 1;
    }
    // Vary each SUBS register and compare its result across selected
    // branch conditions, including unsigned comparisons.
    for rd in 0..8 {
        for rs in 0..8 {
            for rn in 0..8 {
                for &cc in &[0u32, 1, 2, 3, 8, 13] {
                    let (a, b) = run_triple_both(
                        sys,
                        op_subsr(rd, rs, rn),
                        op_cmpr(rd, rs),
                        op_bcc(cc, 0),
                        &[],
                        0,
                        0xD210 + (n & 0xFFFF),
                    );
                    assert!(
                        snap_eq(&a, &b),
                        "subs-cmp-bcc diverges: rd={} rs={} rn={} cc={}",
                        rd,
                        rs,
                        rn,
                        cc
                    );
                    match a.regs[15] & !1 {
                        0x20002008 => taken += 1,
                        0x20002006 => untaken += 1,
                        other => assert!(false, "unexpected landing pc {:08x}", other),
                    }
                    n += 1;
                }
            }
        }
    }
    // Check every SUBS and CMP form with each valid condition (0..=13;
    // 14/15 are the SVC/UDF traps the shape probe excludes) x flags,
    // operands PRNG-sampled per case.
    for form in 0..4u32 {
        for cmpform in 0..2u32 {
            for cc in 0..14u32 {
                for &flags in &[0u32, 0xF0000000] {
                    for _sample in 0..16u32 {
                        let mut s = 0x1234_5678u32.wrapping_add(n.wrapping_mul(2654435761));
                        let r1 = (xorshift(&mut s) % 8) as usize;
                        let r2 = (xorshift(&mut s) % 8) as usize;
                        let r3 = (xorshift(&mut s) % 8) as usize;
                        let r4 = (xorshift(&mut s) % 8) as usize;
                        let r5 = (xorshift(&mut s) % 8) as usize;
                        let im3 = xorshift(&mut s) % 8;
                        let imm8 = xorshift(&mut s) % 256;
                        let imm8b = xorshift(&mut s) % 256;
                        let op1 = match form {
                            0 => op_subsr(r1, r2, r3),
                            1 => op_subsi(r1, r2, im3),
                            2 => op_subs8(r1, imm8),
                            _ => op_subsalu(r1, r2),
                        };
                        let op2 = if cmpform == 0 {
                            op_cmpr(r4, r5)
                        } else {
                            op_cmp(r4, imm8b)
                        };
                        let (a, b) = run_triple_both(
                            sys,
                            op1,
                            op2,
                            op_bcc(cc, 0),
                            &[],
                            flags,
                            0xD300 + (n & 0xFFFF),
                        );
                        assert!(
                            snap_eq(&a, &b),
                            "subs-cmp-bcc diverges: form={} cmpform={} cc={}",
                            form,
                            cmpform,
                            cc
                        );
                        match a.regs[15] & !1 {
                            0x20002008 => taken += 1,
                            0x20002006 => untaken += 1,
                            other => assert!(false, "unexpected landing pc {:08x}", other),
                        }
                        n += 1;
                    }
                }
            }
        }
    }
    assert!(
        taken > 100 && untaken > 100,
        "must exercise both branch directions"
    );
    assert!(n == 2 + 3072 + 3584, "case count drifted: {}", n);
}

// Fast lookup for 16-bit decoder tags.

/// For all 65,536 halfword values, a fast tag agrees with the full decoder.
/// With no fast tag, dispatch uses the table built by the full decoder.
/// This covers SVC and UDF encodings that share the conditional branch prefix.
#[test]
fn fast_tag_matches_classify() {
    let _held = crate::test_util::lock();
    for o in 0..65536u32 {
        let want = super::thumb::classify16(o);
        match super::thumb::fast_tag(o) {
            Some(t) => assert_eq!(t, want, "fast_tag/classify disagree at {:04x}", o),
            None => {}
        }
    }
}

// Early dispatch for 32-bit instructions.
// The harness supplies the two halfwords of a single wide instruction.
// Its trailing self-branches never fuse. Wide branches jump to those pads
// so both paths can be compared after the same step budget.

#[test]
fn early_dispatch_push_w_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &lo in &[0x00u32, 0x0F, 0xF0, 0xF3, 0xFF, 0x55, 0xAA, 0x01] {
        for &sp in &[0x20008000u32, 0x20007000, 0x20009000] {
            for s in 0..8 {
                check_pair(
                    sys,
                    0xE92Du16,
                    (0x4100 | lo) as u16,
                    &[(13, sp)],
                    0,
                    0x9000 + (n & 0xFFFF) + s,
                    "pushw",
                );
                n += 1;
            }
        }
    }
    assert!(n == 192);
}

#[test]
fn early_dispatch_pop_w_to_pc_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &lo in &[0x00u32, 0x0F, 0xF0, 0xF3, 0xFF, 0x55, 0xAA, 0x01] {
        for &sp in &[0x20008000u32, 0x20007000, 0x20009000] {
            for s in 0..8 {
                check_pair(
                    sys,
                    0xE8BDu16,
                    (0x8100 | lo) as u16,
                    &[(13, sp)],
                    0,
                    0x9100 + (n & 0xFFFF) + s,
                    "popw",
                );
                n += 1;
            }
        }
    }
    assert!(n == 192);
}

#[test]
fn early_dispatch_bl_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    // off 0 (-> pc+4 b-self) and off 2 (-> pc+6 b-self); S=0/imm10=0 only
    // (other first-halves jump out of the snippet into pattern, which
    // can't converge under fixed steps — same rationale as the BX rows).
    for &o2 in &[0xF800u16, 0xF801] {
        for s in 0..8 {
            check_pair(sys, 0xF000, o2, &[], 0, 0xA000 + (n & 0xFFFF) + s, "bl");
            n += 1;
        }
    }
    assert!(n == 16);
}

#[test]
fn early_dispatch_b_w_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0;
    for &o2 in &[0xB800u16, 0xB801] {
        for s in 0..8 {
            check_pair(sys, 0xF000, o2, &[], 0, 0xA100 + (n & 0xFFFF) + s, "bw");
            n += 1;
        }
    }
    assert!(n == 16);
}

#[test]
fn early_dispatch_bcc_w_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    let mut taken = 0;
    let mut untaken = 0;
    for cc in 0..16 {
        for &o2 in &[0xA800u16, 0xA801] {
            for &flags in &[0u32, 0xF0000000, 0x20000000, 0x80000000] {
                let op1 = 0xF000 | ((cc as u16) << 6);
                let (a, b) = run_pair_both(sys, op1, o2, &[], flags, 0xA200 + n);
                assert!(
                    snap_eq(&a, &b),
                    "optimized and reference execution diverge for bccw cc={}",
                    cc
                );
                if (a.regs[15] & !1) == 0x20002004 {
                    untaken += 1;
                } else {
                    taken += 1;
                }
                n += 1;
            }
        }
    }
    assert!(taken > 10 && untaken > 10);
    assert!(n == 128);
}

#[test]
fn early_dispatch_ldr_str_w_matches_decoder() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    // T2-imm12 word loads (c=13) and stores (c=12), Rn/Rt across low regs
    // + SP, small/large offsets. Overlapping Rt/Rn included (sequential
    // order preserved exactly).
    for &c in &[0xCu16, 0xDu16] {
        for rn in 0..8usize {
            for rt in 0..8usize {
                for &imm12 in &[0u16, 1, 0x100, 0xFFF] {
                    let op1 = 0xF800u16 | (c << 4) | ((rn as u16) & 7);
                    let op2 = (((rt as u16) & 15) << 12) | (imm12 & 0xFFF);
                    check_pair(
                        sys,
                        op1,
                        op2,
                        &[scratch(rn)],
                        0,
                        0xB000 + (n & 0xFFFF),
                        "f8word",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 512);
    // Exclusion rows (literal/Rn==15, Rt==15 PLD/branch/fault paths take
    // the decoder in both modes).
    for &o1 in &[0xF8CFu16, 0xF8DF] {
        check_pair(sys, o1, 0x0000, &[scratch(7)], 0, 0xB100, "f8word-rn15");
        check_pair(
            sys,
            0xF8C0 | 0x0007,
            0xF000,
            &[scratch(7)],
            0,
            0xB101,
            "f8word-rt15",
        );
    }
}

// Bulk stack transfers for 16-bit PUSH and POP.
// SP points into the hashed RAM window so the comparison covers stored
// words, registers and flags. The wide PUSH and POP checks above cover the
// 32-bit form with bulk transfers and early dispatch enabled together.

fn op_push16(list9: u32) -> u16 {
    0xB400 | ((list9 & 0x1FF) as u16)
}

fn op_pop16(list9: u32) -> u16 {
    0xBC00 | ((list9 & 0x1FF) as u16)
}

fn op_nop() -> u16 {
    0xBF00
}

#[test]
fn bulk_push_16_bit_matches_wordwise_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &list in &[0u32, 0x008, 0x038, 0x0F0, 0x0FF] {
        for &lr in &[0u32, 0x100] {
            for &sp in &[0x200030C0u32, 0x20003080] {
                for s in 0..8 {
                    check_pair(
                        sys,
                        op_push16(list | lr),
                        op_nop(),
                        &[(13, sp)],
                        0,
                        0xC000 + (n & 0xFFFF) + s,
                        "bulk-push16",
                    );
                    n += 1;
                }
            }
        }
    }
    assert!(n == 160);
}

#[test]
fn bulk_pop_16_bit_matches_wordwise_execution() {
    let _held = crate::test_util::lock();
    crate::init();
    let sys = crate::sys();
    let mut n = 0u32;
    for &list in &[0u32, 0x08, 0x38, 0xF0, 0xFF, 0x108, 0x1FF] {
        for &sp in &[0x200030C0u32, 0x20003080] {
            for s in 0..8 {
                check_pair(
                    sys,
                    op_pop16(list),
                    op_nop(),
                    &[(13, sp)],
                    0,
                    0xC100 + (n & 0xFFFF) + s,
                    "bulk-pop16",
                );
                n += 1;
            }
        }
    }
    assert!(n == 112);
}
