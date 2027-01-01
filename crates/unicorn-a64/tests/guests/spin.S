// SPDX-License-Identifier: GPL-2.0-only
// The spin rule: 100 delays of 100 us on the counter, with a timer due inside
// each. X19 to X22 keep the shortest delay, the latest interrupt, the
// interrupts taken and the longest delay; X24 counts the passes of the delay
// loop. Results are words at RAM + 0x10000.

.p2align 11
    adr x0, 7f
    msr vbar_el1, x0
    movz x0, #0x0800, lsl #16   // GIC distributor
    movz w1, #1
    str w1, [x0]
    movz w1, #0x0800, lsl #16   // PPI 27
    str w1, [x0, #0x100]
    add x2, x0, #0x1000         // CPU interface
    movz w1, #0xff
    str w1, [x2, #4]
    movz w1, #1
    str w1, [x2]
    mov x19, #-1
    mov x20, #0
    mov x21, #0
    mov x22, #0
    mov x23, #100
    mov x24, #0
    msr daifclr, #2
1:
    isb
    mrs x3, cntvct_el0
    add x4, x3, #1200           // timer half way, 50 us
    msr cntv_cval_el0, x4
    mov x5, #1
    msr cntv_ctl_el0, x5
2:
    yield
    add x24, x24, #1
    isb
    mrs x6, cntvct_el0
    sub x7, x6, x3
    cmp x7, #2400
    b.lo 2b
    cmp x7, x19
    csel x19, x7, x19, lo
    cmp x7, x22
    csel x22, x7, x22, hi
    subs x23, x23, #1
    b.ne 1b
    movz x0, #0x4001, lsl #16
    stp x19, x20, [x0]
    stp x21, x22, [x0, #16]
    str x24, [x0, #32]
    movz x0, #0x8400, lsl #16
    movk x0, #8                 // PSCI SYSTEM_OFF
    hvc #0
    b .
.p2align 11
7:
.space 0x280                    // IRQ from the current EL with SPx
    mrs x9, cntvct_el0
    mrs x10, cntv_cval_el0
    sub x9, x9, x10
    cmp x9, x20
    csel x20, x9, x20, hi
    add x21, x21, #1
    movz x11, #0x0800, lsl #16
    add x11, x11, #0x1000
    ldr w12, [x11, #0xc]
    msr cntv_ctl_el0, xzr
    str w12, [x11, #0x10]
    eret
