// SPDX-License-Identifier: GPL-2.0-only
// The polling rule: a thread at EL0 asks the kernel for a pin's level in a
// cycle of five calls, while a timer interrupts and now and then hands the CPU
// to a second thread that works.
//
// X19 when the pin was seen, X20 most ticks a timer interrupt was late, X21
// interrupts, X22 and X23 shortest and longest work of the second thread;
// X24 to X30 are the kernel's. Results are words at RAM + 0x10000, the sixth
// the system calls the poller made.

.p2align 11
    adr x0, 7f
    msr vbar_el1, x0
    movz x0, #0x0800, lsl #16
    movz w1, #1
    str w1, [x0]
    movz w1, #0x0800, lsl #16   // PPI 27
    str w1, [x0, #0x100]
    add x2, x0, #0x1000
    movz w1, #0xff
    str w1, [x2, #4]
    movz w1, #1
    str w1, [x2]
    movz x1, #2
    msr cntkctl_el1, x1         // EL0 may read the virtual counter
    movz x19, #0
    movz x20, #0
    movz x21, #0
    mov x22, #-1
    movz x23, #0
    movz x24, #24000            // the next tick, one a millisecond
    msr cntv_cval_el0, x24
    movz x1, #1
    msr cntv_ctl_el0, x1
    msr tpidr_el0, x1
    adr x1, 1f
    msr elr_el1, x1
    msr spsr_el1, xzr           // EL0t, interrupts on
    eret
1:
    movz x0, #0
    movz x8, #1
    svc #0
    movz x0, #0
    movz x8, #3
    svc #0
    movz x0, #0
    svc #0
    movz x0, #0
    svc #0
    movz x0, #0
    svc #0
    b 1b
2:
    isb
    mrs x10, cntvct_el0
    movz x11, #20000
3:
    subs x11, x11, #1
    b.ne 3b
    isb
    mrs x12, cntvct_el0
    sub x12, x12, x10
    movz x8, #9
    svc #0
    b .
4:
    cmp x8, #9
    b.eq 6f
    movz x26, #0x4001, lsl #16      // one call more
    ldr x27, [x26, #40]
    add x27, x27, #1
    str x27, [x26, #40]
    movz x26, #0x0a00, lsl #16
    ldr w0, [x26]
    cbz w0, 5f
    cbnz x19, 5f
    isb
    mrs x19, cntvct_el0
5:
    isb
    mrs x26, cntvct_el0
    movz x27, #0x000b, lsl #16  // 732000: half way between two ticks
    movk x27, #0x2b60
    cmp x26, x27
    b.lo 8f
    movz x26, #0x4001, lsl #16
    stp x19, x20, [x26]
    stp x21, x22, [x26, #16]
    str x23, [x26, #32]
    movz x0, #0x8400, lsl #16
    movk x0, #8
    hvc #0
6:
    cmp x12, x22
    csel x22, x12, x22, lo
    cmp x12, x23
    csel x23, x12, x23, hi
    msr elr_el1, x28
    msr spsr_el1, x29
    movz x26, #1
    msr tpidr_el0, x26
    mov x8, x30
    movz x0, #0
8:
    eret
9:
    isb
    mrs x26, cntvct_el0
    sub x26, x26, x24
    cmp x26, x20
    csel x20, x26, x20, hi
    add x21, x21, #1
    movz x27, #24000
    add x24, x24, x27
    msr cntv_cval_el0, x24
    movz x26, #0x0800, lsl #16
    add x26, x26, #0x1000
    ldr w27, [x26, #0xc]
    str w27, [x26, #0x10]
    and x26, x21, #3
    cbnz x26, 8b
    mrs x28, elr_el1
    mrs x29, spsr_el1
    mov x30, x8
    adr x26, 2b
    msr elr_el1, x26
    movz x26, #2
    msr tpidr_el0, x26
    eret
.p2align 11
7:
.space 0x400
    b 4b                        // synchronous, from EL0
.space 0x7c
    b 9b                        // IRQ, from EL0
