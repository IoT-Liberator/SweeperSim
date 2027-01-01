// SPDX-License-Identifier: GPL-2.0-only
// The translation pages of the emulated CPU. The test writes tables that map a
// page at 0x8000_0000 and one after it; X21 is the first page's entry and
// starts as the first of two frames. Results are words at RAM + 0x10000.

.p2align 11
    movz x0, #0xff00            // attribute 0 device, 1 normal
    msr mair_el1, x0
    movz x0, #32                // 4 KiB pages, 32-bit input addresses
    movk x0, #0x80, lsl #16     // no TTBR1 walks
    msr tcr_el1, x0
    movz x0, #0x4002, lsl #16
    msr ttbr0_el1, x0
    isb
    mrs x0, sctlr_el1
    movz x1, #0x1005            // MMU and caches on
    orr x0, x0, x1
    msr sctlr_el1, x0
    isb
    movz x19, #0x8000, lsl #16  // the page
    add x22, x19, #0x800        // code half way up it
    movz x20, #0x4001, lsl #16  // results
    movz x21, #0x4002, lsl #16
    add x21, x21, #0x2, lsl #12
    ldr x0, [x19]
    str x0, [x20], #8
    blr x22
    str x0, [x20], #8
    ldr x0, [x21]
    add x0, x0, #0x1000
    str x0, [x21]
    dsb sy
    movz x1, #0x1
    movk x1, #0x8, lsl #16
    tlbi vaae1is, x1
    dsb sy
    isb
    ldr x0, [x19]
    str x0, [x20], #8
    sub x1, x1, #1
    tlbi vaae1is, x1
    dsb sy
    isb
    ldr x0, [x19]
    str x0, [x20], #8
    blr x22
    str x0, [x20], #8
    movz x0, #0x8400, lsl #16
    movk x0, #8                 // PSCI SYSTEM_OFF
    hvc #0
    b .
