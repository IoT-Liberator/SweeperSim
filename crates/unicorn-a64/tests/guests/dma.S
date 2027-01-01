// SPDX-License-Identifier: GPL-2.0-only
// Code that a bus master overwrites. The test puts a function returning 1 at
// RAM + 0x1000; a write to the test device makes the device copy over it one
// returning 2. Results are words at RAM + 0x10000.

    movz x19, #0x4000, lsl #16
    add x19, x19, #1, lsl #12   // the function
    movz x20, #0x4001, lsl #16  // results
    movz x21, #0x0a00, lsl #16  // the test device
    blr x19
    str x0, [x20], #8
    str wzr, [x21, #4]          // ask for the copy
1:  dsb sy
    ic iallu                    // as the architecture asks of new code
    dsb sy
    isb
    blr x19
    cmp x0, #1
    b.eq 1b
    str x0, [x20], #8
    movz x0, #0x8400, lsl #16
    movk x0, #8                 // PSCI SYSTEM_OFF
    hvc #0
    b .
