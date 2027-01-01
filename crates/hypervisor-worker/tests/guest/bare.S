// SPDX-License-Identifier: MIT OR Apache-2.0
// Bare-metal AArch64 test guest for the virtualised machine (sweepersim-hypervisor-worker).
// Position independent; loaded at the start of RAM and entered at its first
// byte, at EL1 with the MMU off. It must start on a 2 KiB boundary.
//
// X0 selects what it does, X1 is that mode's count:
//   0  tour: UART, a test device, three virtual timer interrupts with WFI
//   1  busy: count for ever, publishing the count and the counter
//   2  compute: X1 iterations of a fixed loop
//   3  MMIO: X1 reads of the test device
//   4  tick: one timer interrupt every millisecond, for ever, idle in WFI
//   5  echo: send back what arrives on the UART until a 'q'
// Every mode but 1 and 4 ends with PSCI SYSTEM_OFF.
//
// Results are 64-bit words at RAM + 0x10000:
//   +0 CNTFRQ  +8 CNTVCT at start  +16 CNTPCT (in mode 1: the latest)  +24 interrupts taken
//   +32 loop count  +40 last CNTVCT  +48 value read from the test device
//   +56 compute result

.equ RESULTS,  0x40010000
.equ STACK,    0x40020000
.equ GICD,     0x08000000
.equ GICC,     0x08001000
.equ UART,     0x09000000
.equ TESTDEV,  0x0a000000

Lstart:
    mov     x21, x0
    mov     x22, x1
    // Instruction cache on: without it every fetch goes to memory, as the
    // MMU is off.
    mrs     x0, sctlr_el1
    orr     x0, x0, #(1 << 12)
    msr     sctlr_el1, x0
    isb
    adr     x0, Lvectors
    msr     vbar_el1, x0
    ldr     x0, =STACK
    mov     sp, x0
    ldr     x19, =RESULTS
    mrs     x0, cntfrq_el0
    mrs     x23, cntfrq_el0
    str     x0, [x19]
    isb
    mrs     x0, cntvct_el0
    str     x0, [x19, #8]
    mrs     x0, cntpct_el0
    str     x0, [x19, #16]
    str     xzr, [x19, #24]
    cmp     x21, #1
    b.eq    Lbusy
    cmp     x21, #2
    b.eq    Lcompute
    cmp     x21, #3
    b.eq    Lmmio
    cmp     x21, #5
    b.eq    Lecho

    // Modes 0 and 4 take interrupts: enable PPI 27 and the controller.
    ldr     x1, =GICD
    mov     w0, #1
    str     w0, [x1]                    // GICD_CTLR
    mov     w0, #(1 << 27)
    str     w0, [x1, #0x100]            // GICD_ISENABLER0
    mov     w0, #0x80808080
    str     w0, [x1, #0x418]            // GICD_IPRIORITYR6: IRQs 24..27
    ldr     x1, =GICC
    mov     w0, #0xff
    str     w0, [x1, #4]                // GICC_PMR
    mov     w0, #1
    str     w0, [x1]                    // GICC_CTLR
    cmp     x21, #4
    b.eq    1f
    adr     x0, Lhello
    bl      Lprint
    ldr     x1, =TESTDEV
    ldr     w0, [x1]
    str     x0, [x19, #48]
    add     w0, w0, #1
    str     w0, [x1, #4]
1:  lsr     x0, x23, #10                // about 1 ms
    msr     cntv_tval_el0, x0
    mov     x0, #1
    msr     cntv_ctl_el0, x0
    isb
    msr     daifclr, #2
2:  wfi
    cmp     x21, #4
    b.eq    2b
    ldr     x0, [x19, #24]
    cmp     x0, #3
    b.lo    2b
    adr     x0, Lbye
    bl      Lprint
    b       Loff

Lbusy:
    mov     x1, #0
1:  add     x1, x1, #1
    str     x1, [x19, #32]
    mrs     x0, cntvct_el0
    str     x0, [x19, #40]
    mrs     x0, cntpct_el0
    str     x0, [x19, #16]
    b       1b

// Five instructions per iteration.
Lcompute:
    mov     x0, x22
    mov     x1, #0
    mov     x2, #7
1:  add     x1, x1, x2
    eor     x2, x2, x1, lsr #3
    add     x2, x2, #1
    subs    x0, x0, #1
    b.ne    1b
    str     x1, [x19, #56]
    str     x22, [x19, #32]
    b       Loff

Lmmio:
    ldr     x1, =TESTDEV
    mov     x0, x22
1:  ldr     w2, [x1]
    subs    x0, x0, #1
    b.ne    1b
    str     x22, [x19, #32]
    b       Loff

Lecho:
    adr     x0, Lready
    bl      Lprint
    ldr     x1, =UART
1:  ldr     w2, [x1, #0x18]             // UARTFR
    tbnz    w2, #4, 1b                  // RXFE
    ldr     w2, [x1]
    cmp     w2, #'q'
    b.eq    Loff
    str     w2, [x1]
    b       1b

Loff:
    mrs     x0, cntvct_el0
    str     x0, [x19, #40]
    ldr     w0, =0x84000008             // PSCI SYSTEM_OFF
    hvc     #0
    b       .

// X0: a NUL-terminated string.
Lprint:
    ldr     x1, =UART
1:  ldrb    w2, [x0], #1
    cbz     w2, 2f
    str     w2, [x1]
    b       1b
2:  ret

Lirq:
    stp     x0, x1, [sp, #-32]!
    stp     x2, x3, [sp, #16]
    ldr     x1, =GICC
    ldr     w2, [x1, #0x0c]             // GICC_IAR
    and     w3, w2, #0x3ff
    cmp     w3, #27
    b.ne    3f
    ldr     x0, [x19, #24]
    add     x0, x0, #1
    str     x0, [x19, #24]
    mrs     x3, cntvct_el0
    str     x3, [x19, #40]
    cmp     x21, #4
    b.eq    1f
    cmp     x0, #3
    b.lo    1f
    msr     cntv_ctl_el0, xzr
    b       2f
1:  mrs     x0, cntv_cval_el0
    add     x0, x0, x23, lsr #10        // the next millisecond
    msr     cntv_cval_el0, x0
2:  isb
3:  str     w2, [x1, #0x10]             // GICC_EOIR
    ldp     x2, x3, [sp, #16]
    ldp     x0, x1, [sp], #32
    eret

Lunexpected:
    ldr     x1, =TESTDEV
    mrs     x0, esr_el1
    str     w0, [x1, #8]
    b       Loff

Lready:  .asciz "ready\n"
Lhello:  .asciz "hello from EL1\n"
Lbye:    .asciz "three timer interrupts\n"
    .balign 4
    .ltorg

    .balign 2048
Lvectors:
    .rept 4
    .balign 128
    b       Lunexpected
    .endr
    // Current EL with SP_ELx: synchronous, IRQ.
    .balign 128
    b       Lunexpected
    .balign 128
    b       Lirq
    .rept 10
    .balign 128
    b       Lunexpected
    .endr
