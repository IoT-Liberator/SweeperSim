// SPDX-License-Identifier: Apache-2.0
// Bare AArch64 guest for tests/smp.rs: four CPUs on the simulator's own board.
// EL1, MMU off. Interrupts are masked, so a CPU sleeps in WFI and takes what
// is pending from the GIC itself; CPU 3 also takes one as an exception while
// it spins.
//
// Results are 64-bit words at RAM + 0x10000, by CPU n:
//   +8n        MPIDR's lowest byte       +32+8n  its counter after its timer
//   +64+8n     what the second software interrupt read as
//   +96        CPU_ON's four answers     +128    the exception's interrupt
//   +136       CPU 0's count of answers  +144    an unexpected exception

.equ RESULTS, 0x40010000
.equ GICD,    0x08000000
.equ GICC,    0x08001000
.equ SGIR,    0xf00

.macro psci function, a, b, c
    ldr     x0, =\function
    mov     x1, \a
    adr     x2, \b
    mov     x3, \c
    hvc     #0
.endm

// Sleep until the CPU is given interrupt `number`, and end it. X9: as read.
.macro await number
901:
    ldr     w9, [x20, #0x0c]
    and     w10, w9, #0x3ff
    cmp     w10, #1023
    b.ne    902f
    wfi
    b       901b
902:
    str     w9, [x20, #0x10]
    cmp     w10, #\number
    b.ne    901b
.endm

.macro interface
    ldr     x19, =RESULTS
    ldr     x20, =GICC
    ldr     x21, =GICD
    mov     w9, #0xff
    str     w9, [x20, #4]
    mov     w9, #1
    str     w9, [x20]
    mrs     x22, mpidr_el1
    and     x22, x22, #0xff
    str     x22, [x19, x22, lsl #3]
.endm

.macro send value
    ldr     w9, =\value
    str     w9, [x21, #SGIR]
.endm

    interface
    mov     w9, #1
    str     w9, [x21]
    psci    0xc4000003, #1, Lsecondary, #1
    str     x0, [x19, #96]
    psci    0xc4000003, #2, Lsecondary, #2
    str     x0, [x19, #104]
    psci    0xc4000003, #1, Lsecondary, #1       // already on
    str     x0, [x19, #112]
    psci    0xc4000003, #9, Lsecondary, #9       // no such CPU
    str     x0, [x19, #120]
    psci    0xc4000003, #3, Lsecondary, #3
    cbnz    x0, Lfail
    .rept 3
    await   1
    .endr
    send    (1 << 24) | 2                       // to all the others
    .rept 3
    await   3
    mov     x9, #1
    ldr     x10, [x19, #136]
    add     x10, x10, x9
    str     x10, [x19, #136]
    .endr
    send    (1 << 19) | 4                       // to the spinning CPU 3
    await   5
    ldr     x0, =0x84000008                     // SYSTEM_OFF
    hvc     #0
Lfail:
    b       Lfail

Lsecondary:
    // X0 is the context given to CPU_ON.
    mov     x23, x0
    interface
    cmp     x22, x23
    b.ne    Lfail
    mov     w9, #(1 << 27)
    str     w9, [x21, #0x100]
    mrs     x9, cntfrq_el0
    mov     x10, #1000
    udiv    x9, x9, x10
    msr     cntv_tval_el0, x9
    mov     x9, #1
    msr     cntv_ctl_el0, x9
    isb
    await   27
    msr     cntv_ctl_el0, xzr
    mrs     x9, cntvct_el0
    add     x10, x19, #32
    str     x9, [x10, x22, lsl #3]
    send    (1 << 16) | 1                       // to CPU 0
    await   2
    add     x10, x19, #64
    str     x9, [x10, x22, lsl #3]
    cmp     x22, #3
    b.eq    Lspin
    send    (1 << 16) | 3
Lrest:
    wfi
    b       Lrest

Lspin:
    adr     x9, Lvectors
    msr     vbar_el1, x9
    isb
    msr     daifclr, #2
    send    (1 << 16) | 3
    b       .

.macro wrong_vector
    .p2align 7
    mrs     x9, esr_el1
    str     x9, [x19, #144]
    b       .
.endm

.p2align 11
Lvectors:
    wrong_vector
    wrong_vector
    wrong_vector
    wrong_vector
    wrong_vector
    .p2align 7                                  // IRQ from EL1h
    ldr     w9, [x20, #0x0c]
    str     x9, [x19, #128]
    str     w9, [x20, #0x10]
    send    (1 << 16) | 5
    eret
.ltorg
