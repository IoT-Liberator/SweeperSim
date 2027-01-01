// SPDX-License-Identifier: MIT OR Apache-2.0
// Bare AArch64 guest for tests/rk3308.rs: the RK3308's peripherals at their
// real addresses. EL1, MMU off, interrupts masked throughout: it sleeps in WFI
// until one is pending and takes it from the GIC itself.
//
// Results are 64-bit words at 0x10000:
//   +0 GPIO read-backs  +8 ADC  +16 ADC again  +24 I2C register
//   +32 I2C status after a write  +40 a flash page's first word
//   +48 the first word of its spare bytes  +56 an unexpected interrupt's number

.equ RESULTS, 0x10000
.equ GICD,    0xff581000
.equ GICC,    0xff582000
.equ GRF,     0xff000000
.equ CRU,     0xff500000
.equ I2C0,    0xff040000
.equ UART2,   0xff0c0000
.equ PWM5,    0xff170010
.equ SARADC,  0xff1e0000
.equ GPIO0,   0xff220000
.equ NANDC,   0xff4b0000
.equ PAGE_DATA,  0x11000
.equ PAGE_SPARE, 0x11800

// Interrupt numbers: 32 + the device tree's.
.equ IRQ_I2C0,   43
.equ IRQ_UART2,  52
.equ IRQ_SARADC, 69
.equ IRQ_GPIO0,  72

.macro put base, offset, value
    ldr     w9, =\value
    str     w9, [\base, #\offset]
.endm

    ldr     x19, =RESULTS
    ldr     x20, =GICC

    ldr     x1, =GICD
    put     x1, 0x104, (1 << (IRQ_I2C0 - 32)) | (1 << (IRQ_UART2 - 32))
    put     x1, 0x108, (1 << (IRQ_SARADC - 64)) | (1 << (IRQ_GPIO0 - 64))
    ldr     x1, =GICD + 0x400
    put     x1, (IRQ_I2C0 & ~3), 0x80808080
    put     x1, (IRQ_UART2 & ~3), 0x80808080
    put     x1, (IRQ_SARADC & ~3), 0x80808080
    put     x1, (IRQ_GPIO0 & ~3), 0x80808080
    ldr     x1, =GICD
    put     x1, 0, 1
    put     x20, 4, 0xff                // GICC_PMR
    put     x20, 0, 1

    // GPIO0A5 an output: high, low, high, reading the pad back each time.
    ldr     x21, =GPIO0
    put     x21, 0x04, 1 << 5
    mov     x3, #0
    mov     w4, #(1 << 5)
    .rept 3
    str     w4, [x21]
    ldr     w5, [x21, #0x50]
    ubfx    w5, w5, #5, #1
    orr     x3, x5, x3, lsl #1
    eor     w4, w4, #(1 << 5)
    .endr
    str     x3, [x19]
    str     wzr, [x21]                  // as the input is now: low
    // GPIO0A2: interrupt on its next rising edge.
    put     x21, 0x38, 1 << 2
    put     x21, 0x3c, 1 << 2
    put     x21, 0x30, 1 << 2

    // PWM5 on GPIO0C1, 50 us and a quarter, clocked from the crystal.
    ldr     x1, =GRF
    put     x1, 0x10, (3 << 18) | (2 << 2)
    ldr     x1, =CRU + 0x100
    put     x1, 74 * 4, 0xc07f8000
    ldr     x2, =PWM5
    put     x2, 0x04, 1200
    put     x2, 0x08, 300
    put     x2, 0x0c, 0x0b

    // SARADC channel 3: once asleep, once spinning on the pending bit, which
    // only the machine stopping the guest in time can set.
    ldr     x21, =SARADC
    put     x21, 0x0c, 8
    put     x21, 0x08, 0x2b
    mov     w0, #IRQ_SARADC
    bl      Lwait
    ldr     w1, [x21]
    str     x1, [x19, #8]
    str     wzr, [x21, #0x08]
    str     w0, [x20, #0x10]
    put     x21, 0x08, 0x2b
1:  mrs     x1, isr_el1
    tbz     x1, #7, 1b
    bl      Lwait
    ldr     w1, [x21]
    str     x1, [x19, #16]
    str     wzr, [x21, #0x08]
    str     w0, [x20, #0x10]

    // I2C0: register 0x75 of the device at 0x68, the combined form.
    ldr     x21, =I2C0
    put     x21, 0x04, 0x000a000a
    put     x21, 0x08, 0x010000d0
    put     x21, 0x0c, 0x01000075
    put     x21, 0x18, 0x10
    put     x21, 0x00, 0x4b             // enable, register mode, start
    mov     w0, #IRQ_I2C0
    bl      Lwait
    put     x21, 0x1c, 0x10
    put     x21, 0x00, 0x43
    put     x21, 0x18, 0x48
    str     w0, [x20, #0x10]
    put     x21, 0x14, 1
    bl      Lwait
    ldr     w1, [x21, #0x200]
    and     x1, x1, #0xff
    str     x1, [x19, #24]
    put     x21, 0x1c, 0x08
    str     w0, [x20, #0x10]
    bl      Li2c_stop
    // Write 0x5a to register 0x20.
    put     x21, 0x18, 0x10
    put     x21, 0x00, 0x49             // enable, transmit, start
    bl      Lwait
    put     x21, 0x1c, 0x10
    put     x21, 0x00, 0x41
    put     x21, 0x18, 0x44
    str     w0, [x20, #0x10]
    put     x21, 0x100, 0x005a20d0
    put     x21, 0x10, 3
    bl      Lwait
    ldr     w1, [x21, #0x1c]
    str     x1, [x19, #32]
    str     w1, [x21, #0x1c]
    str     w0, [x20, #0x10]
    bl      Li2c_stop

    // The first page of the flash, through the controller's own DMA.
    ldr     x1, =NANDC
    str     wzr, [x1, #0x808]           // read
    .rept 5
    str     wzr, [x1, #0x804]
    .endr
    put     x1, 0x808, 0x30
    put     x1, 0x14, PAGE_DATA
    put     x1, 0x18, PAGE_SPARE
    put     x1, 0x08, (2 << 22) | (1 << 3)
    put     x1, 0x08, (2 << 22) | (1 << 3) | (1 << 2)
1:  ldr     w2, [x1, #0x08]
    tbz     w2, #20, 1b
    ldr     x2, =PAGE_DATA
    ldr     w1, [x2]
    str     x1, [x19, #40]
    ldr     w1, [x2, #(PAGE_SPARE - PAGE_DATA)]
    str     x1, [x19, #48]

    // UART2 as the console: 8N1, FIFOs, then receive interrupts.
    ldr     x21, =UART2
    put     x21, 0x0c, 0x03
    put     x21, 0x08, 0x07
    adr     x2, Lready
1:  ldrb    w1, [x2], #1
    cbz     w1, 2f
    str     w1, [x21]
    b       1b
2:  put     x21, 0x04, 0x01
    ldr     x22, =GPIO0

Lloop:
    wfi
    ldr     w0, [x20, #0x0c]            // GICC_IAR
    cmp     w0, #IRQ_GPIO0
    b.eq    Lpin
    cmp     w0, #IRQ_UART2
    b.eq    Lbytes
    cmp     w0, #1023
    b.eq    Lloop
    b       Lunexpected

    // Copy GPIO0A2 to GPIO0A5 and wait for the other edge.
Lpin:
    put     x22, 0x4c, 1 << 2
    ldr     w1, [x22, #0x50]
    ubfx    w1, w1, #2, #1
    lsl     w2, w1, #5
    str     w2, [x22]
    eor     w2, w1, #1
    lsl     w2, w2, #2
    str     w2, [x22, #0x3c]
    str     w0, [x20, #0x10]
    b       Lloop

Lbytes:
1:  ldr     w1, [x21, #0x14]            // LSR
    tbz     w1, #0, 2f
    ldr     w1, [x21]
    cmp     w1, #'q'
    b.eq    Loff
    str     w1, [x21]
    b       1b
2:  str     w0, [x20, #0x10]
    b       Lloop

Li2c_stop:
    mov     x23, x30
    put     x21, 0x18, 0x20
    put     x21, 0x00, 0x11
    mov     w0, #IRQ_I2C0
    bl      Lwait
    put     x21, 0x1c, 0x20
    str     w0, [x20, #0x10]
    ret     x23

// Sleep until interrupt W0 is pending and acknowledge it at the GIC. The
// caller quietens the device and then ends the interrupt.
Lwait:
    wfi
    ldr     w2, [x20, #0x0c]
    cmp     w2, #1023
    b.eq    Lwait
    cmp     w2, w0
    b.ne    1f
    ret
1:  mov     w0, w2
Lunexpected:
    str     x0, [x19, #56]
Loff:
    ldr     w0, =0x84000008             // PSCI SYSTEM_OFF
    smc     #0
    b       .

Lready:  .asciz "ready\n"
    .balign 4
    .ltorg
