// SPDX-License-Identifier: MIT OR Apache-2.0
// Guest for tests/rk3308_serve.rs, as a kernel image a boot loader takes:
// the arm64 header, then code at EL1 with the MMU off. It drives one pad and a
// PWM channel, then reports over UART2 what it reads, and echoes one byte.

.equ GRF,    0xff000000
.equ CRU,    0xff500000
.equ UART1,  0xff0b0000
.equ UART2,  0xff0c0000
.equ PWM5,   0xff170010
.equ SARADC, 0xff1e0000
.equ GPIO0,  0xff220000
.equ GPIO1,  0xff230000

    b       Lcode
    .long   0
    .quad   0                           // text offset
    .quad   0x10000                     // image size
    .quad   0, 0, 0, 0
    .ascii  "ARM\x64"
    .long   0

.macro put base, offset, value
    ldr     w9, =\value
    str     w9, [\base, #\offset]
.endm

// Send W0 on UART2.
.macro send
    str     w0, [x20]
.endm

// Wait for a byte of the UART at \base into W0.
.macro receive base
901:
    ldr     w9, [\base, #0x14]
    tbz     w9, #0, 901b
    ldr     w0, [\base]
.endm

// Convert SARADC channel \channel; X0: the upper eight of its ten bits.
.macro convert channel
    put     x21, 0x08, 0
    put     x21, 0x08, (0x28 | \channel)
902:
    ldr     w9, [x21, #0x08]
    tbz     w9, #6, 902b
    ldr     w0, [x21]
    lsr     w0, w0, #2
.endm

Lcode:
    ldr     x20, =UART2
    ldr     x21, =SARADC
    ldr     x22, =GPIO0
    ldr     x23, =UART1
    mov     w0, #'>'
    send
    // Which 64 KiB it runs in: above the firmware's memory.
    adr     x0, Lcode
    lsr     x0, x0, #16
    send
    // Wait for the host: it sets the points first.
    receive x20

    // GPIO0A5 high.
    put     x22, 0x04, (1 << 5)
    put     x22, 0x00, (1 << 5)
    // PWM5 on GPIO0C1, a quarter, from the crystal.
    ldr     x1, =GRF
    put     x1, 0x10, (3 << 18) | (2 << 2)
    ldr     x1, =CRU + 0x100
    put     x1, 74 * 4, 0xc07f8000
    ldr     x2, =PWM5
    put     x2, 0x04, 1200
    put     x2, 0x08, 300
    put     x2, 0x0c, 0x0b

    convert 0
    send
    convert 3
    send
    // GPIO0A2 as it is driven from outside.
    ldr     w0, [x22, #0x50]
    ubfx    w0, w0, #2, #1
    send
    // The scanner's supply, GPIO1A2, and the first two bytes it sends.
    ldr     x1, =GPIO1
    put     x1, 0x04, (1 << 2)
    put     x1, 0x00, (1 << 2)
    receive x23
    send
    receive x23
    send
    // Echo one byte.
    receive x20
    send
    ldr     x0, =0x84000008             // PSCI SYSTEM_OFF
    hvc     #0
    b       .
    .ltorg
