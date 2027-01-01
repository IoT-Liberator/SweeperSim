// SPDX-License-Identifier: MIT OR Apache-2.0
// Guest for tests/rk3308_edges.rs, as a kernel image a boot loader takes. It
// watches GPIO0_A2 and A3 and reports each change of them over UART2: their
// levels in one byte, then its own counter, low byte first.

.equ UART2,  0xff0c0000
.equ GPIO0,  0xff220000

    b       Lcode
    .long   0
    .quad   0                           // text offset
    .quad   0x10000                     // image size
    .quad   0, 0, 0, 0
    .ascii  "ARM\x64"
    .long   0

Lcode:
    ldr     x20, =UART2
    ldr     x22, =GPIO0
    ldr     w19, [x22, #0x50]
    and     w19, w19, #0xc
    mov     w0, #'>'
    str     w0, [x20]
1:  ldr     w1, [x22, #0x50]
    and     w1, w1, #0xc
    cmp     w1, w19
    b.eq    1b
    isb
    mrs     x2, cntvct_el0
    mov     w19, w1
    str     w1, [x20]
    mov     w3, #8
2:  str     w2, [x20]
    lsr     x2, x2, #8
    subs    w3, w3, #1
    b.ne    2b
    b       1b
    .ltorg
