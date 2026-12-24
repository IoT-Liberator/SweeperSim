// SPDX-License-Identifier: Apache-2.0
//! An F103 image that writes `boot ok` on its console and nothing else.

pub fn talker() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x4809u16, // ldr r0, =APB2ENR
        0x490a,    // ldr r1, =USART1EN
        0x6001,    // str r1, [r0]
        0x480a,    // ldr r0, =USART1
        0x2107,    // movs r1, #7
        0x6081,    // str r1, [r0, #8] (BRR)
        0x4909,    // ldr r1, =UE|TE|RE
        0x60c1,    // str r1, [r0, #12]
        0xa209,    // adr r2, text
        0x7811,    // next: ldrb r1, [r2]
        0x2900,    // cmp r1, #0
        0xd005,    // beq end
        0x6803,    // wait: ldr r3, [r0] (SR)
        0x061b,    // lsls r3, r3, #24 (TXE into sign)
        0xd5fc,    // bpl wait
        0x6041,    // str r1, [r0, #4]
        0x3201,    // adds r2, #1
        0xe7f6,    // b next
        0xe7fe,    // end: b end
        0xbf00,    // nop
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_1018u32, 1 << 14, 0x4001_3800, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image.extend(b"boot ok\n\0\0\0\0");
    image
}
