// SPDX-License-Identifier: Apache-2.0
//! Our entire F103 image, shared by the tests and `tools/check/same-runs`:
//! boot on the default HSI, enable USART2 and echo each received character.
//! No startup text, actuator or OS.

pub fn echo() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x4806u16, // ldr r0, =APB1ENR
        0x4907,    // ldr r1, =USART2EN
        0x6001,    // str r1, [r0]
        0x4807,    // ldr r0, =USART2
        0x2107,    // movs r1, #7
        0x6081,    // str r1, [r0, #8] (BRR)
        0x4906,    // ldr r1, =UE|TE|RE
        0x60c1,    // str r1, [r0, #12]
        0x6801,    // poll: ldr r1, [r0] (SR)
        0x0689,    // lsls r1, r1, #26 (RXNE into sign)
        0xd5fc,    // bpl poll
        0x6841,    // ldr r1, [r0, #4]
        0x6041,    // str r1, [r0, #4]
        0xe7f9,    // b poll
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image
}
