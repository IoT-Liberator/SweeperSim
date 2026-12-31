// SPDX-License-Identifier: Apache-2.0
//! An F103 image that sends the version reply over the link again and again.

pub fn answering() -> Vec<u8> {
    let mut reply = vec![1, 64];
    reply.resize(66, 0);
    let frame = sweepersim_s50_serial_link::encode(&reply);
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x480bu16,                                    // ldr r0, =APB1ENR
        0x490c,                                       // ldr r1, =USART2EN
        0x6001,                                       // str r1, [r0]
        0x480c,                                       // ldr r0, =USART2
        0x2107,                                       // movs r1, #7
        0x6081,                                       // str r1, [r0, #8] (BRR)
        0x490b,                                       // ldr r1, =UE|TE|RE
        0x60c1,                                       // str r1, [r0, #12]
        0x2401,                                       // again: movs r4, #1
        0x0424,                                       // lsls r4, r4, #16
        0x3c01, // pause: subs r4, #1 (the line rests between two replies)
        0xd1fd, // bne pause
        0xa209, // adr r2, frame
        0x2400 | u16::try_from(frame.len()).unwrap(), // movs r4, #length
        0x7811, // next: ldrb r1, [r2]
        0x6803, // wait: ldr r3, [r0] (SR)
        0x061b, // lsls r3, r3, #24 (TXE into sign)
        0xd5fc, // bpl wait
        0x6041, // str r1, [r0, #4]
        0x3201, // adds r2, #1
        0x3c01, // subs r4, #1
        0xd1f7, // bne next
        0xe7f0, // b again
        0xbf00, // nop
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image.extend(frame);
    image
}
