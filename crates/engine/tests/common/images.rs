// SPDX-License-Identifier: Apache-2.0
//! Small F103 images of our own for what an MCU alone does.

/// Reset vectors, then `code`.
fn image(code: &[u16]) -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in code {
        image.extend(op.to_le_bytes());
    }
    image
}

/// Halts the chip at once: a branch out of Thumb state, which a Cortex-M does
/// not have.
pub fn halting() -> Vec<u8> {
    image(&[
        0x2000, // movs r0, #0
        0x4700, // bx r0
    ])
}

/// Waits a second or so, sends one version reply on the link to the Linux
/// processor and then nothing.
pub fn answering_late() -> Vec<u8> {
    let mut tlv = vec![1, 64];
    tlv.resize(66, 0);
    let frame = sweepersim_s50_serial_link::encode(&tlv);
    let mut image = image(&[
        0x480a,                                       // ldr r0, =APB1ENR
        0x490b,                                       // ldr r1, =USART2EN
        0x6001,                                       // str r1, [r0]
        0x480b,                                       // ldr r0, =USART2
        0x2145,                                       // movs r1, #69
        0x6081,                                       // str r1, [r0, #8] (BRR)
        0x490a,                                       // ldr r1, =UE|TE|RE
        0x60c1,                                       // str r1, [r0, #12]
        0x4c0a,                                       // ldr r4, =delay
        0x3c01,                                       // wait: subs r4, #1
        0xd1fd,                                       // bne wait
        0xa20a,                                       // adr r2, frame
        0x2500 | u16::try_from(frame.len()).unwrap(), // movs r5, #length
        0x7811,                                       // next: ldrb r1, [r2]
        0x6803,                                       // empty: ldr r3, [r0] (SR)
        0x061b,                                       // lsls r3, r3, #24 (TXE into sign)
        0xd5fc,                                       // bpl empty
        0x6041,                                       // str r1, [r0, #4]
        0x3201,                                       // adds r2, #1
        0x3d01,                                       // subs r5, #1
        0xd1f7,                                       // bne next
        0xe7fe,                                       // end: b end
    ]);
    for word in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c, 4_000_000] {
        image.extend(word.to_le_bytes());
    }
    image.extend(frame);
    image
}

/// Asks for a reset of the chip at once.
pub fn resetting() -> Vec<u8> {
    let mut image = image(&[
        0x4801, // ldr r0, =AIRCR
        0x4902, // ldr r1, =VECTKEY | SYSRESETREQ
        0x6001, // str r1, [r0]
        0xe7fe, // b .
    ]);
    for word in [0xe000_ed0cu32, 0x05fa_0004] {
        image.extend(word.to_le_bytes());
    }
    image
}
