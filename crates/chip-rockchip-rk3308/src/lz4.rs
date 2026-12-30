// SPDX-License-Identifier: MIT OR Apache-2.0
//! The LZ4 frame format, as a boot loader unpacks a kernel stored in it.
//! Checksums are not verified.

pub const MAGIC: [u8; 4] = [0x04, 0x22, 0x4d, 0x18];

/// Why a frame that would not fit is refused.
pub const TOO_LARGE: &str = "it unpacks to more than the board's memory holds";

/// The content of the frame at the start of `data`, of at most `limit` bytes.
pub fn frame(data: &[u8], limit: usize) -> Result<Vec<u8>, &'static str> {
    let mut data = data.strip_prefix(&MAGIC).ok_or("not an LZ4 frame")?;
    let [flags, _block_size, ..] = *data else {
        return Err("cut short");
    };
    if flags & 0xc0 != 0x40 {
        return Err("an unknown version");
    }
    // Flags, block size and header checksum, with a content size and a
    // dictionary in between where the flags say so.
    let header = 3 + usize::from(flags >> 3 & 1) * 8 + usize::from(flags & 1) * 4;
    skip(&mut data, header)?;
    let mut out = Vec::new();
    loop {
        let word = skip(&mut data, 4)?;
        let size = u32::from_le_bytes([word[0], word[1], word[2], word[3]]);
        if size == 0 {
            return Ok(out);
        }
        let block = skip(&mut data, (size & 0x7fff_ffff) as usize)?;
        if size >> 31 != 0 {
            append(&mut out, block, limit)?;
        } else {
            unpack(block, &mut out, limit)?;
        }
        if flags & 0x10 != 0 {
            skip(&mut data, 4)?;
        }
    }
}

fn append(out: &mut Vec<u8>, bytes: &[u8], limit: usize) -> Result<(), &'static str> {
    if bytes.len() > limit - out.len() {
        return Err(TOO_LARGE);
    }
    out.extend_from_slice(bytes);
    Ok(())
}

fn skip<'a>(data: &mut &'a [u8], length: usize) -> Result<&'a [u8], &'static str> {
    let (first, rest) = data.split_at_checked(length).ok_or("cut short")?;
    *data = rest;
    Ok(first)
}

/// A length of 15 goes on in the bytes that follow, up to one below 255.
fn length(nibble: u8, data: &mut &[u8]) -> Result<usize, &'static str> {
    let mut length = usize::from(nibble);
    if nibble == 15 {
        loop {
            let more = skip(data, 1)?[0];
            length += usize::from(more);
            if more != 255 {
                break;
            }
        }
    }
    Ok(length)
}

/// One block: literals and copies of what `out` already holds, which may
/// reach into earlier blocks.
fn unpack(mut block: &[u8], out: &mut Vec<u8>, limit: usize) -> Result<(), &'static str> {
    while !block.is_empty() {
        let token = skip(&mut block, 1)?[0];
        let literals = length(token >> 4, &mut block)?;
        append(out, skip(&mut block, literals)?, limit)?;
        if block.is_empty() {
            break;
        }
        let back = skip(&mut block, 2)?;
        let back = usize::from(u16::from_le_bytes([back[0], back[1]]));
        let from = out
            .len()
            .checked_sub(back)
            .filter(|_| back != 0)
            .ok_or("a copy from before the start")?;
        // Four bytes at least; a copy may repeat what it is writing.
        let copied = length(token & 15, &mut block)? + 4;
        if copied > limit - out.len() {
            return Err(TOO_LARGE);
        }
        for at in from..from + copied {
            out.push(out[at]);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The text below, packed by the `lz4` tool: with its content size, and
    /// with block checksums and blocks that depend on one another.
    fn plain() -> Vec<u8> {
        let mut text = Vec::new();
        for i in 1..=6 {
            text.extend(format!("the kernel says hello, hello, hello to the kernel {i}; ").bytes());
        }
        text.extend([0; 40]);
        text.extend(*b"tail");
        text
    }

    const PACKED_1: &[u8] = &[
        0x04, 0x22, 0x4d, 0x18, 0x6c, 0x40, 0x6a, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfd,
        0x4a, 0x00, 0x00, 0x00, 0xf9, 0x07, 0x74, 0x68, 0x65, 0x20, 0x6b, 0x65, 0x72, 0x6e, 0x65,
        0x6c, 0x20, 0x73, 0x61, 0x79, 0x73, 0x20, 0x68, 0x65, 0x6c, 0x6c, 0x6f, 0x2c, 0x07, 0x00,
        0x47, 0x20, 0x74, 0x6f, 0x20, 0x27, 0x00, 0x3f, 0x31, 0x3b, 0x20, 0x35, 0x00, 0x1f, 0x1f,
        0x32, 0x35, 0x00, 0x21, 0x1f, 0x33, 0x35, 0x00, 0x21, 0x1f, 0x34, 0x35, 0x00, 0x21, 0x1f,
        0x35, 0x35, 0x00, 0x21, 0x4f, 0x36, 0x3b, 0x20, 0x00, 0x01, 0x00, 0x13, 0x50, 0x00, 0x74,
        0x61, 0x69, 0x6c, 0x00, 0x00, 0x00, 0x00, 0x61, 0x8f, 0xda, 0x31,
    ];

    const PACKED_2: &[u8] = &[
        0x04, 0x22, 0x4d, 0x18, 0x74, 0x40, 0xbd, 0x4a, 0x00, 0x00, 0x00, 0xf9, 0x07, 0x74, 0x68,
        0x65, 0x20, 0x6b, 0x65, 0x72, 0x6e, 0x65, 0x6c, 0x20, 0x73, 0x61, 0x79, 0x73, 0x20, 0x68,
        0x65, 0x6c, 0x6c, 0x6f, 0x2c, 0x07, 0x00, 0x47, 0x20, 0x74, 0x6f, 0x20, 0x27, 0x00, 0x3f,
        0x31, 0x3b, 0x20, 0x35, 0x00, 0x1f, 0x1f, 0x32, 0x35, 0x00, 0x21, 0x1f, 0x33, 0x35, 0x00,
        0x21, 0x1f, 0x34, 0x35, 0x00, 0x21, 0x1f, 0x35, 0x35, 0x00, 0x21, 0x4f, 0x36, 0x3b, 0x20,
        0x00, 0x01, 0x00, 0x13, 0x50, 0x00, 0x74, 0x61, 0x69, 0x6c, 0x0c, 0x20, 0x56, 0x35, 0x00,
        0x00, 0x00, 0x00, 0x61, 0x8f, 0xda, 0x31,
    ];

    #[test]
    fn frames_of_the_lz4_tool_are_unpacked() {
        assert_eq!(frame(PACKED_1, 1 << 20).unwrap(), plain());
        assert_eq!(frame(PACKED_2, 1 << 20).unwrap(), plain());
    }

    #[test]
    fn a_changed_frame_is_refused_or_unpacked_within_the_limit() {
        sweepersim_mutated_input::Fuzz::new("LZ4")
            .memory(8 << 20)
            .run(&[PACKED_1, PACKED_2], |input| {
                assert!(frame(input, 1 << 20).map_or(0, |out| out.len()) <= 1 << 20);
            });
    }

    #[test]
    fn a_cut_frame_is_refused() {
        assert_eq!(frame(&PACKED_1[..40], 1 << 20), Err("cut short"));
    }

    /// One block of a literal and a copy of it that goes on and on: 1 + 4 +
    /// 15 + 255 * 100 bytes from 107.
    #[test]
    fn a_frame_that_unpacks_to_more_than_fits_is_refused() {
        let mut block = vec![0x1f, b'a', 1, 0];
        block.extend([255; 100]);
        block.push(0);
        let mut frame_ = [&MAGIC[..], &[0x60, 0x40, 0x00]].concat();
        frame_.extend((block.len() as u32).to_le_bytes());
        frame_.extend(&block);
        frame_.extend([0; 4]);
        let whole = 1 + 4 + 15 + 255 * 100;
        assert_eq!(frame(&frame_, whole).map(|out| out.len()), Ok(whole));
        assert_eq!(frame(&frame_, whole - 1), Err(TOO_LARGE));
        // A stored block counts too.
        let mut stored = [&MAGIC[..], &[0x60, 0x40, 0x00]].concat();
        stored.extend((0x8000_0004u32).to_le_bytes());
        stored.extend([b'a', b'b', b'c', b'd', 0, 0, 0, 0]);
        assert_eq!(frame(&stored, 3), Err(TOO_LARGE));
    }
}
