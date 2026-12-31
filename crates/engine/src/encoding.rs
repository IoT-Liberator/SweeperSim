// SPDX-License-Identifier: Apache-2.0
//! Base64 and FNV-1a 64, as the engine and its programs write them.

/// Standard base64 with padding.
pub fn base64(bytes: &[u8]) -> String {
    const DIGITS: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut text = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        let byte = |i: usize| u32::from(chunk.get(i).copied().unwrap_or(0));
        let n = byte(0) << 16 | byte(1) << 8 | byte(2);
        for i in 0..4 {
            text.push(if i <= chunk.len() {
                DIGITS[(n >> (18 - 6 * i)) as usize & 63] as char
            } else {
                '='
            });
        }
    }
    text
}

/// The hash of no bytes, where [`fnv1a64_continued`] starts.
pub const FNV1A64_EMPTY: u64 = 0xcbf2_9ce4_8422_2325;

/// FNV-1a 64, the identity of files named in a recording. Not a security hash.
pub fn fnv1a64(bytes: &[u8]) -> u64 {
    fnv1a64_continued(FNV1A64_EMPTY, bytes)
}

/// The hash of what gave `hash`, followed by `bytes`.
pub fn fnv1a64_continued(hash: u64, bytes: &[u8]) -> u64 {
    bytes.iter().fold(hash, |h, b| {
        (h ^ u64::from(*b)).wrapping_mul(0x100_0000_01b3)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_is_the_standard_alphabet_with_padding() {
        let cases = [
            ("", ""),
            ("f", "Zg=="),
            ("fo", "Zm8="),
            ("foo", "Zm9v"),
            ("foobar", "Zm9vYmFy"),
        ];
        for (plain, coded) in cases {
            assert_eq!(base64(plain.as_bytes()), coded);
        }
        assert_eq!(base64(&[0xfb, 0xff, 0xbf]), "+/+/");
    }

    #[test]
    fn fnv1a64_is_the_published_hash_in_one_piece_or_several() {
        assert_eq!(fnv1a64(b""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a64(b"foobar"), 0x8594_4171_f739_67e8);
        assert_eq!(
            fnv1a64_continued(fnv1a64(b"foo"), b"bar"),
            fnv1a64(b"foobar")
        );
    }
}
