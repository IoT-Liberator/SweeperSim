// SPDX-License-Identifier: Apache-2.0
//! What is put into guest memory before boot: kernel, device tree, initramfs.

use super::*;
use sweepersim_error::{Context, Error};

pub(super) fn asset(root: &Path, name: &str) -> Result<Vec<u8>, Error> {
    std::fs::read(root.join(name)).context(format!("cannot read {name}"))
}

// A two-instruction diagnostic stub that skips the power coprocessor's
// initialisation. Never boot an Image that carries it.
pub(super) const PROBE: usize = 0xc076_c614 - 0xc000_8000;

pub(super) const DIAGNOSTIC_STUB: [u8; 8] = 0xe12f_ff1e_e3e0_0012u64.to_le_bytes();

pub(super) fn check_stock_image(image: &[u8]) -> Result<(), Error> {
    let Some(slot) = image.get(PROBE..PROBE + DIAGNOSTIC_STUB.len()) else {
        return Err(Error::fault(
            "kernel Image is too short to be the sun8i build",
        ));
    };
    if slot == DIAGNOSTIC_STUB {
        return Err(Error::fault(
            "kernel Image contains the ARISC diagnostic stub; supply the original Image",
        ));
    }
    Ok(())
}

/// Digest of the exact byte buffer handed to the emulator, including the
/// probe slot.
pub(super) fn image_sha256(image: &[u8]) -> String {
    sha256(image).iter().map(|b| format!("{b:02x}")).collect()
}

/// SHA-256 as FIPS 180-4 defines it.
fn sha256(data: &[u8]) -> [u8; 32] {
    #[rustfmt::skip]
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
        0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
        0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
        0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut state: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut compress = |block: &[u8]| {
        let mut w = [0u32; 64];
        for (word, bytes) in w.iter_mut().zip(block.chunks_exact(4)) {
            *word = u32::from_be_bytes(bytes.try_into().expect("four bytes"));
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut h] = state;
        for (k, w) in K.iter().zip(w) {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let t1 = h
                .wrapping_add(s1)
                .wrapping_add((e & f) ^ (!e & g))
                .wrapping_add(*k)
                .wrapping_add(w);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let t2 = s0.wrapping_add((a & b) ^ (a & c) ^ (b & c));
            (a, b, c, d, e, f, g, h) = (t1.wrapping_add(t2), a, b, c, d.wrapping_add(t1), e, f, g);
        }
        for (sum, add) in state.iter_mut().zip([a, b, c, d, e, f, g, h]) {
            *sum = sum.wrapping_add(add);
        }
    };
    let blocks = data.chunks_exact(64);
    let rest = blocks.remainder();
    blocks.for_each(&mut compress);
    // The rest, a one bit, zeros and the length in bits fill one or two blocks.
    let mut tail = [0u8; 128];
    tail[..rest.len()].copy_from_slice(rest);
    tail[rest.len()] = 0x80;
    let end = if rest.len() < 56 { 64 } else { 128 };
    tail[end - 8..end].copy_from_slice(&(data.len() as u64 * 8).to_be_bytes());
    tail[..end].chunks_exact(64).for_each(&mut compress);
    let mut digest = [0u8; 32];
    for (bytes, word) in digest.chunks_exact_mut(4).zip(state) {
        bytes.copy_from_slice(&word.to_be_bytes());
    }
    digest
}

pub(super) fn kernel(config: &Config) -> Result<Vec<u8>, Error> {
    let BootSource::Directory(root) = &config.boot else {
        return Err(Error::fault("the kernel of an flash image is read from it"));
    };
    let image = match &config.kernel {
        Some(path) => std::fs::read(path).context("cannot read the Linux image")?,
        None => {
            let image = asset(root, "Image")?;
            check_stock_image(&image)?;
            image
        }
    };
    if image.len() < 4 || image.len() > 0x0300_0000 - 0x8000 {
        return Err(Error::fault("invalid ARM Image length"));
    }
    Ok(image)
}

/// Flattened device tree magic, as the first four bytes of the blob.
pub(super) const DTB_MAGIC: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];

/// Write where the initramfs ended up into a device tree blob: the existing
/// `linux,initrd-start` and `linux,initrd-end` properties, one or two cells
/// each, are overwritten. Only the runner knows the length once `/init` has
/// been replaced.
pub(super) fn set_initrd_range(dtb: &mut [u8], start: u32, len: u32) -> Result<(), Error> {
    const BEGIN_NODE: u32 = 1;
    const END_NODE: u32 = 2;
    const PROP: u32 = 3;
    const NOP: u32 = 4;
    let bad = || Error::fault("invalid device tree");
    let word = |d: &[u8], at: usize| -> Result<u32, Error> {
        let bytes = d.get(at..at + 4).ok_or_else(bad)?;
        Ok(u32::from_be_bytes(bytes.try_into().expect("four bytes")))
    };
    let mut at = word(dtb, 8)? as usize;
    let strings = word(dtb, 12)? as usize;
    let mut written = 0;
    loop {
        let token = word(dtb, at)?;
        at += 4;
        match token {
            BEGIN_NODE => {
                let name = dtb.get(at..).ok_or_else(bad)?;
                let end = name.iter().position(|&b| b == 0).ok_or_else(bad)?;
                at += (end + 4) & !3;
            }
            END_NODE | NOP => {}
            PROP => {
                let size = word(dtb, at)? as usize;
                let offset = strings + word(dtb, at + 4)? as usize;
                let data = at + 8;
                let name = dtb.get(offset..).ok_or_else(bad)?;
                let end = name.iter().position(|&b| b == 0).ok_or_else(bad)?;
                let value = match &name[..end] {
                    b"linux,initrd-start" => Some(start),
                    b"linux,initrd-end" => Some(start.checked_add(len).ok_or_else(bad)?),
                    _ => None,
                };
                if let Some(value) = value {
                    let target = dtb.get_mut(data..data + size).ok_or_else(bad)?;
                    match size {
                        4 => target.copy_from_slice(&value.to_be_bytes()),
                        8 => target.copy_from_slice(&u64::from(value).to_be_bytes()),
                        _ => return Err(bad()),
                    }
                    written += 1;
                }
                at = data + ((size + 3) & !3);
            }
            _ => break,
        }
    }
    if written != 2 {
        return Err(Error::fault(
            "the device tree needs linux,initrd-start and linux,initrd-end in /chosen (any value)",
        ));
    }
    Ok(())
}

/// Replace `/init` in an uncompressed newc archive, leaving every other
/// member where it was.
pub(super) fn initramfs(archive: &[u8], script: &[u8]) -> Result<Vec<u8>, Error> {
    if script.is_empty() || script.len() > u32::MAX as usize {
        return Err(Error::fault("invalid init script length"));
    }
    let field = |at: usize| -> Result<usize, Error> {
        archive
            .get(at..at + 8)
            .and_then(|digits| std::str::from_utf8(digits).ok())
            .and_then(|digits| usize::from_str_radix(digits, 16).ok())
            .ok_or_else(|| Error::fault("invalid newc header"))
    };
    let mut offset = 0usize;
    while archive.get(offset..offset + 6) == Some(b"070701".as_slice()) {
        let names = offset + 110;
        let name_end = names + field(offset + 94)?;
        let name = name_end
            .checked_sub(1)
            .and_then(|end| archive.get(names..end))
            .ok_or_else(|| Error::fault("truncated newc name"))?;
        let data = (name_end + 3) & !3;
        let end = (data + field(offset + 54)? + 3) & !3;
        if name == b"init" || name == b"./init" {
            let rest = archive
                .get(end..)
                .ok_or_else(|| Error::fault("truncated newc member"))?;
            let mut result = Vec::with_capacity(data + script.len() + 3 + rest.len());
            result.extend_from_slice(&archive[..data]);
            result[offset + 54..offset + 62]
                .copy_from_slice(format!("{:08x}", script.len()).as_bytes());
            result.extend_from_slice(script);
            result.resize((result.len() + 3) & !3, 0);
            result.extend_from_slice(rest);
            return Ok(result);
        }
        if name == b"TRAILER!!!" {
            break;
        }
        offset = end;
    }
    Err(Error::fault("missing /init in the local newc archive"))
}

/// The boot script's line that makes the emulated data partition, and what
/// "Map saving" adds after it: the one-digit setting file the vendor's own
/// application writes when the phone app turns the setting on. The vendor
/// services read it when they start, so it has to be there before them.
pub(super) const DATA_MOUNT: &str = "mount -t tmpfs tmpfs /mnt/data";

pub(super) const MAP_SAVING_SEED: &str =
    "mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\n";

/// The boot script with "Map saving" placed on the fresh data partition.
pub(super) fn seed_map_saving(script: &[u8]) -> Result<Vec<u8>, Error> {
    let text = String::from_utf8_lossy(script);
    let mut at = 0;
    for line in text.split_inclusive('\n') {
        at += line.len();
        if line.trim() == DATA_MOUNT && line.ends_with('\n') {
            let mut seeded = script[..at].to_vec();
            seeded.extend_from_slice(MAP_SAVING_SEED.as_bytes());
            seeded.extend_from_slice(&script[at..]);
            return Ok(seeded);
        }
    }
    Err(Error::fault(format!(
        "Map saving: the boot script app/start has no line \"{DATA_MOUNT}\""
    )))
}

/// The boot image of a directory with a kernel and its parts.
pub(super) fn prepare_directory(config: &Config, root: &Path) -> Result<BootImage, Error> {
    let image = kernel(config)?;
    let mut params = asset(root, "params")?;
    if !(52..0x7f00).contains(&params.len()) {
        return Err(Error::fault("invalid boot parameter block"));
    }
    let fex = asset(root, "fex.bin")?;
    if fex.len() > 0x0800_0000 - 0x0300_0000 {
        return Err(Error::fault("invalid FEX length"));
    }
    let mut script = asset(root, "app/start")?;
    if config.map_saving {
        script = seed_map_saving(&script)?;
    }
    let initrd = initramfs(&asset(root, "flat.cpio")?, &script)?;
    if initrd.len() > RAM_SIZE - 0x0800_0000 {
        return Err(Error::fault("initramfs does not fit in RAM"));
    }
    if params.starts_with(&DTB_MAGIC) {
        set_initrd_range(&mut params, RAM + 0x0800_0000, initrd.len() as u32)?;
    } else {
        params[48..52].copy_from_slice(&(initrd.len() as u32).to_le_bytes());
    }
    Ok(BootImage {
        kernel_offset: 0x8000,
        kernel: image,
        loads: vec![(0x100, params), (0x0300_0000, fex), (0x0800_0000, initrd)],
        r2: RAM + 0x100,
    })
}

#[cfg(test)]
mod tests;
