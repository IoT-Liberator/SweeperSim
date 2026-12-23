// SPDX-License-Identifier: Apache-2.0
//! What is put into guest memory before boot: kernel, device tree, initramfs.

use super::*;

pub(super) fn asset(root: &Path, name: &str) -> Result<Vec<u8>, String> {
    std::fs::read(root.join(name)).map_err(|e| format!("cannot read {name}: {e}"))
}

// The old host's own two-instruction diagnostic stub. Never write it into
// guest memory. The diagnostic copy must have it and the boot image must not.
pub(super) const PROBE: usize = 0xc076_c614 - 0xc000_8000;

pub(super) const DIAGNOSTIC_STUB: [u8; 8] = 0xe12f_ff1e_e3e0_0012u64.to_le_bytes();

pub(super) fn check_stock_image(image: &[u8], diagnostic: &[u8]) -> Result<(), String> {
    let end = PROBE + DIAGNOSTIC_STUB.len();
    if image.len() < end || diagnostic.len() != image.len()
        || diagnostic[PROBE..end] != DIAGNOSTIC_STUB
        || image[..PROBE] != diagnostic[..PROBE] || image[end..] != diagnostic[end..]
    {
        return Err("kernel Image does not match the offline sun8i diagnostic build".into());
    }
    if image[PROBE..end] == DIAGNOSTIC_STUB {
        return Err("kernel Image contains the ARISC diagnostic stub; supply the original Image".into());
    }
    Ok(())
}

/// Digest of the exact byte buffer handed to the emulator, including the
/// probe slot. Use the platform SHA-256 implementation on each host.
pub(super) fn image_sha256(image: &[u8]) -> Result<String, String> {
    let len = u32::try_from(image.len()).map_err(|_| "image too large")?;
    let mut digest = [0u8; 32];
    #[cfg(target_os = "macos")]
    {
        extern "C" {
            fn CC_SHA256(data: *const std::ffi::c_void, len: u32, digest: *mut u8) -> *mut u8;
        }
        // SAFETY: input and 32-byte output stay live for the call.
        if unsafe { CC_SHA256(image.as_ptr().cast(), len, digest.as_mut_ptr()) }.is_null() {
            return Err("SHA-256 unavailable".into());
        }
    }
    #[cfg(target_os = "linux")]
    {
        #[link(name = "crypto")]
        extern "C" {
            fn SHA256(data: *const u8, len: usize, digest: *mut u8) -> *mut u8;
        }
        // SAFETY: OpenSSL reads the borrowed slice and writes a 32-byte digest.
        if unsafe { SHA256(image.as_ptr(), len as usize, digest.as_mut_ptr()) }.is_null() {
            return Err("SHA-256 unavailable".into());
        }
    }
    #[cfg(windows)]
    {
        use windows_sys::Win32::Security::Cryptography::{BCryptHash, BCRYPT_SHA256_ALG_HANDLE};
        // Windows 10+ CNG pseudo-handle, unkeyed digest, no allocation.
        let status = unsafe {
            BCryptHash(BCRYPT_SHA256_ALG_HANDLE, std::ptr::null(), 0, image.as_ptr(), len,
                       digest.as_mut_ptr(), digest.len() as u32)
        };
        if status < 0 {
            return Err(format!("BCryptHash SHA-256 failed ({status:#x})"));
        }
    }
    Ok(digest.iter().map(|b| format!("{b:02x}")).collect())
}

pub(super) fn kernel(config: &Config) -> Result<Vec<u8>, String> {
    let image = match &config.kernel {
        Some(path) => std::fs::read(path).map_err(|e| format!("cannot read the Linux image: {e}"))?,
        None => {
            let image = asset(&config.root, "Image")?;
            check_stock_image(&image, &asset(&config.root, "diag.Image")?)?;
            image
        }
    };
    if image.len() < 4 || image.len() > 0x0300_0000 - 0x8000 {
        return Err("invalid ARM Image length".into());
    }
    Ok(image)
}

/// Flattened device tree magic, as the first four bytes of the blob.
pub(super) const DTB_MAGIC: [u8; 4] = [0xd0, 0x0d, 0xfe, 0xed];

/// Write where the initramfs ended up into a device tree blob: the existing
/// `linux,initrd-start` and `linux,initrd-end` properties, one or two cells
/// each, are overwritten. Only the runner knows the length once `/init` has
/// been replaced.
pub(super) fn set_initrd_range(dtb: &mut [u8], start: u32, len: u32) -> Result<(), String> {
    const BEGIN_NODE: u32 = 1;
    const END_NODE: u32 = 2;
    const PROP: u32 = 3;
    const NOP: u32 = 4;
    let bad = || "invalid device tree".to_string();
    let word = |d: &[u8], at: usize| -> Result<u32, String> {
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
        return Err("the device tree needs linux,initrd-start and linux,initrd-end in /chosen (any value)".into());
    }
    Ok(())
}

/// Replace `/init` in an uncompressed newc archive, leaving every other
/// member where it was.
pub(super) fn initramfs(archive: &[u8], script: &[u8]) -> Result<Vec<u8>, String> {
    if script.is_empty() || script.len() > u32::MAX as usize {
        return Err("invalid init script length".into());
    }
    let field = |at: usize| -> Result<usize, String> {
        archive
            .get(at..at + 8)
            .and_then(|digits| std::str::from_utf8(digits).ok())
            .and_then(|digits| usize::from_str_radix(digits, 16).ok())
            .ok_or_else(|| "invalid newc header".to_string())
    };
    let mut offset = 0usize;
    while archive.get(offset..offset + 6) == Some(b"070701".as_slice()) {
        let names = offset + 110;
        let name_end = names + field(offset + 94)?;
        let name = name_end
            .checked_sub(1)
            .and_then(|end| archive.get(names..end))
            .ok_or("truncated newc name")?;
        let data = (name_end + 3) & !3;
        let end = (data + field(offset + 54)? + 3) & !3;
        if name == b"init" || name == b"./init" {
            let rest = archive.get(end..).ok_or("truncated newc member")?;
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
    Err("missing /init in the local newc archive".into())
}

/// The boot script's line that makes the emulated data partition, and what
/// "Map saving" adds after it: the one-digit setting file the vendor's own
/// application writes when the phone app turns the setting on. The vendor
/// services read it when they start, so it has to be there before them.
pub(super) const DATA_MOUNT: &str = "mount -t tmpfs tmpfs /mnt/data";

pub(super) const MAP_SAVING_SEED: &str = "mkdir -p /mnt/data/rockrobo\nprintf '1\\n' >/mnt/data/rockrobo/lab.cfg\n";

/// The boot script with "Map saving" placed on the fresh data partition.
pub(super) fn seed_map_saving(script: &[u8]) -> Result<Vec<u8>, String> {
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
    Err(format!("Map saving: the boot script app/start has no line \"{DATA_MOUNT}\""))
}
