// SPDX-License-Identifier: Apache-2.0
//! What a client registers to fill a processor's slot, and the digest that
//! tells one build from another.

use super::fail::{Answer, Fail};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use sweepersim_engine::encoding::{fnv1a64, fnv1a64_continued, FNV1A64_EMPTY};

pub fn digest(bytes: &[u8]) -> String {
    format!("fnv1a64:{:016x}", fnv1a64(bytes))
}

/// [`digest`] of a file too large to hold in memory.
fn file_digest(path: &Path) -> std::io::Result<String> {
    use std::io::Read;
    let mut file = std::fs::File::open(path)?;
    let mut block = vec![0u8; 1 << 20];
    let mut hash = FNV1A64_EMPTY;
    loop {
        let n = file.read(&mut block)?;
        if n == 0 {
            return Ok(format!("fnv1a64:{hash:016x}"));
        }
        hash = fnv1a64_continued(hash, &block[..n]);
    }
}

pub const KINDS: [&str; 4] = [
    "firmware_library",
    "register_library",
    "mcu_image",
    "linux_boot",
];

#[derive(Clone)]
pub struct Artifact {
    pub kind: &'static str,
    /// Where the current build is; read again at every session.
    pub path: PathBuf,
    pub kernel: Option<PathBuf>,
    /// A `linux_boot` kernel that a chip boots directly: its device tree and,
    /// optionally, its initial RAM disk. `path` is then the kernel.
    pub tree: Option<PathBuf>,
    pub initrd: Option<PathBuf>,
    pub origin: &'static str,
}

impl Artifact {
    /// A `linux_boot` artifact that is one file: a flash image. It is never
    /// copied: the robot reads and writes the registered file.
    fn is_flash_image(&self) -> bool {
        self.kind == "linux_boot" && self.kernel.is_none() && self.tree.is_none()
    }

    /// This artifact with its files copied under `dir`, so that a rebuild
    /// cannot change what a batch runs. A flash image stays where it is.
    pub fn pin(&self, dir: &Path, id: &str) -> Answer<Artifact> {
        let unreadable = || {
            Fail::new(
                "not_found",
                format!("The registered artifact {id} can no longer be read."),
            )
            .hint("Rebuild it at the registered path, or register it again.")
        };
        let mut pinned = self.clone();
        if self.is_flash_image() {
            return Ok(pinned);
        }
        if self.tree.is_some() {
            let copy = |file: &Path, name: &str| {
                let to = dir.join(format!("{id}.{name}"));
                std::fs::copy(file, &to)
                    .map_err(|_| unreadable())
                    .map(|_| to)
            };
            pinned.path = copy(&self.path, "kernel")?;
            pinned.tree = self.tree.as_deref().map(|f| copy(f, "dtb")).transpose()?;
            pinned.initrd = self
                .initrd
                .as_deref()
                .map(|f| copy(f, "initrd"))
                .transpose()?;
        } else if self.kind == "linux_boot" {
            let kernel = self.kernel.as_ref().ok_or_else(unreadable)?;
            pinned.path = dir.join(id);
            copy_tree(&self.path, &pinned.path, 0).map_err(|_| unreadable())?;
            let copy = dir.join(format!("{id}.kernel"));
            std::fs::copy(kernel, &copy).map_err(|_| unreadable())?;
            pinned.kernel = Some(copy);
        } else {
            let extension = self
                .path
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("bin");
            pinned.path = dir.join(format!("{id}.{extension}"));
            std::fs::copy(&self.path, &pinned.path).map_err(|_| unreadable())?;
        }
        Ok(pinned)
    }

    /// A client's identity file is refused also when it appears after
    /// registration.
    fn refuse_identity(&self, file: &Path) -> Answer<()> {
        if self.origin == "client" && file.symlink_metadata().is_ok() {
            return Err(Fail::new(
                "permission_denied",
                "Device identity files are not accepted; remove sid16.bin.",
            ));
        }
        Ok(())
    }

    /// Copy the current build into the session's directory, so that a
    /// rebuild cannot change a running session, and describe it.
    pub fn snapshot(&self, dir: &Path, slot: &str) -> Answer<(Value, String)> {
        let unreadable = || {
            Fail::new(
                "not_found",
                format!("The registered {slot} artifact can no longer be read."),
            )
            .hint("Rebuild it at the registered path, or register it again.")
        };
        if self.is_flash_image() {
            // The board reads a sid16.bin beside the image.
            self.refuse_identity(&self.path.with_file_name("sid16.bin"))?;
            let digest = file_digest(&self.path).map_err(|_| unreadable())?;
            return Ok((json!({"kind":self.kind,"path":self.path}), digest));
        }
        if let Some(tree) = &self.tree {
            let mut all = std::fs::read(&self.path).map_err(|_| unreadable())?;
            let mut files = serde_json::json!({"kind":self.kind,"path":self.path,"tree":tree});
            all.extend(std::fs::read(tree).map_err(|_| unreadable())?);
            if let Some(initrd) = &self.initrd {
                all.extend(std::fs::read(initrd).map_err(|_| unreadable())?);
                files["initrd"] = serde_json::json!(initrd);
            }
            return Ok((files, digest(&all)));
        }
        if self.kind == "linux_boot" {
            self.refuse_identity(&self.path.join("sid16.bin"))?;
            let kernel = self.kernel.as_ref().ok_or_else(unreadable)?;
            let digest = digest(&std::fs::read(kernel).map_err(|_| unreadable())?);
            return Ok((
                json!({"kind":self.kind,"path":self.path,"kernel":kernel}),
                digest,
            ));
        }
        let bytes = std::fs::read(&self.path).map_err(|_| unreadable())?;
        let extension = self
            .path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("bin");
        let copy = dir.join(format!("{slot}-artifact.{extension}"));
        std::fs::write(&copy, &bytes)
            .map_err(|_| Fail::new("io_error", "Cannot write the session directory."))?;
        Ok((json!({"kind":self.kind,"path":copy}), digest(&bytes)))
    }
}

/// A boot directory, without device identity files.
fn copy_tree(from: &Path, to: &Path, depth: u8) -> std::io::Result<()> {
    std::fs::create_dir(to)?;
    for entry in std::fs::read_dir(from)? {
        let entry = entry?;
        let (path, name) = (entry.path(), entry.file_name());
        if name == "sid16.bin" {
            continue;
        }
        if path.is_dir() {
            if depth < 8 && !entry.file_type()?.is_symlink() {
                copy_tree(&path, &to.join(name), depth + 1)?;
            }
        } else {
            std::fs::copy(&path, to.join(name))?;
        }
    }
    Ok(())
}

pub fn valid_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 48
        && id
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || matches!(b, b'_' | b'-'))
}
