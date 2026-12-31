// SPDX-License-Identifier: Apache-2.0
//! The directories a client's files live in: the one the owner named, and
//! private temporary ones.

use super::fail::{Answer, Fail};
use std::path::{Component, Path, PathBuf};

/// The directory the owner named. Client paths are resolved inside it and
/// never echoed back.
#[derive(Clone)]
pub struct Workspace(Option<PathBuf>);

impl Workspace {
    pub fn new(dir: Option<&str>) -> Result<Self, &'static str> {
        match dir {
            None => Ok(Self(None)),
            Some(dir) => {
                let dir = Path::new(dir)
                    .canonicalize()
                    .map_err(|_| "--workspace is not an existing directory")?;
                if !dir.is_dir() {
                    return Err("--workspace is not an existing directory");
                }
                Ok(Self(Some(dir)))
            }
        }
    }

    pub fn root(&self) -> Answer<&Path> {
        self.0.as_deref().ok_or_else(|| {
            Fail::new("permission_denied", "This server has no workspace.")
                .hint("The owner starts it with --workspace DIR to allow file access inside DIR.")
        })
    }

    pub fn enabled(&self) -> bool {
        self.0.is_some()
    }

    fn relative(&self, name: &str) -> Answer<PathBuf> {
        let root = self.root()?;
        let given = Path::new(name);
        let relative = if given.is_absolute() {
            given.strip_prefix(root).map_err(|_| outside())?
        } else {
            given
        };
        if name.is_empty()
            || !relative
                .components()
                .all(|c| matches!(c, Component::Normal(_) | Component::CurDir))
        {
            return Err(outside());
        }
        Ok(root.join(relative))
    }

    /// An existing file or directory inside the workspace, links resolved.
    pub fn existing(&self, name: &str) -> Answer<PathBuf> {
        let path = self.relative(name)?;
        let real = path.canonicalize().map_err(|_| {
            Fail::new("not_found", "No such file in the workspace.")
                .hint("Paths are relative to the workspace directory; build the artifact first.")
        })?;
        if real.starts_with(self.root()?) {
            Ok(real)
        } else {
            Err(outside())
        }
    }

    /// A file to create or overwrite inside the workspace.
    pub fn target(&self, name: &str) -> Answer<PathBuf> {
        let path = self.relative(name)?;
        let root = self.root()?;
        // Create missing directories one at a time, refusing links out.
        let mut at = root.to_path_buf();
        let parent = path.parent().ok_or_else(outside)?;
        for part in parent
            .strip_prefix(root)
            .map_err(|_| outside())?
            .components()
        {
            at.push(part);
            if std::fs::symlink_metadata(&at).is_err() {
                std::fs::create_dir(&at)
                    .map_err(|_| Fail::new("io_error", "Cannot create the directory."))?;
            }
            if !at
                .canonicalize()
                .is_ok_and(|real| real.starts_with(root) && real.is_dir())
            {
                return Err(outside());
            }
        }
        if std::fs::symlink_metadata(&path).is_ok_and(|m| !m.is_file()) {
            return Err(outside());
        }
        Ok(path)
    }
}

fn outside() -> Fail {
    Fail::new("permission_denied", "The path is not inside the workspace.")
        .hint("Use a plain relative path below the workspace directory.")
}

/// A private directory removed when dropped.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new() -> std::io::Result<Self> {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos());
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path =
            std::env::temp_dir().join(format!("sweepersim-mcp-{}-{nanos}-{n}", std::process::id()));
        #[cfg_attr(not(unix), allow(unused_mut))]
        let mut builder = std::fs::DirBuilder::new();
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        builder.create(&path)?;
        Ok(Self(path.canonicalize()?))
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}
