// SPDX-License-Identifier: MIT OR Apache-2.0
//! The worker program as a host can start it.
use std::path::PathBuf;

/// The worker's program. A copy signed for a test is removed with it.
pub struct Program {
    pub path: PathBuf,
    signed_copy: bool,
}

impl Drop for Program {
    fn drop(&mut self) {
        if self.signed_copy {
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

/// The worker, signed with the entitlement where the host asks for one.
pub fn worker() -> Program {
    let built = PathBuf::from(env!("CARGO_BIN_EXE_sweepersim-hypervisor-worker"));
    if !cfg!(target_os = "macos") {
        return Program {
            path: built,
            signed_copy: false,
        };
    }
    let signed = built.with_file_name(format!(
        "sweepersim-hypervisor-worker-signed-{}",
        std::process::id()
    ));
    std::fs::copy(&built, &signed).unwrap();
    let program = Program {
        path: signed,
        signed_copy: true,
    };
    let entitlements = concat!(env!("CARGO_MANIFEST_DIR"), "/entitlements.plist");
    let ran = std::process::Command::new("codesign")
        .args(["--force", "--sign", "-", "--entitlements", entitlements])
        .arg(&program.path)
        .status()
        .unwrap();
    assert!(ran.success());
    program
}
