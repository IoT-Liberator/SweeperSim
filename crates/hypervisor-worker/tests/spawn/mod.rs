// SPDX-License-Identifier: Apache-2.0
//! The worker program as a host can start it.

/// The worker, signed with the entitlement where the host asks for one.
pub fn worker() -> std::path::PathBuf {
    let built = std::path::PathBuf::from(env!("CARGO_BIN_EXE_sweepersim-hypervisor-worker"));
    if !cfg!(target_os = "macos") {
        return built;
    }
    let signed = built.with_file_name(format!(
        "sweepersim-hypervisor-worker-signed-{}",
        std::process::id()
    ));
    std::fs::copy(&built, &signed).unwrap();
    let entitlements = concat!(env!("CARGO_MANIFEST_DIR"), "/entitlements.plist");
    let ran = std::process::Command::new("codesign")
        .args(["--force", "--sign", "-", "--entitlements", entitlements])
        .arg(&signed)
        .status()
        .unwrap();
    assert!(ran.success());
    signed
}
