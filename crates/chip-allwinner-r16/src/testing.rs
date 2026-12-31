// SPDX-License-Identifier: MIT OR Apache-2.0
//! Scratch files for tests.

use std::path::PathBuf;

pub struct TempDir(PathBuf);

impl TempDir {
    pub fn new() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let path =
            std::env::temp_dir().join(format!("allwinner-r16-test-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }

    pub fn path(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }

    pub fn file(&self, name: &str, bytes: &[u8]) -> PathBuf {
        let path = self.path(name);
        std::fs::write(&path, bytes).unwrap();
        path
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// A compass as a circuit, with the noise, offset and supply limit of `part`.
pub fn compass(
    name: &str,
    bus: u8,
    address: u8,
    supply: u8,
    seed: u64,
    trim: [i8; 3],
    part: sweepersim_parts::qmc::Characteristics,
) -> sweepersim_worker_link::circuit::Circuit {
    sweepersim_worker_link::circuit::Circuit::new(
        name,
        "qmc",
        &[&format!("TWI{bus}"), &format!("{address:#04x}")],
    )
    .with("supply", format_args!("DLDO{supply}"))
    .with("seed", seed)
    .with_list("trim", &trim)
    .with_list("noise_ut", &part.noise_rms_ut)
    .with("offset_ut", part.offset_limit_ut)
    .with_list("counts_per_ut", &part.counts_per_ut)
    .with_list("self_test_ut", &part.self_test_ut)
    .with("trim_step", part.trim_step)
    .with("self_test_us", part.self_test_us)
    .with("min_mv", part.min_mv)
}
