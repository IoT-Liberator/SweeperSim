// SPDX-License-Identifier: Apache-2.0
//! What the engine is given for the choices of the settings: what fills each
//! processor slot, and where an emulated Linux finds its ARM emulator.
use crate::{
    catalog::Robot,
    paths::{output, root},
    settings::Settings,
    Places, Result,
};
use std::{collections::BTreeMap, path::PathBuf};
use sweepersim_engine::{
    host::HostSettings,
    session::{ImageArtifacts, SlotId, SlotImage},
};

/// What fills each processor slot of `robot` for the choices of `config`.
pub(crate) fn slots(config: &Settings, robot: &Robot) -> Result<BTreeMap<SlotId, SlotImage>> {
    let motion = robot.processors.iter().find(|p| p.role == "motion");
    let linux = robot
        .processors
        .iter()
        .find(|p| p.role != "motion" && p.role != "neither");
    let library = |path: &PathBuf| SlotImage::RegisterLibrary { path: path.clone() };
    let vendor = |artifacts| SlotImage::Vendor { artifacts };
    let raw = |path: &PathBuf| vendor(ImageArtifacts::Raw(path.clone()));
    let mut slots = BTreeMap::new();
    let mut fill = |slot: &str, image: SlotImage| {
        slots.insert(SlotId(slot.into()), image);
    };
    if config.board() {
        if let Some(p) = linux {
            let image = if config.linux_library {
                library(&config.nav)
            } else if !config.linux_image.as_os_str().is_empty() {
                vendor(ImageArtifacts::FlashImage(config.linux_image.clone()))
            } else {
                // Another kernel than the one of the boot directory.
                let kernel = (!config.kernel.as_os_str().is_empty()
                    && config.kernel != config.boot.join("Image"))
                .then(|| config.kernel.clone());
                vendor(ImageArtifacts::BootDirectory {
                    root: config.boot.clone(),
                    kernel,
                })
            };
            fill(&p.slot, image);
        }
        if let Some(p) = motion {
            let image = if config.flash.as_os_str().is_empty() {
                library(&config.mcu)
            } else {
                raw(&config.flash)
            };
            fill(&p.slot, image);
        }
    } else if config.bench() {
        if let Some(p) = motion {
            fill(&p.slot, raw(&config.flash));
        }
    } else {
        let firmware = |path: &PathBuf| SlotImage::FirmwareLibrary { path: path.clone() };
        if !config.whole.as_os_str().is_empty() {
            fill("all", firmware(&config.whole));
        } else {
            for p in robot.processors.iter().filter(|p| p.role != "neither") {
                let path = if p.role == "motion" {
                    &config.mcu
                } else {
                    &config.nav
                };
                fill(&p.slot, firmware(path));
            }
        }
    }
    Ok(slots)
}

/// Where the emulated Linux finds its ARM emulator and worker.
pub(crate) fn host() -> HostSettings {
    if cfg!(target_os = "macos") {
        return mac_host(crate::places());
    }
    let dir = if cfg!(windows) || output().join("worker").is_dir() {
        output().join("worker")
    } else {
        root().join(".work/unicorn/linux")
    };
    let (unicorn, worker) = if cfg!(windows) {
        ("unicorn.dll", "sweepersim-unicorn-worker.exe")
    } else {
        ("libunicorn.so.2", "sweepersim-unicorn-worker")
    };
    HostSettings {
        unicorn_library: Some(dir.join(unicorn)),
        shim_dir: Some(dir),
        unicorn_worker: Some(output().join(worker)),
    }
}

/// A bundle keeps the emulator and its shims with its libraries. The engine
/// finds the worker itself: by `SWEEPERSIM_UNICORN_WORKER`, else beside the
/// program.
fn mac_host(places: Option<&Places>) -> HostSettings {
    let dir = places.map_or_else(
        || root().join(".work/unicorn/macos"),
        |places| places.libraries.clone(),
    );
    HostSettings {
        unicorn_library: Some(dir.join("libunicorn.2.dylib")),
        shim_dir: Some(dir),
        unicorn_worker: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bundle_keeps_the_emulator_with_its_libraries() {
        let bundle = PathBuf::from("App.app/Contents");
        let host = mac_host(Some(&Places {
            resources: bundle.join("Resources"),
            libraries: bundle.join("Frameworks"),
            recordings: crate::Recordings {
                folder: "recordings".into(),
                keep: crate::Keep::All,
            },
        }));
        let libraries = bundle.join("Frameworks");
        assert_eq!(
            host.unicorn_library,
            Some(libraries.join("libunicorn.2.dylib"))
        );
        assert_eq!(host.shim_dir, Some(libraries));
        assert_eq!(host.unicorn_worker, None);
    }
}
