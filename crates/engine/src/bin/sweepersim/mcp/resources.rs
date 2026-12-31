// SPDX-License-Identifier: Apache-2.0
//! What the server offers without a repository: documents, C headers, robot
//! descriptions and a starter crate.

macro_rules! text {
    ($path:literal) => {
        include_str!(concat!("../../../../../../", $path))
    };
}

#[derive(Clone, Copy)]
pub struct Resource {
    pub uri: &'static str,
    pub name: &'static str,
    pub description: &'static str,
    pub mime: &'static str,
    pub text: &'static str,
}

macro_rules! resource {
    ($uri:literal, $name:literal, $mime:literal, $description:literal, $text:expr) => {
        Resource {
            uri: $uri,
            name: $name,
            mime: $mime,
            description: $description,
            text: $text,
        }
    };
}

pub const RESOURCES: &[Resource] = &all_resources();

/// Everything but the robot descriptions and their stations.
const COMMON: &[Resource] = &[
    resource!("sweepersim://guide", "User guide", "text/markdown", "Start here: workflow, every tool, limits and errors.", text!("docs/mcp.md")),
    resource!("sweepersim://linux-boot", "Booting your own Linux", "text/markdown", "Boot directory, entry state, memory map, timer and devices of the emulated R16; what a kernel must satisfy.", text!("docs/linux-boot.md")),
    resource!("sweepersim://firmware-interface", "Firmware interface", "text/markdown", "The contract of a firmware library: what it exports, what a step is given and sets, ports, refusals.", text!("docs/firmware-interface.md")),
    resource!("sweepersim://abi/sweepersim_firmware.h", "Firmware C header", "text/x-c", "The function a firmware library exports, what it is given and what it sets.", text!("crates/firmware/include/sweepersim_firmware.h")),
    resource!("sweepersim://abi/sweepersim_registers.h", "Register library C header", "text/x-c", "The four functions of a register library, which drives an emulated chip's registers in place of its firmware.", text!("crates/firmware/include/sweepersim_registers.h")),
    resource!("sweepersim://firmware-names", "Firmware names", "text/markdown", "Every figure, input and output a robot can list, with unit, sign and range.", text!("docs/firmware-names.md")),
    resource!("sweepersim://example/src/lib.rs", "Example firmware", "text/x-rust", "The smallest useful firmware: the whole robot in one library, any robot.", text!("examples/minimal-universal/src/lib.rs")),
    resource!("sweepersim://example/minimal.c", "Example firmware in C", "text/x-c", "The same firmware in C.", text!("examples/minimal-universal/minimal.c")),
];

const STATIONS: usize = {
    let (mut count, mut r) = (0, 0);
    while r < sweepersim_robot_catalog::ROBOTS.len() {
        count += sweepersim_robot_catalog::ROBOTS[r].station.is_some() as usize;
        r += 1;
    }
    count
};

const COUNT: usize = COMMON.len() + sweepersim_robot_catalog::ROBOTS.len() + STATIONS;

/// [`COMMON`], one description per robot, then the stations.
const fn all_resources() -> [Resource; COUNT] {
    let mut all = [COMMON[0]; COUNT];
    let mut i = 0;
    while i < COMMON.len() {
        all[i] = COMMON[i];
        i += 1;
    }
    let mut r = 0;
    while r < sweepersim_robot_catalog::ROBOTS.len() {
        let robot = &sweepersim_robot_catalog::ROBOTS[r];
        all[i + r] = Resource {
            uri: robot.resource_uri,
            name: robot.resource_name,
            mime: "application/xml",
            description: "Geometry, dynamics, sensor placement and processors.",
            text: robot.sdf,
        };
        r += 1;
    }
    let (mut at, mut r) = (i + r, 0);
    while r < sweepersim_robot_catalog::ROBOTS.len() {
        if let Some(station) = sweepersim_robot_catalog::ROBOTS[r].station {
            all[at] = Resource {
                uri: station.resource_uri,
                name: station.resource_name,
                mime: "application/xml",
                description: "Geometry of the charging dock.",
                text: station.sdf,
            };
            at += 1;
        }
        r += 1;
    }
    all
}

const TEMPLATE_CARGO: &str = r#"[package]
name = "my-firmware"
version = "0.1.0"
edition = "2021"

[lib]
crate-type = ["cdylib"]

[dependencies]
# The interface, copied beside this crate.
sweepersim-firmware = { path = "crates/firmware" }

[profile.release]
debug = true

# Keep this crate out of any surrounding workspace.
[workspace]
exclude = ["crates"]
"#;

/// The starter crate `firmware_template` writes: the minimal example, the
/// same in C, and a copy of the interface.
pub const TEMPLATE: &[(&str, &str)] = &[
    ("Cargo.toml", TEMPLATE_CARGO),
    ("src/lib.rs", text!("examples/minimal-universal/src/lib.rs")),
    ("minimal.c", text!("examples/minimal-universal/minimal.c")),
    (
        "crates/firmware/Cargo.toml",
        text!("crates/firmware/Cargo.toml"),
    ),
    (
        "crates/firmware/src/lib.rs",
        text!("crates/firmware/src/lib.rs"),
    ),
    (
        "crates/firmware/src/c.rs",
        text!("crates/firmware/src/c.rs"),
    ),
    (
        "crates/firmware/src/recording/mod.rs",
        text!("crates/firmware/src/recording/mod.rs"),
    ),
    (
        "crates/firmware/src/recording/replay.rs",
        text!("crates/firmware/src/recording/replay.rs"),
    ),
    (
        "crates/firmware/src/recording/write.rs",
        text!("crates/firmware/src/recording/write.rs"),
    ),
    (
        "crates/firmware/src/registers.rs",
        text!("crates/firmware/src/registers.rs"),
    ),
    (
        "crates/firmware/include/sweepersim_firmware.h",
        text!("crates/firmware/include/sweepersim_firmware.h"),
    ),
    (
        "crates/firmware/include/sweepersim_registers.h",
        text!("crates/firmware/include/sweepersim_registers.h"),
    ),
];

#[cfg(test)]
mod tests {
    use super::TEMPLATE;

    /// A file of the template that refers to a header of the interface has it.
    #[test]
    fn the_template_holds_every_header_it_names() {
        for (name, text) in TEMPLATE {
            for header in ["sweepersim_firmware.h", "sweepersim_registers.h"] {
                let path = format!("crates/firmware/include/{header}");
                assert!(
                    !text.contains(header) || TEMPLATE.iter().any(|(n, _)| *n == path),
                    "{name} names {header}"
                );
            }
        }
    }
}
