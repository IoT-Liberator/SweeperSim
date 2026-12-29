// SPDX-License-Identifier: Apache-2.0
//! All lengths are metres. The dock faces +X into the room. Its origin
//! is at floor level in the middle of the back edge, not the robot pose.
pub(crate) mod ir_paths;

use crate::{scene::geometry_files::GroundSpec, physics::Body, sensors::battery, description};
use rapier3d_f64::prelude::{Pose, Rotation, Vector};
use roxmltree::Node;
use std::path::PathBuf;

mod contacts;
mod charging;
mod infrared;
pub(crate) use charging::*;
pub(crate) use contacts::Contact;
pub(crate) use infrared::*;

#[derive(Clone, Debug, PartialEq)]
pub struct Placement {
    pub file: PathBuf,
    pub at: [f64; 3],
}

#[derive(Clone, Debug)]
pub(crate) struct RobotSide {
    pub power: battery::Config,
    pub receivers: crate::dock::ir_paths::Receivers,
    pub pads: [Contact; 2],
    pub pad_size: [f64; 2],
}

#[derive(Clone, Debug)]
pub(crate) struct Block {
    pub pose: Pose,
    pub size: [f64; 3],
    /// `sim:echo` none: a scanner's light does not come back from the piece.
    /// It stops the beam and gives no reading.
    pub dark: bool,
}

#[derive(Clone, Debug)]
pub(crate) struct Dock {
    /// The robot's pads and receivers. None for a model without a charging
    /// description: the station stands as a body it can meet, and nothing
    /// electrical or optical happens.
    pub board: Option<RobotSide>,
    /// None for a station that sends no infrared.
    pub beacon: Option<crate::dock::ir_paths::Beacon>,
    /// The robot's shell centre ahead of its axle.
    shell_x: f64,
    /// Every collision of the station but its plate: what stops the robot's
    /// shell and what the scanner sees. `upright` is the first.
    pub walls: Vec<Block>,
    pub plate: Block,
    pub supply: [f64; 2],
    pilot: Option<Pilot>,
    base: Pose,
    springs: [Contact; 2],
    size: [f64; 2],
    travel: f64,
    min_compression: f64,
    min_overlap_m2: f64,
}

#[derive(Clone, Copy, Debug)]
struct Pilot {
    volts: f64,
    ticks: u64,
}

impl Pilot {
    fn parse(model: Node<'_, '_>, rated_v: f64) -> Result<Option<Self>, String> {
        if !model.children().any(|n| n.has_tag_name(("urn:iot-liberator:sim", "pilot"))) {
            return Ok(None);
        }
        let [volts, ms] = numbers(model, "pilot")?;
        if volts <= 0. || volts >= rated_v || ms <= 0. || ms.fract() != 0. {
            return Err("invalid dock pilot voltage or startup time".into());
        }
        let ticks = (ms as u64).checked_mul(crate::tick::PER_MS).ok_or("dock startup time overflow")?;
        Ok(Some(Self { volts, ticks }))
    }
}

pub(crate) fn numbers<const N: usize>(node: Node<'_, '_>, name: &str) -> Result<[f64; N], String> {
    let bad = || format!("dock {name}: expected {N} finite numbers");
    let child = node
        .children()
        .find(|c| c.is_element() && c.tag_name().name() == name)
        .ok_or_else(bad)?;
    let mut values = child.text().unwrap_or_default().split_whitespace();
    let mut result = [0.; N];
    for n in &mut result {
        *n = values
            .next()
            .and_then(|v| v.parse::<f64>().ok())
            .filter(|v| v.is_finite())
            .ok_or_else(bad)?;
    }
    if values.next().is_some() {
        return Err(bad());
    }
    Ok(result)
}

fn pose([x, y, z, roll, pitch, yaw]: [f64; 6]) -> Pose {
    Pose::from_parts(
        Vector::new(x, y, z),
        Rotation::from_rotation_z(yaw)
            * Rotation::from_rotation_y(pitch)
            * Rotation::from_rotation_x(roll),
    )
}

/// Body.pose is the axle projected onto the SDF floor, not the shell centre.
pub(crate) fn chassis(body: &Body, shell_x: f64) -> Pose {
    let [x, y, yaw] = body.pose;
    pose([x, y, body.z, body.roll, body.pitch, yaw])
        * Pose::translation(shell_x, 0., 0.)
}

impl Dock {
    #[cfg(test)]
    pub fn load(spec: &GroundSpec, world_in_map: Pose) -> Result<Option<Self>, String> {
        Self::load_for(spec, world_in_map, description::s50())
    }

    pub(crate) fn load_for(
        spec: &GroundSpec,
        world_in_map: Pose,
        robot: &description::Robot,
    ) -> Result<Option<Self>, String> {
        let Some(placement) = &spec.dock else {
            return Ok(None);
        };
        // A robot with a station of its own meets that one.
        let text = match robot.station {
            Some(station) => station.into(),
            None => std::fs::read_to_string(&placement.file)
                .map_err(|e| format!("dock {}: {e}", placement.file.display()))?,
        };
        let doc = roxmltree::Document::parse(&text).map_err(|e| format!("dock: {e}"))?;
        let root = doc
            .root_element()
            .children()
            .find(|n| n.has_tag_name("model"))
            .ok_or("dock model missing")?;
        let [x, y, yaw] = placement.at;
        // A two-dimensional scene pose puts the dock on the attachment floor.
        let base = world_in_map.inverse() * pose([x, y, world_in_map.translation.z, 0., 0., yaw]);
        let collisions = || root.descendants().filter(|n| n.has_tag_name("collision"));
        let named = |name| {
            let found = collisions().find(|n| n.attribute("name") == Some(name));
            found.ok_or_else(|| format!("missing dock {name}"))
        };
        let block = |item: Node<'_, '_>| -> Result<Block, String> {
            let shape = item
                .descendants()
                .find(|n| n.has_tag_name("box"))
                .ok_or("expected dock box")?;
            let size = numbers(shape, "size")?;
            if size.iter().any(|&v| v <= 0.) {
                return Err("invalid dock box size".into());
            }
            let echo = item.children().find(|n| n.has_tag_name(("urn:iot-liberator:sim", "echo")));
            let dark = match echo.map(|n| n.text().unwrap_or_default().trim()) {
                None => false,
                Some("none") => true,
                Some(other) => return Err(format!("dock echo: {other}: only none is known")),
            };
            Ok(Block {
                pose: base * pose(numbers(item, "pose")?),
                size,
                dark,
            })
        };
        let mut walls = vec![block(named("upright")?)?];
        let others = collisions().filter(|n| !matches!(n.attribute("name"), Some("upright" | "plate")));
        for item in others {
            walls.push(block(item)?);
        }
        let contacts = contacts(root)?;
        let supply = numbers(root, "supply")?;
        let beacon = root.children().any(|n| n.has_tag_name(("urn:iot-liberator:sim", "beacon")));
        let station = Self {
            base,
            board: robot.charging.clone(),
            beacon: beacon.then(|| crate::dock::ir_paths::Beacon::parse(root, base, robot.shell_x)).transpose()?,
            shell_x: robot.shell_x,
            walls,
            plate: block(named("plate")?)?,
            springs: springs(contacts)?,
            size: numbers(contacts, "size")?,
            travel: numbers::<1>(contacts, "travel")?[0],
            min_compression: numbers::<1>(contacts, "min_compression")?[0],
            min_overlap_m2: numbers::<1>(contacts, "min_overlap_m2")?[0],
            supply,
            pilot: Pilot::parse(root, supply[0])?,
        };
        if station
            .size
            .into_iter()
            .chain(station.supply)
            .chain([
                station.travel,
                station.min_compression,
                station.min_overlap_m2,
            ])
            .any(|x| x <= 0.)
            || station.min_compression > station.travel
            || station.min_overlap_m2 > station.size[0] * station.size[1]
        {
            return Err("invalid dock contact or supply".into());
        }
        Ok(Some(station))
    }

}

/// The `contacts` of a station's model.
fn contacts<'a, 'd>(model: roxmltree::Node<'a, 'd>) -> Result<roxmltree::Node<'a, 'd>, String> {
    Ok(model.children().find(|n| n.tag_name().name() == "contacts").ok_or("missing dock contacts")?)
}

/// Where the two sprung contacts are, from the station's origin.
fn springs(contacts: roxmltree::Node) -> Result<[Contact; 2], String> {
    let spring = |name| {
        let child = contacts.children().find(|c| c.is_element() && c.tag_name().name() == name);
        let parsed = child.and_then(|c| Contact::parse(c.text().unwrap_or_default()));
        parsed.ok_or_else(|| format!("dock {name}: expected x y z, and a yaw for an upright contact"))
    };
    Ok([spring("left")?, spring("right")?])
}

/// How far out from the station's origin a seated robot's two contacts are,
/// from its SDF: at the face of flat springs, and with upright springs pressed
/// half their stroke.
pub(crate) fn contacts_out(description: &str) -> Result<f64, String> {
    let document = roxmltree::Document::parse(description).map_err(|e| format!("dock: {e}"))?;
    let model = document.root_element().children().find(|n| n.has_tag_name("model")).ok_or("dock model missing")?;
    let contacts = contacts(model)?;
    let depth = numbers::<1>(contacts, "travel")?[0] / 2.0;
    let [left, right] = springs(contacts)?;
    Ok((left.pressed_x(depth) + right.pressed_x(depth)) / 2.0)
}

#[cfg(test)]
pub(crate) fn fixture(at: [f64; 3]) -> GroundSpec {
    let file =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/s50/dock.sdf");
    GroundSpec {
        dock: Some(Placement { at, file }),
        ..Default::default()
    }
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod firmware_tests;

