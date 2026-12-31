// SPDX-License-Identifier: Apache-2.0
//! Direct IR paths at the current physics pose. Carrier demodulation is
//! upstream of the GPIOs. Reflected light and automatic gain are unknown.
use crate::{
    dock::{chassis, numbers},
    physics::Body,
    sensors::lidar::Lidar,
};
use rapier3d_f64::prelude::{Pose, Rotation, Vector};
use roxmltree::Node;
use std::f64::consts::{PI, TAU};
use sweepersim_error::Error;

#[derive(Clone, Debug)]
pub(crate) struct Receivers {
    eyes: [Optic; 3],
}

#[derive(Clone, Debug)]
pub(crate) struct Beacon {
    pub(crate) shell_x: f64,
    pub(crate) codes: [u8; 4],
    /// Cell, zero pulse, one pulse, and the time from one frame's start to the
    /// next.
    pub(crate) timing_us: [u32; 4],
    /// The emitters send their frames at the same time, not one after another.
    pub(crate) together: bool,
    beams: [Optic; 4],
    base: Pose,
    /// How far past the centre line a shield lets each inner beam reach, twice
    /// over; none for a station without one.
    overlap: Option<f64>,
}

fn child<'a, 'b>(parent: Node<'a, 'b>, name: &str) -> Result<Node<'a, 'b>, Error> {
    parent
        .children()
        .find(|c| c.has_tag_name(("urn:iot-liberator:sim", name)))
        .ok_or_else(|| Error::damaged(format!("dock IR: missing {name}")))
}

fn integers<const N: usize>(n: Node<'_, '_>, name: &str) -> Result<[u32; N], Error> {
    let a = numbers::<N>(n, name)?;
    let v = a.map(|x| x as u32);
    if v.map(f64::from) != a {
        return Err(Error::damaged(format!("dock IR: invalid {name}")));
    }
    Ok(v)
}

/// Horizontal and vertical apertures in the optic's local +X frame.
#[derive(Clone, Debug)]
struct Optic {
    pose: Pose,
    azimuth_cos: f64,
    elevation_sin: f64,
    range: f64,
}

impl Optic {
    fn parse(n: Node<'_, '_>) -> Result<Self, Error> {
        let [yaw] = numbers(n, "yaw_rad")?;
        let [h] = numbers(n, "fov_rad")?;
        let [v] = numbers(n, "vertical_fov_rad")?;
        let [range] = numbers(n, "range")?;
        if !(0. < h && h <= TAU && 0. < v && v <= PI && range > 0.) {
            return Err(Error::damaged(format!(
                "dock IR: invalid aperture or range at {}",
                n.tag_name().name()
            )));
        }
        let xyz: [f64; 3] = numbers(n, "position")?;
        Ok(Self {
            pose: Pose::from_parts(xyz.into(), Rotation::from_rotation_z(yaw)),
            azimuth_cos: (h * 0.5).cos(),
            elevation_sin: (v * 0.5).sin(),
            range,
        })
    }

    fn accepts(&self, local: Vector, distance: f64) -> bool {
        distance <= self.range
            && local.x >= local.x.hypot(local.y) * self.azimuth_cos
            && local.z.abs() <= distance * self.elevation_sin
    }
}

impl Receivers {
    pub(crate) fn parse(model: Node<'_, '_>) -> Result<Self, Error> {
        let ir = child(child(model, "sensors")?, "docking_ir_system")?;
        let rx = child(ir, "electrical_channels")?;
        // One for each receiver, in the order of the board's receiver inputs.
        let nodes: Vec<_> = rx.children().filter(Node::is_element).collect();
        let [a, b, c]: [Node; 3] = nodes
            .try_into()
            .map_err(|_| Error::damaged("dock IR: expected three receiver channels"))?;
        let [a, b, c] = [a, b, c].map(Optic::parse);
        Ok(Self { eyes: [a?, b?, c?] })
    }
}

impl Beacon {
    pub(crate) fn parse(model: Node<'_, '_>, base: Pose, shell_x: f64) -> Result<Self, Error> {
        let ir = child(model, "beacon")?;
        let [cell, zero, one, frame] = integers(ir, "timing_us")?;
        if zero == 0 || zero >= one || one >= cell || cell > frame / 8 {
            return Err(Error::damaged("dock IR: invalid pulse or frame duration"));
        }
        let together = match ir.attribute("sends") {
            None | Some("in_turn") => false,
            Some("together") => true,
            Some(other) => {
                return Err(Error::damaged(format!(
                    "dock IR: sends is in_turn or together, not {other}"
                )))
            }
        };
        let overlap = match ir
            .children()
            .any(|n| n.has_tag_name(("urn:iot-liberator:sim", "centre_overlap")))
        {
            true => Some(numbers::<1>(ir, "centre_overlap")?[0]),
            false => None,
        };
        if overlap.is_some_and(|overlap| overlap < 0.) {
            return Err(Error::damaged("dock IR: negative overlap"));
        }
        let [a, b, c, d] =
            ["inner_left", "inner_right", "outer_left", "outer_right"].map(|name| child(ir, name));
        let nodes = [a?, b?, c?, d?];
        let [a, b, c, d] = nodes.map(|n| {
            let [value] = integers(n, "code")?;
            u8::try_from(value).map_err(|_| Error::damaged("dock IR: invalid code"))
        });
        let codes = [a?, b?, c?, d?];
        let [a, b, c, d] = nodes.map(Optic::parse);
        Ok(Self {
            base,
            shell_x,
            overlap,
            codes,
            together,
            beams: [a?, b?, c?, d?],
            timing_us: [cell, zero, one, frame],
        })
    }

    /// Absolute oscillator phase is shared by the physics sampler and
    /// the receivers' deadlines. Every frame starts with bit seven, MSB first.
    pub(crate) fn timing_ticks(&self) -> [u64; 4] {
        self.timing_us
            .map(|us| u64::from(us) * (crate::tick::PER_MS / 1000))
    }

    /// Mask bits follow the four emitters, inner left, inner right, outer left
    /// and outer right; a mask for each receiver, in the board's order. A
    /// receiver may see several emitters at once.
    pub(crate) fn visible(&self, tick: u64, rx: &Receivers, body: &Body, scene: &Lidar) -> [u8; 3] {
        let relative = self.base.inverse() * chassis(body, self.shell_x);
        std::array::from_fn(|i| {
            let eye = &rx.eyes[i];
            let at = relative * eye.pose;
            let mut mask = 0;
            for (slot, beam) in self.beams.iter().enumerate() {
                // A shield between the two inner beams clips each near the
                // centre line of the dock.
                let origin = beam.pose.translation;
                if slot < 2
                    && self.overlap.is_some_and(|overlap| {
                        at.translation.y * origin.y.signum() < -0.5 * overlap
                    })
                {
                    continue;
                }
                let ray = at.translation - origin;
                let d = ray.length();
                if d > 0.
                    && beam.accepts(beam.pose.rotation.inverse() * ray, d)
                    && eye.accepts(at.rotation.inverse() * -ray, d)
                    && scene.ir_clear(
                        tick,
                        (self.base * origin).into(),
                        (self.base * at.translation).into(),
                    )
                {
                    mask |= 1 << slot;
                }
            }
            mask
        })
    }
}

/// Next falling edge of any transmitter, strictly after `now`. Leave
/// the frame gap empty even when it is not an integer number of cells.
pub(crate) fn next_pulse(now: u64, [cell, _, _, frame]: [u64; 4]) -> u64 {
    let phase = now % frame;
    let next = (phase / cell + 1) * cell;
    let at = if next < 8 * cell { next } else { frame };
    now + (at - phase)
}

#[cfg(test)]
mod tests;
