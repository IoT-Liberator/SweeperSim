// SPDX-License-Identifier: Apache-2.0
//! Direct IR paths at the current physics pose. Carrier demodulation is
//! upstream of the GPIOs. Reflected light and automatic gain are unknown.
use crate::{
    dock::{chassis, numbers},
    lidar::Lidar,
    physics::Body,
};
use rapier3d_f64::prelude::{Pose, Rotation, Vector};
use roxmltree::Node;
use std::f64::consts::{PI, TAU};

#[derive(Clone, Debug)]
pub(crate) struct Receivers {
    pub(crate) pins: [[u32; 2]; 3],
    eyes: [Optic; 3],
}

#[derive(Clone, Debug)]
pub(crate) struct Beacon {
    pub(crate) shell_x: f64,
    pub(crate) codes: [u8; 4],
    pub(crate) timing_us: [u32; 4],
    beams: [Optic; 4],
    base: Pose,
    overlap: f64,
}

fn child<'a, 'b>(parent: Node<'a, 'b>, name: &str) -> Result<Node<'a, 'b>, String> {
    parent
        .children()
        .find(|c| c.has_tag_name(("urn:iot-liberator:sim", name)))
        .ok_or_else(|| format!("dock IR: missing {name}"))
}

fn integers<const N: usize>(n: Node<'_, '_>, name: &str) -> Result<[u32; N], String> {
    let a = numbers::<N>(n, name)?;
    let v = a.map(|x| x as u32);
    if v.map(f64::from) != a {
        return Err(format!("dock IR: invalid {name}"));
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
    fn parse(n: Node<'_, '_>) -> Result<Self, String> {
        let [yaw] = numbers(n, "yaw_rad")?;
        let [h] = numbers(n, "fov_rad")?;
        let [v] = numbers(n, "vertical_fov_rad")?;
        let [range] = numbers(n, "range")?;
        if !(0. < h && h <= TAU && 0. < v && v <= PI && range > 0.) {
            return Err(format!(
                "dock IR: invalid aperture or range at {}",
                n.tag_name().name()
            ));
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
    pub(crate) fn parse(model: Node<'_, '_>) -> Result<Self, String> {
        let ir = child(child(model, "sensors")?, "docking_ir_system")?;
        let rx = child(ir, "electrical_channels")?;
        let [l, t, r] = ["front_left", "top", "front_right"].map(|name| child(rx, name));
        let nodes = [l?, t?, r?];
        let [l, t, r] = nodes.map(|n| integers(n, "gpio"));
        let pins = [l?, t?, r?];
        if pins.iter().any(|&[port, pin]| port > 6 || pin > 15) {
            return Err("dock IR: invalid GPIO".into());
        }
        let [l, t, r] = nodes.map(Optic::parse);
        Ok(Self {
            pins,
            eyes: [l?, t?, r?],
        })
    }
}

impl Beacon {
    pub(crate) fn parse(model: Node<'_, '_>, base: Pose, shell_x: f64) -> Result<Self, String> {
        let ir = child(model, "beacon")?;
        let [cell, zero, one, slot] = integers(ir, "timing_us")?;
        if zero == 0 || zero >= one || one >= cell || cell > slot / 8 {
            return Err("dock IR: invalid pulse or frame duration".into());
        }
        let [overlap] = numbers(ir, "centre_overlap")?;
        if overlap < 0. {
            return Err("dock IR: negative overlap".into());
        }
        let [a, b, c, d] =
            ["inner_left", "inner_right", "outer_left", "outer_right"].map(|name| child(ir, name));
        let nodes = [a?, b?, c?, d?];
        let [a, b, c, d] = nodes.map(|n| {
            let [value] = integers(n, "code")?;
            u8::try_from(value).map_err(|_| "dock IR: invalid code".to_string())
        });
        let codes = [a?, b?, c?, d?];
        let [a, b, c, d] = nodes.map(Optic::parse);
        Ok(Self {
            base,
            shell_x,
            overlap,
            codes,
            beams: [a?, b?, c?, d?],
            timing_us: [cell, zero, one, slot],
        })
    }

    /// Absolute oscillator phase is shared by the physics sampler and
    /// the MCU deadlines. Every slot starts with bit seven, MSB first.
    pub(crate) fn timing_ticks(&self) -> [u64; 4] {
        self.timing_us.map(|us| u64::from(us) * (crate::MS / 1000))
    }

    /// Mask bits follow the four transmitter slots. The three masks use
    /// UART order, left / upper / right. Visibility can include several
    /// emitters at once, but only one is transmitting in a given slot.
    pub(crate) fn visible(&self, tick: u64, rx: &Receivers, body: &Body, scene: &Lidar) -> [u8; 3] {
        let relative = self.base.inverse() * chassis(body, self.shell_x);
        std::array::from_fn(|i| {
            let eye = &rx.eyes[i];
            let at = relative * eye.pose;
            let mut mask = 0;
            for (slot, beam) in self.beams.iter().enumerate() {
                // Both central axes are parallel to dock +X. The separating
                // shield clips each near the centre line of the dock.
                let origin = beam.pose.translation;
                if slot < 2 && at.translation.y * origin.y.signum() < -0.5 * self.overlap {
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
pub(crate) fn next_pulse(now: u64, [cell, _, _, slot]: [u64; 4]) -> u64 {
    let phase = now % slot;
    let next = (phase / cell + 1) * cell;
    let at = if next < 8 * cell { next } else { slot };
    now + (at - phase)
}

#[cfg(test)]
mod tests {
    use super::*;
    use roxmltree::Document;

    fn optics(base: Pose) -> (Beacon, Receivers) {
        let rx = Document::parse(include_str!("../../../robots/roborock-s50.sdf")).unwrap();
        let tx = Document::parse(include_str!("../../../docks/roborock-s50.sdf")).unwrap();
        (
            Beacon::parse(tx.root_element().first_element_child().unwrap(), base, crate::robot::active().shell_x).unwrap(),
            Receivers::parse(rx.root_element().first_element_child().unwrap()).unwrap(),
        )
    }

    fn grid(wall: bool) -> Lidar {
        let cells = (0..10000)
            .map(|i| if wall && i % 100 == 16 { '#' } else { '.' })
            .collect::<String>();
        Lidar::new(100, 100, 0.05, &cells, [0.5, 2.5, 0.], 0, [0.; 3]).unwrap()
    }

    #[test]
    fn shield_and_side_sectors_in_the_dock_frame() {
        let scene = grid(false);
        let (tx, rx) = optics(Pose::IDENTITY);
        let sample = |x, y| {
            tx.visible(
                0,
                &rx,
                &Body {
                    pose: [x, y, PI],
                    ..Body::default()
                },
                &scene,
            )
        };
        for x in [0.232, 0.35, 0.60] {
            assert_eq!(sample(x, 0.), [1, 3, 2]);
        }
        // A 15 mm lateral miss exceeds pad tolerance. Give a side cue
        // while there is still room to steer into the final approach.
        assert_eq!(sample(0.35, -0.015), [1, 1, 3]);
        assert_eq!(sample(0.35, 0.015), [3, 2, 2]);
        assert_eq!(sample(0.60, -0.05), [1, 1, 1]);
        assert_eq!(sample(0.60, 0.05), [2, 2, 2]);
        assert_eq!(sample(0.60, -0.2), [4, 4, 4]);
        assert_eq!(sample(0.60, 0.2), [8, 8, 8]);
        let (tx, rx) = optics(Pose::from_parts(
            Vector::new(1., 1., 0.),
            Rotation::from_rotation_z(PI / 2.),
        ));
        assert_eq!(
            tx.visible(
                0,
                &rx,
                &Body {
                    pose: [1., 1.6, -PI / 2.],
                    ..Body::default()
                },
                &scene
            ),
            [1, 3, 2]
        );
    }

    #[test]
    fn both_front_eyes_keep_their_sector_across_small_seated_offsets() {
        let scene = grid(false);
        let (tx, rx) = optics(Pose::IDENTITY);
        let dock = crate::dock::Dock::load(&crate::dock::fixture([0.; 3]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        // Nominal alignment and 8 mm of bumper travel, on either side.
        for x in [0.232, 0.224] {
            for y in [-0.009, 0.009] {
                let body = Body {
                    pose: [x, y, PI],
                    ..Body::default()
                };
                assert!(dock.seated(&body));
                let [left, _, right] = tx.visible(0, &rx, &body, &scene);
                assert_eq!([left, right], [1, 2], "x={x}, y={y}");
            }
        }
    }

    #[test]
    fn occlusion_bearing_distance_and_height_are_independent() {
        let (tx, rx) = optics(Pose::IDENTITY);
        let clear = grid(false);
        let body = Body {
            pose: [0.6, 0., PI],
            ..Body::default()
        };
        assert_eq!(tx.visible(0, &rx, &body, &clear), [1, 3, 2]);
        assert_eq!(tx.visible(0, &rx, &body, &grid(true)), [0; 3]);
        assert_eq!(tx.visible(0, &rx, &Body { z: 0.6, ..body }, &clear), [0; 3]);
        for (x, yaw, masks) in [
            (0.6, 0., [0, 3, 0]),
            (-0.3, 0., [0; 3]),
            (2., PI, [1, 0, 2]),
            (4., PI, [0; 3]),
        ] {
            assert_eq!(
                tx.visible(
                    0,
                    &rx,
                    &Body {
                        pose: [x, 0., yaw],
                        ..body
                    },
                    &clear
                ),
                masks
            );
        }
    }
}
