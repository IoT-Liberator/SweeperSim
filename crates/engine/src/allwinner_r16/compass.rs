// SPDX-License-Identifier: Apache-2.0
//! Uniform world field in scene coordinates (+Z up), in microtesla.
//! Only the latest committed physics observation reaches the AP worker.
//! The field is uniform, so a sensor's translation cancels out.

use crate::robot::{rotation, Model};
use crate::scene::grid_boxes::MagneticField;
use sweepersim_worker_link::proto::InitRequest;

type Matrix = [[f64; 3]; 3];
type Vector = [f64; 3];

/// Resolve once, so the guest, banner and recording all use the same value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct WorldField {
    pub value: MagneticField,
    pub source: &'static str,
}

impl WorldField {
    pub fn resolve(scene: &str, option: Option<MagneticField>) -> Result<Self, String> {
        let (_, extras) = crate::scene::geometry_files::SceneExtras::split(scene)?;
        Ok(if let Some(value) = option {
            Self {
                value,
                source: "option",
            }
        } else if let Some(value) = extras.magnetic_field_ut {
            Self {
                value,
                source: "scene",
            }
        } else {
            // Generic, unmeasured field. Independent of the selected robot.
            Self {
                value: MagneticField([20.0, 0.0, -44.0]),
                source: "default",
            }
        })
    }

    pub fn banner(self) -> String {
        let note = if self.source == "default" {
            " (unmeasured)"
        } else {
            ""
        };
        format!(
            "MAGNETIC_FIELD_UT {} source={}{}",
            self.value, self.source, note
        )
    }

    pub fn header(self) -> Vec<(String, String)> {
        vec![
            ("magnetic_field_ut".into(), self.value.to_string()),
            ("magnetic_field_source".into(), self.source.into()),
        ]
    }
}

pub(super) struct Compass {
    pub world: WorldField,
    /// The sensors' names, in slot order.
    pub names: Vec<String>,
    mounts: [Option<Matrix>; 2],
    pub fields: [[u64; 3]; 2],
}

/// Given the frame-to-parent matrix, express a parent vector in that frame.
fn local(r: &Matrix, [x, y, z]: Vector) -> Vector {
    std::array::from_fn(|i| r[0][i] * x + r[1][i] * y + r[2][i] * z)
}

impl Compass {
    pub fn new(model: &Model, init: &mut InitRequest, world: WorldField) -> Result<Self, String> {
        let mut compass = Self {
            world,
            names: Vec::new(),
            mounts: [None; 2],
            fields: [[0; 3]; 2],
        };
        let parts = model.sensors.iter().filter_map(|s| s.qmc.map(|q| (s, q)));
        for (i, (sensor, part)) in parts.enumerate() {
            if i >= compass.mounts.len() || init.compass_addr.contains(&part.address) {
                return Err(
                    "R16 expects at most two QMC chips with distinct TWI1 addresses".into(),
                );
            }
            if model.links[sensor.link].name != "chassis" {
                return Err("the R16 compass must be mounted on the chassis".into());
            }
            init.compass_addr[i] = part.address;
            init.compass_seed[i] = part.seed;
            init.compass_trim[i] = part.trim;
            init.compass_params[i] = sweepersim_worker_link::proto::CompassParams {
                noise_ut_bits: part.noise_rms_ut.map(f64::to_bits),
                offset_ut_bits: part.offset_limit_ut.to_bits(),
                gains_bits: part.counts_per_ut.map(f64::to_bits),
                self_test_ut_bits: part.self_test_ut.map(f64::to_bits),
                trim_step_bits: part.trim_step.to_bits(),
                self_test_us: part.self_test_us,
                min_mv: part.min_mv,
            };
            compass.mounts[i] = Some(rotation(sensor.pose));
            compass.names.push(sensor.name.clone());
        }
        compass.observe([0.0; 3]);
        Ok(compass)
    }

    pub fn observe(&mut self, [roll, pitch, yaw]: Vector) {
        let body = local(
            &rotation([0.0, 0.0, 0.0, roll, pitch, yaw]),
            self.world.value.0,
        );
        for (dest, mount) in self.fields.iter_mut().zip(&self.mounts) {
            if let Some(frame) = mount {
                *dest = local(frame, body).map(f64::to_bits);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn compass_mounts_rotate_with_all_three_physics_angles() {
        let mut model = Model::parse(include_str!("../../../../robots/s50/robot.sdf")).unwrap();
        let mut sensors = model.sensors.iter_mut().filter(|s| s.qmc.is_some());
        assert!(sensors.next().unwrap().pose[1] < 0.0);
        let left = sensors.next().unwrap();
        assert!(left.pose[1] > 0.0);
        left.pose[5] = FRAC_PI_2;
        let mut init = InitRequest::default();
        let world =
            WorldField::resolve("lidar 1 1 1 0 0 0 . magneticFieldUt=10,20,-40", None).unwrap();
        let mut c = Compass::new(&model, &mut init, world).unwrap();
        assert_eq!(init.compass_params[0].min_mv, 2400);
        assert_eq!(
            init.compass_params[1].noise_ut_bits.map(f64::from_bits),
            [0.2, 0.2, 2.0]
        );
        assert_eq!(init.compass_addr, [0x2c, 0x2d]);
        assert_eq!(init.compass_trim, [[0, 1, 0], [0, -3, 15]]);
        assert_ne!(init.compass_seed[0], init.compass_seed[1]);
        for (rpy, expected) in [
            ([0.0, 0.0, FRAC_PI_2], [20.0, -10.0, -40.0]),
            ([0.0, FRAC_PI_2, 0.0], [40.0, 20.0, 10.0]),
            ([FRAC_PI_2, 0.0, 0.0], [10.0, -40.0, -20.0]),
        ] {
            c.observe(rpy);
            let [x, y, z] = expected;
            for (bits, v) in c.fields.into_iter().zip([expected, [y, -x, z]]) {
                for (raw, want) in bits.into_iter().zip(v) {
                    assert!((f64::from_bits(raw) - want).abs() < 1e-10);
                }
            }
        }
    }

    #[test]
    fn compass_world_default_and_units() {
        let base = "lidar 1 1 1 0 0 0 .";
        let default = WorldField::resolve(base, None).unwrap();
        assert_eq!(
            default.banner(),
            "MAGNETIC_FIELD_UT 20,0,-44 source=default (unmeasured)"
        );
        let line = format!("{base} magneticFieldUt=1,2,-3");
        let scene = WorldField::resolve(&line, None).unwrap();
        assert_eq!(scene.banner(), "MAGNETIC_FIELD_UT 1,2,-3 source=scene");
        let option =
            WorldField::resolve(&line, Some("1.0000000000000002, -0,-3".parse().unwrap())).unwrap();
        assert_eq!(
            option.banner(),
            "MAGNETIC_FIELD_UT 1.0000000000000002,-0,-3 source=option"
        );
        for field in [default, scene, option] {
            let text = crate::slam::record::format_header(&[field.header()]);
            let header = crate::slam::record::read(&text).unwrap().header;
            let xyz: MagneticField = header["magnetic_field_ut"].parse().unwrap();
            assert_eq!(xyz.0.map(f64::to_bits), field.value.0.map(f64::to_bits));
            assert_eq!(header["magnetic_field_source"], field.source);
        }
        for s in [
            "1,2",
            "1,2,3,4",
            "1,2,NaN",
            "inf,0,1",
            "1,2,3 magneticFieldUt=4,5,6",
        ] {
            assert!(WorldField::resolve(&format!("{base} magneticFieldUt={s}"), None).is_err());
        }
    }
}
