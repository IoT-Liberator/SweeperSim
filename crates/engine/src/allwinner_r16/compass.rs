// SPDX-License-Identifier: Apache-2.0
//! Uniform world field in scene coordinates (+Z up), in microtesla.
//! Only the latest committed physics observation reaches the AP worker.
//! The field is uniform, so a sensor's translation cancels out.

use crate::robot::{rotation, Model, Qmc};
use crate::scene::grid_boxes::MagneticField;
use sweepersim_worker_link::circuit::Circuit;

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
    /// The compasses as circuits of the AP's board, in the order of `fields`.
    pub circuits: Vec<Circuit>,
    mounts: [Option<Matrix>; 2],
    pub fields: [[f64; 3]; 2],
}

/// Given the frame-to-parent matrix, express a parent vector in that frame.
fn local(r: &Matrix, [x, y, z]: Vector) -> Vector {
    std::array::from_fn(|i| r[0][i] * x + r[1][i] * y + r[2][i] * z)
}

fn circuit(name: &str, part: &Qmc) -> Circuit {
    Circuit::new(name, "qmc", &[&part.bus, &format!("{:#04x}", part.address)])
        .with("supply", &part.supply)
        .with("seed", part.seed)
        .with_list("trim", &part.trim)
        .with_list("noise_ut", &part.noise_rms_ut)
        .with("offset_ut", part.offset_limit_ut)
        .with_list("counts_per_ut", &part.counts_per_ut)
        .with_list("self_test_ut", &part.self_test_ut)
        .with("trim_step", part.trim_step)
        .with("self_test_us", part.self_test_us)
        .with("min_mv", part.min_mv)
}

impl Compass {
    pub fn new(model: &Model, world: WorldField) -> Result<Self, String> {
        let mut compass = Self {
            world,
            circuits: Vec::new(),
            mounts: [None; 2],
            fields: [[0.0; 3]; 2],
        };
        let parts = model.sensors.iter().filter_map(|s| s.qmc.as_ref().map(|q| (s, q)));
        for (i, (sensor, part)) in parts.enumerate() {
            // The telemetry records two.
            let Some(mount) = compass.mounts.get_mut(i) else {
                return Err("the S50's recorder knows at most two compasses".into());
            };
            if model.links[sensor.link].name != "chassis" {
                return Err("the R16 compass must be mounted on the chassis".into());
            }
            *mount = Some(rotation(sensor.pose));
            compass.circuits.push(circuit(&sensor.name, part));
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
                *dest = local(frame, body);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;
    use sweepersim_chip_allwinner_r16::{qmc::Compass as CompassPart, DeviceIo};

    #[test]
    fn compass_mounts_rotate_with_all_three_physics_angles() {
        let mut model = Model::parse(include_str!("../../../../robots/s50/robot.sdf")).unwrap();
        let mut sensors = model.sensors.iter_mut().filter(|s| s.qmc.is_some());
        assert!(sensors.next().unwrap().pose[1] < 0.0);
        let left = sensors.next().unwrap();
        assert!(left.pose[1] > 0.0);
        left.pose[5] = FRAC_PI_2;
        let world =
            WorldField::resolve("lidar 1 1 1 0 0 0 . magneticFieldUt=10,20,-40", None).unwrap();
        let mut c = Compass::new(&model, world).unwrap();
        let wired: Vec<_> = c.circuits.iter().map(|c| CompassPart::read(c).unwrap()).collect();
        assert_eq!(wired.iter().map(|w| (w.bus, w.address, w.supply)).collect::<Vec<_>>(), [(1, 0x2c, 3), (1, 0x2d, 3)]);
        assert_eq!(wired[0].part.min_mv, 2400);
        assert_eq!(wired[1].part.noise_rms_ut, [0.2, 0.2, 2.0]);
        assert_eq!([wired[0].trim, wired[1].trim], [[0, 1, 0], [0, -3, 15]]);
        assert_ne!(wired[0].seed, wired[1].seed);
        for (rpy, expected) in [
            ([0.0, 0.0, FRAC_PI_2], [20.0, -10.0, -40.0]),
            ([0.0, FRAC_PI_2, 0.0], [40.0, 20.0, 10.0]),
            ([FRAC_PI_2, 0.0, 0.0], [10.0, -40.0, -20.0]),
        ] {
            c.observe(rpy);
            let [x, y, z] = expected;
            for (bits, v) in c.fields.into_iter().zip([expected, [y, -x, z]]) {
                for (raw, want) in bits.into_iter().zip(v) {
                    assert!((raw - want).abs() < 1e-10);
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

    /// Address the chip's two-wire controller at `controller`: does something
    /// acknowledge `address`?
    fn answers(io: &mut DeviceIo, controller: u32, address: u8) -> bool {
        const BUS: u32 = 0x40;
        io.write(controller + 12, BUS | 0x20); // start
        io.write(controller + 8, u32::from(address) << 1);
        io.write(controller + 12, BUS | 8); // take the step
        let acknowledged = io.read(controller + 16) == 0x18;
        io.write(controller + 12, BUS | 0x18); // stop
        acknowledged
    }

    #[test]
    fn a_compass_answers_on_its_own_bus() {
        const TWI0: u32 = 0x01c2_ac00;
        const TWI1: u32 = 0x01c2_b000;
        // The right compass declared on TWI0, and both behind a supply that is on.
        let sdf = include_str!("../../../../robots/s50/robot.sdf")
            .replacen(r#"bus="TWI1" supply="DLDO3" address="0x2c""#, r#"bus="TWI0" supply="DLDO1" address="0x2c""#, 1)
            .replacen(r#"supply="DLDO3" address="0x2d""#, r#"supply="DLDO1" address="0x2d""#, 1);
        let world = WorldField::resolve("lidar 1 1 1 0 0 0 .", None).unwrap();
        let mut io = DeviceIo::new();
        io.wire(&crate::allwinner_r16::board::power_controller()).unwrap();
        for circuit in Compass::new(&Model::parse(&sdf).unwrap(), world).unwrap().circuits {
            io.wire(&circuit).unwrap();
        }
        assert!(!answers(&mut io, TWI1, 0x2c), "the right compass answers on TWI1");
        assert!(answers(&mut io, TWI0, 0x2c), "the right compass is silent on TWI0");
        assert!(answers(&mut io, TWI1, 0x2d));
    }
}
