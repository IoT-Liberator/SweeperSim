// SPDX-License-Identifier: Apache-2.0
//! All lengths are metres. The dock faces +X into the room. Its origin
//! is at floor level in the middle of the back edge, not the robot pose.
use crate::{ground::GroundSpec, physics::Body, power, robot};
use rapier3d_f64::prelude::{Pose, Rotation, Vector};
use roxmltree::Node;
use std::path::PathBuf;

#[derive(Clone, Debug, PartialEq)]
pub struct Placement {
    pub file: PathBuf,
    pub at: [f64; 3],
}

#[derive(Clone, Debug)]
pub(crate) struct RobotSide {
    pub power: power::Config,
    pub receivers: crate::beacon::Receivers,
    pub pads: [[f64; 3]; 2],
    pub pad_size: [f64; 2],
}

#[derive(Clone, Debug)]
pub(crate) struct Block {
    pub pose: Pose,
    pub size: [f64; 3],
}

#[derive(Clone, Debug)]
pub(crate) struct Dock {
    /// The robot's pads and receivers. None for a model without a charging
    /// description: the station stands as a body it can meet, and nothing
    /// electrical or optical happens.
    pub board: Option<RobotSide>,
    pub beacon: crate::beacon::Beacon,
    pub upright: Block,
    pub plate: Block,
    pub supply: [f64; 2],
    pilot: Option<Pilot>,
    base: Pose,
    springs: [[f64; 3]; 2],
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
        let ticks = (ms as u64).checked_mul(crate::MS).ok_or("dock startup time overflow")?;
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
        Self::load_for(spec, world_in_map, robot::active())
    }

    pub(crate) fn load_for(
        spec: &GroundSpec,
        world_in_map: Pose,
        robot: &robot::Robot,
    ) -> Result<Option<Self>, String> {
        let Some(placement) = &spec.dock else {
            return Ok(None);
        };
        let text = std::fs::read_to_string(&placement.file)
            .map_err(|e| format!("dock {}: {e}", placement.file.display()))?;
        let doc = roxmltree::Document::parse(&text).map_err(|e| format!("dock: {e}"))?;
        let root = doc
            .root_element()
            .children()
            .find(|n| n.has_tag_name("model"))
            .ok_or("dock model missing")?;
        let [x, y, yaw] = placement.at;
        // A two-dimensional scene pose puts the dock on the attachment floor.
        let base = world_in_map.inverse() * pose([x, y, world_in_map.translation.z, 0., 0., yaw]);
        let block = |name| -> Result<Block, String> {
            let item = root
                .descendants()
                .find(|n| n.has_tag_name("collision") && n.attribute("name") == Some(name))
                .ok_or_else(|| format!("missing dock {name}"))?;
            let shape = item
                .descendants()
                .find(|n| n.has_tag_name("box"))
                .ok_or("expected dock box")?;
            let size = numbers(shape, "size")?;
            if size.iter().any(|&v| v <= 0.) {
                return Err("invalid dock box size".into());
            }
            Ok(Block {
                pose: base * pose(numbers(item, "pose")?),
                size,
            })
        };
        let contacts = root
            .children()
            .find(|n| n.tag_name().name() == "contacts")
            .ok_or("missing dock contacts")?;
        let supply = numbers(root, "supply")?;
        let station = Self {
            base,
            board: robot.charging.clone(),
            beacon: crate::beacon::Beacon::parse(root, base, robot.shell_x)?,
            upright: block("upright")?,
            plate: block("plate")?,
            springs: [numbers(contacts, "left")?, numbers(contacts, "right")?],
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

    pub fn seated(&self, body: &Body) -> bool {
        let Some(robot) = &self.board else {
            return false;
        };
        let relative = self.base.inverse() * chassis(body, self.beacon.shell_x);
        let x = relative.rotation * Vector::X;
        let y = relative.rotation * Vector::Y;
        let [w, h] = robot.pad_size.map(|s| s * 0.5);
        let [a, b] = self.size.map(|s| s * 0.5);
        // Clip each tilted pad to its spring face and to the useful part
        // of the stroke. z=0 here is the free height, z decreases under load.
        robot.pads.iter().zip(self.springs).all(|(&pad, spring)| {
            let d = relative * Vector::from(pad) - Vector::from(spring);
            let u = w * x;
            let v = h * y;
            let mut poly = vec![d - u - v, d + u - v, d + u + v, d - u + v];
            let mut clipped = Vec::new();
            for (normal, limit) in [
                (Vector::X, a),
                (-Vector::X, a),
                (Vector::Y, b),
                (-Vector::Y, b),
                (Vector::Z, -self.min_compression),
                (-Vector::Z, self.travel),
            ] {
                clipped.clear();
                let mut prev = *poly.last().unwrap();
                let mut dp = normal.dot(prev) - limit;
                for &pt in &poly {
                    let dt = normal.dot(pt) - limit;
                    if (dp <= 0.) != (dt <= 0.) {
                        clipped.push(prev + (pt - prev) * (dp / (dp - dt)));
                    }
                    if dt <= 0. {
                        clipped.push(pt);
                    }
                    (prev, dp) = (pt, dt);
                }
                if clipped.len() < 3 {
                    return false;
                }
                std::mem::swap(&mut poly, &mut clipped);
            }
            // Area projected onto the spring, in square metres.
            let mut prev = *poly.last().unwrap();
            let mut twice = 0.;
            for pt in poly {
                twice += prev.x * pt.y - prev.y * pt.x;
                prev = pt;
            }
            twice.abs() >= 2. * self.min_overlap_m2
        })
    }
}

#[cfg(test)]
pub(crate) fn fixture(at: [f64; 3]) -> GroundSpec {
    let file =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docks/roborock-s50.sdf");
    GroundSpec {
        dock: Some(Placement { at, file }),
        ..Default::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    #[test]
    fn only_a_level_nose_in_pair_closes_both_contacts() {
        let dock = Dock::load(&fixture([1., 2., PI / 2.]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        let body = Body {
            pose: [1., 2.232, -PI / 2.],
            ..Default::default()
        };
        assert!(dock.seated(&body));
        for (x, y, yaw) in [
            (1.08, 2.232, -PI / 2.),
            (1., 2.26, -PI / 2.),
            (1., 2.232, PI / 2.),
            (1., 2.232, -1.3),
        ] {
            assert!(!dock.seated(&Body {
                pose: [x, y, yaw],
                ..body
            }));
        }
        assert!(!dock.seated(&Body { z: 0.02, ..body }));
        assert!(!dock.seated(&Body { roll: 0.25, ..body }));
        assert!(Dock::load(&GroundSpec::default(), Pose::IDENTITY)
            .unwrap()
            .is_none());
    }

    #[test]
    fn each_pad_needs_area_within_the_compressed_stroke() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        let seated = |x, y, z| {
            dock.seated(&Body {
                pose: [x, y, PI],
                z,
                ..Body::default()
            })
        };
        assert!(seated(0.247, 0., 0.001)); // 4 x 12 mm
        assert!(!seated(0.249, 0., 0.001)); // still overlaps by 2 x 12 mm
        assert!(!seated(0.247, 0.010, 0.001)); // only a 4 x 4 mm corner
        assert!(seated(0.232, 0., 0.0039));
        assert!(!seated(0.232, 0., 0.0041)); // insufficient compression
        assert!(!seated(0.232, 0., -0.0011)); // beyond full stroke
    }

    #[test]
    fn a_station_is_only_a_body_for_a_robot_without_charging() {
        let robot =
            robot::Robot::parse(include_str!("../../../robots/roborock-s6-pure.sdf")).unwrap();
        let station = Dock::load_for(&fixture([0.; 3]), Pose::IDENTITY, &robot)
            .unwrap()
            .unwrap();
        // Where an S50 would be seated.
        assert!(!station.seated(&Body {
            pose: [0.232, 0., PI],
            ..Body::default()
        }));
        assert!(
            Dock::load_for(&GroundSpec::default(), Pose::IDENTITY, &robot)
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn ir_envelopes_use_virtual_edges_and_dark_receivers_stay_high() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        let mut ir = Infrared::new(&dock);
        let mut mcu = Mcu::default();
        mcu.init();
        ir.idle(&mcu);
        ir.receive([1, 3, 2]);
        let us = crate::MS / 1000;
        for (t, expected) in [
            (0, [false, false, true]),
            (2500, [true; 3]),
            (4000, [false, false, true]),
            (5000, [true; 3]),
            (28000, [false, false, true]),
            (30500, [true; 3]),
            (40000, [true, false, false]),
        ] {
            ir.drive(&mcu, t * us);
            assert_eq!(ir.pins.map(|[p, n]| mcu.gpio_read_input(p, n)), expected);
            assert!(ir.next.unwrap() > t * us);
        }
        let ends = 42500 * us;
        ir.receive([0; 3]);
        ir.drive(&mcu, 40001 * us);
        assert_eq!(ir.next, Some(ends));
        ir.drive(&mcu, ends - 1);
        assert_eq!(
            ir.pins.map(|[p, n]| mcu.gpio_read_input(p, n)),
            [true, false, false]
        );
        ir.drive(&mcu, ends);
        assert!(ir.high.into_iter().all(|v| v));
        // Entering an illuminated sector midway through a zero must not
        // create a short false pulse either.
        ir.drive(&mcu, 44000 * us);
        ir.receive([2; 3]);
        ir.drive(&mcu, 44500 * us);
        assert_eq!(ir.high, [true; 3]);
        assert_eq!(ir.next, Some(48000 * us));
        ir.drive(&mcu, 48000 * us);
        assert_eq!(ir.high, [false; 3]);
        assert_eq!(ir.next, Some(49000 * us));
        ir.receive([0; 3]);
        ir.drive(&mcu, 49000 * us - 1);
        assert_eq!(ir.high, [false; 3]);
        ir.drive(&mcu, 49000 * us);
        assert_eq!(ir.high, [true; 3]);
    }

    #[test]
    fn attaching_mid_bit_waits_for_a_real_falling_edge() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        let mut ir = Infrared::unlit();
        let mut mcu = Mcu::default();
        mcu.init();
        ir.idle(&mcu);
        ir.drive(&mcu, 0);
        assert!(!ir.active() && ir.next.is_none());
        ir.configure(&dock);
        ir.receive([1; 3]);
        ir.drive(&mcu, crate::MS);
        assert!(ir.active());
        assert_eq!(ir.high, [true; 3]);
        assert_eq!(ir.next, Some(4 * crate::MS));
        ir.drive(&mcu, 4 * crate::MS);
        assert_eq!(ir.high, [false; 3]);
        ir.configure(&dock);
        ir.receive([0; 3]);
        ir.drive(&mcu, 4 * crate::MS + 1);
        assert_eq!(ir.high, [false; 3]);
        ir.drive(&mcu, 5 * crate::MS);
        assert_eq!(ir.high, [true; 3]);
    }

    #[test]
    fn pilot_requires_unbroken_contact_and_gate_for_load() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
        let mut mcu = Mcu::default();
        mcu.init();
        let mut b = Board::new(robot::active().charging.as_ref().unwrap().power.clone());
        b.connect(&mcu, 0);
        b.place(&mcu, Some(&dock));
        let voltage = [true, true];
        let current = [true, false];
        let mut sample = |ms, seated| {
            b.seated = seated;
            b.sample(&mcu, ms * crate::MS, 0.);
            (
                mcu.gpio_read_input(4, 3),
                b.battery.mux(voltage, false).unwrap(),
                b.battery.mux(current, false).unwrap(),
            )
        };
        let pilot = (false, 1303, 0); // 4.2 V / 4 on the 3.3 V ADC
        assert_eq!(sample(0, true), pilot);
        assert_eq!(sample(149, true), pilot);
        assert_eq!(sample(150, false), (false, 0, 0));
        assert_eq!(sample(160, true), pilot);
        assert_eq!(sample(309, true), pilot);
        assert_eq!(sample(310, true), (true, 4095, 0));
        // Opening the physical circuit removes the detector voltage too.
        assert_eq!(sample(311, false), (false, 0, 0));
    }

    #[test]
    fn mcu_reset_preserves_elapsed_time_on_the_external_dock() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
        let mut mcu = Mcu::default();
        mcu.init();
        let mut b = Board::new(robot::active().charging.as_ref().unwrap().power.clone());
        b.connect(&mcu, 0);
        b.place(&mcu, Some(&dock));
        b.seated = true;
        b.sample(&mcu, 10 * crate::MS, 0.);
        b.retain(&mcu);
        mcu.init();
        b.connect(&mcu, 110 * crate::MS);
        assert_eq!(b.battery.mux([true, true], false), Some(1303));
        assert!(!mcu.gpio_read_input(4, 3));
        b.sample(&mcu, 160 * crate::MS, 0.);
        assert!(mcu.gpio_read_input(4, 3));
        assert_eq!(b.battery.mux([true, false], false), Some(0));
    }

    #[test]
    fn no_pilot_or_no_divider_preserves_direct_supply() {
        let mut dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY).unwrap().unwrap();
        let mut mcu = Mcu::default();
        mcu.init();
        for legacy_dock in [false, true] {
            let mut cfg = robot::active().charging.as_ref().unwrap().power.clone();
            if legacy_dock {
                dock.pilot = None;
            } else {
                cfg.pilot_divider = None;
            }
            let mut b = Board::new(cfg);
            b.place(&mcu, Some(&dock));
            b.seated = true;
            b.sample(&mcu, 0, 0.);
            assert!(mcu.gpio_read_input(4, 3));
            assert_eq!(b.battery.mux([true, true], false), Some(4095));
            assert!(b.battery.mux([true, false], false).unwrap() > 0);
        }
    }

    #[test]
    fn pilot_is_optional_and_below_the_rated_supply() {
        let parse = |pilot: &str| {
            let xml = format!(r#"<model xmlns:sim="urn:iot-liberator:sim">{pilot}</model>"#);
            let doc = roxmltree::Document::parse(&xml).unwrap();
            Pilot::parse(doc.root_element(), 20.)
        };
        assert!(parse("").unwrap().is_none());
        for pair in ["0 150", "20 150", "4.2 0", "4.2 -1", "4.2 0.1", "4.2 NaN"] {
            assert!(parse(&format!("<sim:pilot>{pair}</sim:pilot>")).is_err());
        }
    }

    #[test]
    fn backup_tests_preserve_dr_and_subsecond_phase_only_on_warm_reset() {
        let cfg = robot::active().charging.as_ref().unwrap().power.clone();
        let initial = cfg.rtc_epoch;
        let mut board = Board::new(cfg.clone());
        let mut mcu = Mcu::default();
        mcu.init();
        board.connect(&mcu, 0);
        let count = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
        mcu.periph_write(0x4002_101c, 4, 3 << 27);
        mcu.periph_write(0x420e_0020, 4, 1);
        for id in 1..=7 {
            mcu.periph_write(0x4000_6c00 + 4 * id, 2, 0x2300 + id);
        }
        mcu.step_batch(10 * 72_000_000 + 35_999_999);
        assert_eq!(count(&mcu), initial + 10);
        board.retain(&mcu);
        mcu.init();
        board.connect(&mcu, 755_999_999);
        for id in 1..=7 {
            assert_eq!(mcu.periph_read(0x4000_6c00 + 4 * id, 2), 0x2300 + id);
        }
        mcu.step_batch(36_000_000);
        assert_eq!(count(&mcu), initial + 10);
        mcu.step_batch(1);
        assert_eq!(count(&mcu), initial + 11);
        mcu.init();
        Board::new(cfg).connect(&mcu, 0);
        assert_eq!(count(&mcu), initial);
        assert_eq!(mcu.periph_read(0x4000_6c08, 2), 0);
    }

    #[test]
    fn backup_tests_watchdog_uses_virtual_seconds_even_on_hsi() {
        let mut mcu = Mcu::default();
        mcu.init();
        Board::new(robot::active().charging.as_ref().unwrap().power.clone()).connect(&mcu, 0);
        let kr = 0x4000_3000;
        mcu.periph_write(kr, 2, 0x5555);
        mcu.periph_write(kr + 4, 2, 6);
        mcu.periph_write(kr + 8, 2, 4095);
        mcu.periph_write(kr, 2, 0xcccc);
        assert_eq!(mcu.step_batch(1_887_436_800 - 1), 0); // 26.2144 s at 72 MHz
        assert_eq!(mcu.step_batch(1), 1);
    }

    #[test]
    fn backup_calendar_runs_at_virtual_seconds_and_survives_reset() {
        let dock = Dock::load(&fixture([0.; 3]), Pose::IDENTITY)
            .unwrap()
            .unwrap();
        let mut board = Board::new(robot::active().charging.as_ref().unwrap().power.clone());
        let mut mcu = Mcu::default();
        mcu.init();
        board.connect(&mcu, 0);
        board.place(&mcu, Some(&dock));
        let initial = board.battery.cfg.rtc_epoch;
        let calendar = |m: &Mcu| (m.periph_read(0x4000_2818, 2) << 16) | m.periph_read(0x4000_281c, 2);
        for _ in 0..1000 {
            mcu.step_batch(crate::MS as u32);
        }
        board.retain(&mcu);
        assert_eq!(calendar(&mcu), initial + 1);
        mcu.init();
        board.connect(&mcu, 1000 * crate::MS);
        board.retain(&mcu);
        board.sample(&mcu, 1000 * crate::MS, 0.);
        assert_eq!(calendar(&mcu), initial + 1);
    }

    #[test]
    fn dock_pose_and_filename_survive_the_scene_command() {
        let mut spec = fixture([1., -2., PI]);
        spec.dock.as_mut().unwrap().file = "a room/base,one.sdf".into();
        let command = format!("lidar 1 1 1 0 0 0 .{}", spec.words().unwrap());
        let (_, read) = GroundSpec::split(&command).unwrap();
        assert_eq!(spec, read);
        assert!(GroundSpec::split("lidar 1 1 1 0 0 0 . dock=1,2,NaN,x").is_err());
    }
}

use s50_stm32::ext_devices::bq24773::Charger;
use s50_stm32::peripherals::rtc::BackupDomain;
use s50_stm32::{ext_devices::I2cDeviceEntry, Mcu};
use std::{cell::RefCell, rc::Rc};

/// Belongs to the powered robot. Only the optics and the external supply
/// depend on which scene is attached. The MCU may also set the clock.
pub(crate) struct Board {
    pub ir: Infrared,
    charger: Rc<RefCell<Charger>>,
    pub battery: power::Battery,
    supply: [f64; 2],
    pilot: Option<Pilot>,
    contact_since: Option<u64>,
    last: u64,
    backup: BackupDomain,
    pub seated: bool,
    pub(crate) pilot_active: bool,
}

impl Board {
    #[cfg(test)]
    pub fn new(cfg: power::Config) -> Self {
        Self::with_pins(cfg, robot::active().charging.as_ref().unwrap().receivers.pins)
    }

    pub fn with_pins(cfg: power::Config, pins: [[u32; 2]; 3]) -> Self {
        Self {
            ir: Infrared::with_pins(pins),
            charger: Rc::new(RefCell::new(Charger::new(1000 * crate::MS))),
            backup: BackupDomain::powered(cfg.rtc_epoch, cfg.rtc_marker, cfg.rtc_hz),
            battery: power::Battery::new(cfg),
            supply: [0.; 2],
            pilot: None,
            contact_since: None,
            last: 0,
            seated: false,
            pilot_active: false,
        }
    }

    pub fn place(&mut self, mcu: &Mcu, station: Option<&Dock>) {
        self.seated = false;
        self.pilot_active = false;
        self.contact_since = None;
        self.pilot = station.and_then(|s| s.pilot)
            .filter(|_| self.battery.cfg.pilot_divider.is_some());
        if let Some(station) = station {
            self.supply = station.supply;
            self.ir.configure(station);
        } else {
            self.supply = [0.; 2];
            self.ir = Infrared::with_pins(self.ir.pins);
            self.ir.idle(mcu);
        }
    }

    /// The bench rebuilds the MCU peripheral map on reset. Retain the
    /// *guest's* backup values, including changes since the last span.
    pub fn retain(&mut self, mcu: &Mcu) {
        self.backup = mcu.sys().p.backup_snapshot();
    }

    /// Only for a fresh peripheral map. Scene changes never enter here.
    pub fn connect(&mut self, mcu: &Mcu, now: u64) {
        self.ir.idle(mcu);
        power::init_adc(mcu);
        let c = &self.battery.cfg;
        mcu.sys().p.board_clock((crate::MS * 1000) as u32);
        mcu.sys().p.restore_backup(mcu.sys(), self.backup.clone());
        self.charger.borrow_mut().rebase(now, mcu.sys().instruction_count());
        mcu.sys().p.i2c_device(
            c.bus,
            c.address,
            Some(I2cDeviceEntry {
                address: c.address,
                device: self.charger.clone(),
                name: "bq24773".into(),
            }),
        );
        self.sample(mcu, now, 0.);
    }

    /// Program the charger's set points through its register interface, as
    /// the microcontroller does over I²C. 0 A inhibits charging. Writing
    /// refreshes the charger's watchdog.
    pub(crate) fn program(&mut self, mcu: &Mcu, now: u64, charge_a: f64) {
        use s50_stm32::ext_devices::ExtDevice;
        let current = ((charge_a.clamp(0., 8.128) * 1000.) as u16) & 0x1fc0;
        let voltage = ((self.battery.cfg.charged_v * 1000.) as u16) & 0x7ff0;
        let mut charger = self.charger.borrow_mut();
        charger.rebase(now, mcu.sys().instruction_count());
        charger.write(mcu.sys(), (), 10);
        for byte in current.to_le_bytes().into_iter().chain(voltage.to_le_bytes()) {
            charger.write(mcu.sys(), (), byte);
        }
    }

    pub fn next_sample(&self) -> u64 {
        self.last + crate::physics::SPAN
    }

    pub fn sample(&mut self, mcu: &Mcu, now: u64, motors_ma: f64) {
        let dt = now.saturating_sub(self.last) as f64 / (crate::MS * 1000) as f64;
        self.last = self.last.max(now);
        let limits = self.charger.borrow().limits(now);
        let [port, pin] = self.battery.cfg.contact;
        // The dock starts its output only while both springs are loaded.
        // PE3 indicates rated voltage. PA0 can already see the pilot.
        if !self.seated {
            self.contact_since = None;
        }
        let mut ready = self.seated;
        let mut powering = self.seated;
        self.battery.detector_v = None;
        if let Some(pilot) = self.pilot.filter(|_| self.seated) {
            let start = *self.contact_since.get_or_insert(now);
            ready = now.saturating_sub(start) >= pilot.ticks;
            let [g, p] = self.battery.cfg.gate;
            powering = ready && mcu.gpio_read_output(g, p);
            if !powering {
                self.battery.detector_v = Some(if ready { self.supply[0] } else { pilot.volts });
            }
        }
        self.pilot_active = self.seated && !ready;
        mcu.gpio_set_input(port, pin, ready);
        self.battery.sample(mcu, dt, powering.then_some(self.supply), motors_ma, limits);
    }
}

#[cfg(test)]
mod bench {
    use crate::{Bench, Options, MS};

    fn options(ms: u64) -> Options {
        Options {
            live: true,
            external: false,
            imu: true,
            trace: false,
            trace_duty: false,
            image: std::env::var_os("S50_FIRMWARE").unwrap().into(),
            ram_kib: 64,
            end: ms * MS,
        }
    }

    /// Keep a single running board while moving the scene under it.
    /// This isolates disconnection, reacquisition and the optical path.
    #[test]
    #[ignore = "requires S50_FIRMWARE"]
    fn real_mcu_reseat_and_sectors() {
        let opts = options(13_000);
        let mut b = Bench::load(&opts).unwrap();
        let mut wire = s50_protocol::Decoder::default();
        let mut sources = vec![];
        let mut reports = [None; 5];
        for ms in (0..13_000).step_by(20) {
            let (index, x, y, wall) = match ms {
                0..4000 => (0, 0.232, 0., false),
                4000..6000 => (1, 0.60, -0.20, false),
                6000..8000 => (2, 0.60, 0.20, false),
                8000..10000 => (3, 0.60, 0., true),
                _ => (4, 0.232, 0., false),
            };
            if matches!(ms, 0 | 4000 | 6000 | 8000 | 10000) {
                let grid: String = (0..3600)
                    .map(|i| if wall && i % 60 == 26 { '#' } else { '.' })
                    .collect();
                b.attach_scene(
                    (60, 60, 0.05),
                    &grid,
                    [1. + x, 1.5 + y, std::f64::consts::PI],
                    None,
                    &super::fixture([1., 1.5, 0.]),
                )
                .unwrap();
            }
            while b.ticks < (ms + 20) * MS {
                b.advance_batch(&opts, (ms + 20) * MS).unwrap();
            }
            for [tick, channel, byte, _] in b.events.drain(..) {
                if channel != 2 {
                    continue;
                }
                let Some(frame) = wire.push(byte as u8) else {
                    continue;
                };
                for field in frame.tlvs() {
                    let v = field.value;
                    if field.kind == 0x20 && v.len() == 2 && sources.last() != Some(&v[0]) {
                        sources.push(v[0]);
                        eprintln!("t={} ms source={}", tick / MS, v[0]);
                    }
                    if field.kind == 0x13 && v.len() == 4 {
                        reports[index] = Some([v[0], v[1], v[2]]);
                    }
                }
            }
        }
        eprintln!(
            "sources={sources:?} sectors={reports:?} PE12={}",
            b.mcu.gpio_read_output(4, 12)
        );
        assert_eq!(
            reports,
            [[1, 3, 2], [4; 3], [8; 3], [0; 3], [1, 3, 2]].map(Some)
        );
        assert_eq!(sources, [1, 0, 3, 1]);
        assert!(b.mcu.gpio_read_output(4, 12));
    }

    /// Back away and return on encoder-controlled wheel drive alone.
    /// No reposition, contact switch override or pose correction.
    #[test]
    #[ignore = "requires S50_FIRMWARE"]
    fn real_mcu_drive_off_and_back() {
        let opts = options(14_000);
        let mut b = Bench::load(&opts).unwrap();
        b.attach_scene(
            (60, 60, 0.05),
            &".".repeat(3600),
            [1.232, 1.5, std::f64::consts::PI],
            None,
            &super::fixture([1., 1.5, 0.]),
        )
        .unwrap();
        let mut wire = s50_protocol::Decoder::default();
        let mut sources = Vec::new();
        for ms in (0..opts.end / MS).step_by(20) {
            match ms {
                4000 => b.drive(-0.05, 0.),
                6500 => b.drive(0., 0.),
                7500 => b.drive(0.05, 0.),
                _ => {}
            }
            while b.ticks < (ms + 20) * MS {
                b.advance_batch(&opts, (ms + 20) * MS).unwrap();
            }
            for [tick, channel, byte, _] in b.events.drain(..) {
                if channel != 2 {
                    continue;
                }
                let Some(frame) = wire.push(byte as u8) else {
                    continue;
                };
                for field in frame.tlvs() {
                    if field.kind != 0x20 || field.value.len() != 2 {
                        continue;
                    }
                    let value = u16::from_le_bytes(field.value.try_into().unwrap());
                    if sources.last() != Some(&value) {
                        sources.push(value);
                        eprintln!("drive {} ms source={value}", tick / MS);
                        // The isolated bench is the host. Stop on the pilot
                        // transition as observed during a Linux return.
                        if value == 3 {
                            b.motion.as_mut().unwrap().command = [0.; 2];
                        }
                    }
                }
            }
        }
        eprintln!("drive sources={sources:?}");
        assert_eq!(sources, [1, 0, 3, 1]);
        assert!(b.mcu.gpio_read_output(4, 12));
    }

    /// Only normal UART speed and status requests. The MCU chooses
    /// when to enable charging and programs the controller itself.
    #[test]
    #[ignore = "requires S50_FIRMWARE"]
    fn real_mcu_dock() {
        for (x, approach) in [(0.232, false), (0.60, false), (0.35, true)] {
            let opts = options(if x == 0.232 { 180_000 } else { 10_000 });
            let mut b = Bench::load(&opts).unwrap();
            b.attach_scene(
                (60, 60, 0.05),
                &".".repeat(3600),
                [1. + x, 1.5, std::f64::consts::PI],
                None,
                &super::fixture([1., 1.5, 0.]),
            )
            .unwrap();
            if approach {
                b.drive(0.05, 0.);
            }
            let mut wire = s50_protocol::Decoder::default();
            let mut sources = Vec::new();
            let mut pack = None;
            let mut initial_soc = None;
            let mut faults = false;
            let mut ir = [0u8; 3];
            let mut bins = 0;
            for ms in (0..opts.end / MS).step_by(20) {
                if ms == 59_000 || (ms + 1000) * MS == opts.end {
                    let msg = b.motion.as_mut().unwrap().message(0x82, &[]);
                    b.enqueue(b.ticks, msg);
                }
                while b.ticks < (ms + 20) * MS {
                    b.advance_batch(&opts, (ms + 20) * MS).unwrap();
                }
                for [tick, channel, byte, _] in b.events.drain(..) {
                    if channel != 2 {
                        continue;
                    }
                    let Some(frame) = wire.push(byte as u8) else {
                        continue;
                    };
                    for field in frame.tlvs() {
                        let v = field.value;
                        if field.kind == 0x20 && v.len() == 2 {
                            let s = u16::from_le_bytes([v[0], v[1]]);
                            if sources.last() != Some(&s) {
                                eprintln!("x={x} t={} ms source={s}", tick / MS);
                                sources.push(s);
                                if approach && s == 3 {
                                    b.motion.as_mut().unwrap().command = [0.; 2];
                                }
                            }
                        }
                        if field.kind == 0x13 && v.len() == 4 && tick >= 4000 * MS {
                            for (seen, byte) in ir.iter_mut().zip(v) {
                                *seen |= *byte;
                            }
                            bins += 1;
                        }
                        if field.kind == 8 && v.len() == 10 {
                            faults |= v[5..].iter().any(|&a| a != 0);
                            if x == 0.232 {
                                eprintln!(
                                    "seated {} ms mV={} mA={} SOC={}",
                                    tick / MS,
                                    u16::from_le_bytes([v[0], v[1]]),
                                    u16::from_le_bytes([v[2], v[3]]),
                                    v[4]
                                );
                            }
                            initial_soc.get_or_insert(v[4]);
                            pack = Some((
                                u16::from_le_bytes([v[0], v[1]]),
                                u16::from_le_bytes([v[2], v[3]]),
                                v[4],
                            ));
                        }
                    }
                }
            }
            let (mv, ma, soc) = pack.expect("no pack report");
            eprintln!(
                "x={x} sources={sources:?} mV={mv} mA={ma} soc={soc} faults={faults}"
            );
            eprintln!("L/T/R masks={ir:?} reports={bins}");
            assert!(bins > 0);
            assert_eq!(ir, [1, 3, 2]);
            assert!(b.resets.is_empty() && !faults);
            assert_eq!(initial_soc, Some(85));
            if x == 0.232 {
                assert!(soc > 85);
            }
            if x == 0.60 {
                assert_eq!(sources, [0]);
                assert!(mv < 15700 && ma > 0 && ma < 300);
            } else {
                if approach {
                    assert_eq!(sources, [0, 3, 1]);
                } else {
                    assert_eq!(sources, [1]);
                }
                assert!(mv > 15700 && ma > 1000);
            }
        }
    }
}

/// Demodulated envelopes. Each emitter owns one slot in a repeating
/// cycle. Keep the oscillator in absolute MCU time, even while occluded.
pub(crate) struct Infrared {
    pins: [[u32; 2]; 3],
    codes: [u8; 4],
    timing: Option<[u64; 4]>,
    pub masks: [u8; 3],
    /// Falling edges each receiver pin has had.
    pub falls: [u64; 3],
    high: [bool; 3],
    pub next: Option<u64>,
}

impl Infrared {
    #[cfg(test)]
    fn unlit() -> Self {
        Self::with_pins(robot::active().charging.as_ref().unwrap().receivers.pins)
    }

    fn with_pins(pins: [[u32; 2]; 3]) -> Self {
        Self {
            pins,
            codes: [0; 4],
            timing: None,
            masks: [0; 3],
            falls: [0; 3],
            high: [true; 3],
            next: None,
        }
    }

    #[cfg(test)]
    fn new(station: &Dock) -> Self {
        let mut ir = Self::unlit();
        ir.configure(station);
        ir
    }

    pub fn active(&self) -> bool {
        self.timing.is_some()
    }

    /// GPIO port and pin of the left, top and right receiver.
    pub(crate) fn pins(&self) -> [[u32; 2]; 3] {
        self.pins
    }

    fn configure(&mut self, station: &Dock) {
        self.codes = station.beacon.codes;
        self.timing = Some(station.beacon.timing_ticks());
        self.masks = [0; 3];
        // Finish a pulse already received before changing oscillators.
        if self.high == [true; 3] {
            self.next = None;
        }
    }

    fn idle(&mut self, mcu: &Mcu) {
        for [port, pin] in self.pins {
            mcu.gpio_set_input(port, pin, true);
        }
        self.high = [true; 3];
        self.next = None;
    }

    /// The latest geometry governs the next falling edge. A pulse once
    /// accepted by the demodulator keeps its full width until the rising edge.
    pub fn receive(&mut self, masks: [u8; 3]) {
        self.masks = masks;
    }

    pub fn drive(&mut self, mcu: &Mcu, now: u64) {
        let Some(timing @ [cell, zero, one, slot]) = self.timing else {
            return;
        };
        if self.next.is_some_and(|t| t > now) {
            return;
        }
        let emitter = ((now / slot) % 4) as usize;
        let phase = now % slot;
        let bit = phase / cell;
        let start = bit < 8 && phase % cell == 0;
        let levels = self.masks.map(|mask| !start || mask & (1 << emitter) == 0);
        self.next = Some(if levels == [true; 3] {
            crate::beacon::next_pulse(now, timing)
        } else {
            let long = self.codes[emitter] & (0x80 >> bit) != 0;
            now + if long { one } else { zero }
        });
        for (i, [port, pin]) in self.pins.into_iter().enumerate() {
            if self.high[i] != levels[i] {
                mcu.gpio_set_input(port, pin, levels[i]);
                self.falls[i] += u64::from(!levels[i]);
            }
        }
        self.high = levels;
    }
}
