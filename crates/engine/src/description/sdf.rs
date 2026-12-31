// SPDX-License-Identifier: Apache-2.0
//! Reading a robot description: SDF 1.9 and the `sim:` elements.

use super::*;
use sweepersim_error::Error;

mod electronics;
mod element;
mod mechanics;
mod sensors;

use electronics::{charging_pads, circuits, processors, wires};
use element::{declaration, Element};
use mechanics::{drive_limits, mop_says};
use sensors::{dock_receivers, scanner};

pub(super) const SIM: &str = "urn:iot-liberator:sim";

impl Robot {
    pub fn parse(text: &str) -> Result<Self, Error> {
        let document =
            Document::parse(text).map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        let model = Element::root(Element::root(document.root_element()).child("model")?.node);
        // A newer description is refused before any of it is judged.
        crate::description::format::check_version(
            model.node,
            crate::description::format::Described::Robot,
        )?;
        let name = model.name().to_string();

        let left = model.named("link", "wheel_left")?;
        let right = model.named("link", "wheel_right")?;
        let [axle, left_y, ..] = left.pose()?;
        let [right_x, right_y, ..] = right.pose()?;
        if axle != right_x || left_y != -right_y || left_y <= 0.0 {
            return Err(Error::damaged(
                "drive wheels must mirror each other across the X axis",
            ));
        }
        let wheel = left
            .named("collision", "tyre")?
            .num("geometry/cylinder/radius")?;
        let motor = model.named("joint", "drive_left")?;
        let ticks = motor
            .sim("encoder")?
            .sim_num("ticks_per_wheel_revolution")?;

        let bumper = model.named("joint", "front_bumper_slide")?;
        let shell = model
            .named("link", "front_bumper")?
            .named("collision", "shell")?;
        let geometry = shell.child("geometry")?;
        if let Some(other) = geometry.elements().find(|e| e.tag() != "cylinder") {
            return Err(Error::damaged(format!(
                "{}: a {} is not taken for the bumper's shell, only a cylinder, whose radius is the robot's outline",
                geometry.path,
                other.tag()
            )));
        }
        let radius = shell.num("geometry/cylinder/radius")?;
        let travel = -bumper.num("axis/limit/lower")?;
        let trigger = bumper.sim_num("trigger_displacement")?;
        for (what, value) in [
            ("wheel radius", wheel),
            ("encoder ticks", ticks),
            ("bumper travel", travel),
            ("bumper trigger", trigger),
        ] {
            if !(value > 0.0 && value.is_finite()) {
                return Err(Error::damaged(format!("{what} must be positive")));
            }
        }
        if trigger > travel || travel >= radius {
            return Err(Error::damaged(
                "bumper trigger and travel must fit inside the shell",
            ));
        }

        let chassis = model.named("link", "chassis")?;
        let mut cliff = Vec::new();
        let mut lidar = None;
        let mut cap = lidar::Cover::default();
        let mut finishes = Vec::new();
        for sensor in chassis.all("sensor") {
            let [x, y, ..] = sensor.pose()?;
            if sensor.name().starts_with("cliff_") {
                cliff.push([x - axle, y]);
            } else if sensor.name() == "lds" {
                lidar = Some(scanner(&sensor, x - axle, &mut cap, &mut finishes)?);
            }
        }

        let (processors, tightly_coupled) = processors(&model)?;
        let board = declaration(&model, "board", &[], None)?
            .map(|e| {
                e.node
                    .text()
                    .map(str::trim)
                    .filter(|t| !t.is_empty())
                    .map(str::to_string)
                    .ok_or_else(|| Error::damaged(format!("{}: empty", e.path)))
            })
            .transpose()?;
        let mechanical = Model::parse(text)?;
        let wires = wires(&model)?;
        let circuits = circuits(&model)?;
        // What names a processor names one the robot has.
        let missing = |slot: &str| !processors.iter().any(|p| p.name == slot);
        if let Some((signal, (slot, _))) = wires
            .iter()
            .filter_map(|(signal, wire)| Some((signal, wire.at.split_once(':')?)))
            .find(|(_, (slot, _))| missing(slot))
        {
            return Err(Error::damaged(format!(
                "sim:wires: {signal}: there is no processor {slot}"
            )));
        }
        if let Some((slot, circuit)) = circuits.iter().find(|(slot, _)| missing(slot)) {
            return Err(Error::damaged(format!(
                "sim:circuits: {}: there is no processor {slot}",
                circuit.name
            )));
        }
        let station = declaration(&model, "station", &[], None)?
            .map(|e| {
                let name = e.node.text().map_or("", str::trim);
                let found = sweepersim_robot_catalog::station(name);
                found.map(|s| s.sdf).ok_or_else(|| {
                    Error::damaged(format!("{}: there is no station {name}", e.path))
                })
            })
            .transpose()?;
        let pads = charging_pads(&model)?;
        let mut robot = Self {
            station,
            wires,
            circuits,
            power_circuit: None,
            name,
            pitch: std::f64::consts::TAU * wheel / ticks,
            radius,
            shell_x: -axle,
            contacts_ahead_m: pads.map(|[left, right]| (left.at[0] + right.at[0]) / 2.0 - axle),
            drive_limits: drive_limits(&model)?,
            mop_attached: mop_says(&model, "attached"),
            cliff,
            lidar,
            cap,
            finishes,
            motor_feedback: model
                .sim("motor_feedback")
                .ok()
                .map(|e| MotorFeedback::parse(e, mechanical.wheel_motor, &model))
                .transpose()?,
            switches: model
                .sim("sensors")
                .and_then(|s| s.sim("switches"))
                .ok()
                .map(Switches::parse)
                .transpose()?,
            charging: crate::sensors::battery::Config::parse(model.node)?
                .map(|power| {
                    Ok::<_, Error>(crate::dock::RobotSide {
                        power,
                        receivers: crate::dock::ir_paths::Receivers::parse(model.node)?,
                        pads: pads.ok_or_else(|| {
                            Error::damaged("sim:charging_contacts: needs left and right")
                        })?,
                        pad_size: model
                            .sim("sensors")?
                            .sim("charging_contacts")?
                            .sim("size")?
                            .numbers()?,
                    })
                })
                .transpose()?,
            board,
            processors,
            tightly_coupled,
            track: 2.0 * left_y,
            model: mechanical,
        };
        // The S50's board has its figures read and checked with the description.
        if super::board_wired(&robot) && robot.topology() == Topology::Distributed {
            crate::robot_classes::roborock_s50::wiring::pinout::Pinout::resolve(&robot)?;
            robot.power_circuit = robot
                .charging
                .is_some()
                .then(|| {
                    crate::robot_classes::roborock_s50::wiring::power::PowerCircuit::parse(
                        model.node,
                    )
                })
                .transpose()?;
        }
        Ok(robot)
    }
}
