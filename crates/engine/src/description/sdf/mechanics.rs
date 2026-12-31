// SPDX-License-Identifier: Apache-2.0
//! Links, joints and the floor: the model the physics moves, and the tools
//! it carries.
use super::*;
use sweepersim_error::{Context, Error};

/// A joint limit at least this large stands for no limit: SDF writes an
/// unlimited axis as ±1e16.
pub(super) const UNLIMITED: f64 = 1e15;

impl Model {
    pub fn parse(text: &str) -> Result<Self, Error> {
        let document =
            Document::parse(text).map_err(|e| Error::damaged(e.to_string()).caused_by(e))?;
        let model = Element::root(Element::root(document.root_element()).child("model")?.node);
        let name = model.name().to_string();

        let mut links = Vec::new();
        for link in model.all("link") {
            if links.iter().any(|l: &Link| l.name == link.name()) {
                return Err(Error::damaged(format!("{}: duplicate name", link.path)));
            }
            links.push(Link::parse(&link)?);
        }
        let find = |element: &Element, tag: &str| -> Result<usize, Error> {
            let at = element.child(tag)?;
            let name = at.node.text().unwrap_or_default().trim();
            links
                .iter()
                .position(|l| l.name == name)
                .ok_or_else(|| Error::damaged(format!("{}: no link named {name:?}", at.path)))
        };

        let mut joints = Vec::new();
        for joint in model.all("joint") {
            if joints.iter().any(|j: &Joint| j.name == joint.name()) {
                return Err(Error::damaged(format!("{}: duplicate name", joint.path)));
            }
            let (parent, child) = (find(&joint, "parent")?, find(&joint, "child")?);
            joints.push(Joint::parse(&joint, parent, child, &links[child])?);
        }
        let root = tree_root(&links, &joints).context(format!("model {name}"))?;
        if root != 0 {
            return Err(Error::damaged(format!(
                "model {name}: the root link must come first"
            )));
        }

        let mut sensors = Vec::new();
        for (index, link) in model.all("link").enumerate() {
            for sensor in link.all("sensor") {
                sensors.push(Sensor::parse(&sensor, index)?);
            }
        }

        // The physics reads each as a ray down to the floor.
        let floor = sensors
            .iter()
            .filter(|s: &&Sensor| s.name.starts_with("cliff_"));
        if let Some(other) = floor.clone().find(|s| s.kind != "lidar") {
            return Err(Error::damaged(format!(
                "{} is a {}: a floor sensor is a ray sensor (type lidar)",
                other.name, other.kind
            )));
        }
        let most = crate::pins::CLIFF_MAX;
        if floor.count() > most {
            return Err(Error::damaged(format!(
                "a robot has at most {most} floor sensors (names starting cliff_)"
            )));
        }

        // The parts the dynamics drives or reads by name.
        let joint = |name: &str, kind: JointKind| -> Result<(Element, &Joint), Error> {
            let element = model.named("joint", name)?;
            match joints.iter().find(|j| j.name == name) {
                Some(joint) if joint.kind == kind => Ok((element, joint)),
                _ => Err(Error::damaged(format!(
                    "{}: must be {}",
                    element.path,
                    format!("{kind:?}").to_lowercase()
                ))),
            }
        };
        joint("caster_swivel", JointKind::Revolute)?;
        let (bumper, bumper_joint) = joint("front_bumper_slide", JointKind::Prismatic)?;
        let bumper_trigger = bumper.sim_num("trigger_displacement")?;
        let bumper_release = match bumper.sim("release_displacement") {
            Ok(e) => e.number()?,
            Err(_) => bumper_trigger,
        };
        if !(bumper_release > 0.0 && bumper_release <= bumper_trigger) {
            return Err(Error::damaged(format!(
                "{}/sim:release_displacement: must be positive and at most the trigger",
                bumper.path
            )));
        }
        let bumper_coverage = bumper.sim_num("angular_coverage_rad")?;
        if !(bumper_coverage > 0.0 && bumper_coverage <= std::f64::consts::TAU + 1e-6) {
            return Err(Error::damaged(format!(
                "{}/sim:angular_coverage_rad: must be within (0, 2π]",
                bumper.path
            )));
        }
        let bumper_switches = [
            bumper.sim("left_switch_angle_range")?.numbers()?,
            bumper.sim("right_switch_angle_range")?.numbers()?,
        ];
        let shell = &links[bumper_joint.child];
        if !shell
            .collisions
            .iter()
            .any(|c| c.name == "shell" && matches!(c.shape, Shape::Cylinder { .. }))
        {
            return Err(Error::damaged(format!(
                "link {}: needs a cylinder collision named shell",
                shell.name
            )));
        }
        let mut wheel_drop_trigger = [0.0; 2];
        let mut encoder_ticks = [0.0; 2];
        let mut encoder_rate = [None; 2];
        for (i, side) in ["left", "right"].into_iter().enumerate() {
            let (drive, motor) = joint(&format!("drive_{side}"), JointKind::Revolute)?;
            let name = format!("suspension_{side}");
            let suspension = model.named("joint", &name)?;
            let hung = joints.iter().find(|j| j.name == name).expect("named above");
            // A slide, or an arm whose pivot lies ahead of the axle or behind
            // it and whose positive angle lifts the wheel.
            let fits = match hung.kind {
                JointKind::Prismatic => true,
                JointKind::Revolute => {
                    hung.axis[0].abs() < 1e-5
                        && hung.axis[2].abs() < 1e-5
                        && hung.travel(motor.origin).lever() > 1e-3
                }
                JointKind::Fixed => false,
            };
            if !fits {
                return Err(Error::damaged(format!(
                    "{}: must be prismatic, or revolute about a sideways axis through a pivot \
                     ahead of the wheel or behind it, positive lifting the wheel",
                    suspension.path
                )));
            }
            wheel_drop_trigger[i] = suspension.sim_num("wheel_drop_switch_trigger")?;
            encoder_ticks[i] = drive
                .sim("encoder")?
                .sim_num("ticks_per_wheel_revolution")?;
            encoder_rate[i] = drive
                .sim("encoder")?
                .sim("sample_rate_hz")
                .ok()
                .map(|e| e.number())
                .transpose()?;
            drive.sim("rotor_inertia")?;
            if !(motor.effort > Some(0.0) && motor.damping > 0.0) {
                return Err(Error::damaged(format!(
                    "{}: a drive needs a positive effort and damping",
                    drive.path
                )));
            }
            let wheel = &links[motor.child];
            match wheel.collisions.iter().find(|c| c.name == "tyre") {
                Some(Collision {
                    shape: Shape::Cylinder { .. },
                    ..
                }) => {}
                _ => {
                    return Err(Error::damaged(format!(
                        "link {}: needs a cylinder collision named tyre",
                        wheel.name
                    )))
                }
            }
        }
        let lds_cap_trigger = match model.named("joint", "lds_cap_press") {
            Ok(_) => Some(
                joint("lds_cap_press", JointKind::Prismatic)?
                    .0
                    .sim_num("trigger_displacement")?,
            ),
            Err(_) => None,
        };

        let profile = match declaration(&model, "profile", &[], None)? {
            Some(e) => e
                .node
                .text()
                .and_then(|t| t.trim().parse().ok())
                .ok_or_else(|| Error::damaged(format!("{}: expected a whole number", e.path)))?,
            None => 0,
        };

        Ok(Self {
            name,
            profile,
            links,
            joints,
            sensors,
            bumper_trigger,
            bumper_release,
            bumper_coverage,
            bumper_switches,
            wheel_drop_trigger,
            wheel_motor: model
                .sim("wheel_motor")
                .ok()
                .map(WheelMotor::parse)
                .transpose()?,
            encoder_ticks,
            encoder_rate,
            dock_receivers: dock_receivers(&model)?,
            main_brush: main_brush(&model)?,
            side_brushes: side_brushes(&model)?,
            lds_cap_trigger,
            floor_friction: floor_friction(&model)?,
        })
    }
}

/// The link that is no joint's child, after checking that the joints join
/// all links into one tree.
pub(super) fn tree_root(links: &[Link], joints: &[Joint]) -> Result<usize, Error> {
    let mut parent = vec![None; links.len()];
    for joint in joints {
        if joint.parent == joint.child || parent[joint.child].replace(joint.parent).is_some() {
            return Err(Error::damaged(format!(
                "link {} has more than one parent",
                links[joint.child].name
            )));
        }
    }
    let mut roots = (0..links.len()).filter(|&i| parent[i].is_none());
    let (Some(root), None) = (roots.next(), roots.next()) else {
        return Err(Error::damaged(
            "the joints must join all links into one tree",
        ));
    };
    for start in 0..links.len() {
        let (mut at, mut hops) = (start, 0);
        while let Some(up) = parent[at] {
            (at, hops) = (up, hops + 1);
            if hops > links.len() {
                return Err(Error::damaged(format!(
                    "link {} is part of a loop",
                    links[start].name
                )));
            }
        }
    }
    Ok(root)
}

impl Link {
    pub(super) fn parse(link: &Element) -> Result<Self, Error> {
        let inertial = link.child("inertial")?;
        let moments = inertial.child("inertia")?;
        for product in ["ixy", "ixz", "iyz"] {
            if let Some(value) = moments.optional(product)? {
                if value != 0.0 {
                    return Err(Error::damaged(format!(
                        "{}/{product}: products of inertia are not supported",
                        moments.path
                    )));
                }
            }
        }
        let mass = inertial.num("mass")?;
        let inertia = [
            moments.num("ixx")?,
            moments.num("iyy")?,
            moments.num("izz")?,
        ];
        if !(mass > 0.0) || inertia.iter().any(|i| !(*i > 0.0)) {
            return Err(Error::damaged(format!(
                "{}: mass and inertia must be positive",
                inertial.path
            )));
        }
        let mut collisions = Vec::new();
        for collision in link.all("collision") {
            let geometry = collision.child("geometry")?;
            let shape = geometry
                .elements()
                .next()
                .ok_or_else(|| Error::damaged(format!("{}: empty", geometry.path)))?;
            let shape = match shape.tag() {
                "cylinder" => Shape::Cylinder {
                    radius: shape.num("radius")?,
                    length: shape.num("length")?,
                },
                "sphere" => Shape::Sphere {
                    radius: shape.num("radius")?,
                },
                "box" => Shape::Box {
                    size: shape.child("size")?.numbers()?,
                },
                _ => return Err(Error::damaged(format!("{}: unsupported shape", shape.path))),
            };
            let size = match shape {
                Shape::Cylinder { radius, length } => [radius, length, 1.0],
                Shape::Sphere { radius } => [radius; 3],
                Shape::Box { size } => size,
            };
            if size.iter().any(|s| !(*s > 0.0)) {
                return Err(Error::damaged(format!(
                    "{}: dimensions must be positive",
                    geometry.path
                )));
            }
            let bearing_offset = match collision.sim("bearing_offset") {
                Ok(element) => {
                    let value = element.number()?;
                    // Only a cylinder has a width to bear on.
                    let half = match shape {
                        Shape::Cylinder { length, .. } => length / 2.0,
                        _ => 0.0,
                    };
                    if !(value.abs() <= half) {
                        return Err(Error::damaged(format!(
                            "{}: must lie within the width of a cylinder",
                            element.path
                        )));
                    }
                    value
                }
                Err(_) => 0.0,
            };
            collisions.push(Collision {
                name: collision.name().to_string(),
                pose: collision.pose()?,
                shape,
                mu: collision
                    .optional("surface/friction/ode/mu")?
                    .unwrap_or(1.0),
                bearing_offset,
            });
        }
        Ok(Self {
            name: link.name().to_string(),
            pose: link.pose()?,
            mass,
            inertial: inertial.pose()?,
            inertia,
            collisions,
        })
    }
}

impl Joint {
    pub(super) fn parse(
        joint: &Element,
        parent: usize,
        child: usize,
        link: &Link,
    ) -> Result<Self, Error> {
        let kind_name = joint.node.attribute("type").unwrap_or_default();
        let kind = match kind_name {
            "revolute" | "continuous" => JointKind::Revolute,
            "prismatic" => JointKind::Prismatic,
            "fixed" => JointKind::Fixed,
            other => {
                return Err(Error::damaged(format!(
                    "{}: unsupported joint type {other:?}",
                    joint.path
                )))
            }
        };
        // The joint frame sits in the child link's frame; the axis is given
        // in the joint frame unless it says it is in the model frame.
        let pose = joint.pose()?;
        let frame = rotation(link.pose);
        let offset = rotate(&frame, [pose[0], pose[1], pose[2]]);
        let origin = std::array::from_fn(|i| link.pose[i] + offset[i]);
        let mut axis = [0.0; 3];
        let mut limits = None;
        if kind != JointKind::Fixed {
            let xyz = joint.child("axis/xyz")?;
            let local: [f64; 3] = xyz.numbers()?;
            let length = local.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !(length > 0.0) {
                return Err(Error::damaged(format!(
                    "{}: the axis must not be zero",
                    xyz.path
                )));
            }
            let local = local.map(|v| v / length);
            axis = match xyz.node.attribute("expressed_in") {
                None | Some("") => rotate(&frame, rotate(&rotation(pose), local)),
                Some("__model__") => local,
                Some(other) => {
                    return Err(Error::damaged(format!(
                        "{}: unsupported frame {other:?}",
                        xyz.path
                    )))
                }
            };
            let range = [
                joint.optional("axis/limit/lower")?,
                joint.optional("axis/limit/upper")?,
            ];
            limits = match (kind, range) {
                // A continuous joint ignores its limits.
                _ if kind_name == "continuous" => None,
                // SDF's ±1e16 is no limit. A finite range, a multi-turn one
                // included, limits the joint: its coordinate counts turns.
                (JointKind::Revolute, [Some(lo), Some(hi)])
                    if lo <= -UNLIMITED && hi >= UNLIMITED =>
                {
                    None
                }
                (JointKind::Revolute, [None, None]) => None,
                (_, [Some(lo), Some(hi)]) if lo <= 0.0 && 0.0 <= hi => Some([lo, hi]),
                _ => {
                    return Err(Error::damaged(format!(
                        "{}/axis/limit: needs a lower and an upper limit around the model pose",
                        joint.path
                    )))
                }
            };
        }
        let rotor_inertia = match joint.sim("rotor_inertia") {
            Ok(element) => element.number()?,
            Err(_) => 0.0,
        };
        if rotor_inertia < 0.0 {
            return Err(Error::damaged(format!(
                "{}/sim:rotor_inertia: must not be negative",
                joint.path
            )));
        }
        let dynamics = |tag: &str| -> Result<f64, Error> {
            let value = joint
                .optional(&format!("axis/dynamics/{tag}"))?
                .unwrap_or(0.0);
            if value < 0.0 && tag != "spring_reference" {
                return Err(Error::damaged(format!(
                    "{}/axis/dynamics/{tag}: must not be negative",
                    joint.path
                )));
            }
            Ok(value)
        };
        Ok(Self {
            name: joint.name().to_string(),
            kind,
            parent,
            child,
            origin,
            axis,
            limits,
            effort: joint.optional("axis/limit/effort")?,
            velocity: joint.optional("axis/limit/velocity")?,
            damping: dynamics("damping")?,
            friction: dynamics("friction")?,
            spring_stiffness: dynamics("spring_stiffness")?,
            spring_reference: dynamics("spring_reference")?,
            rotor_inertia,
        })
    }
}

/// `sim:floor_friction`: named surfaces with static and kinetic friction.
pub(super) fn floor_friction(model: &Element) -> Result<Vec<(String, [f64; 2])>, Error> {
    let mut surfaces = Vec::new();
    for surface in model.sim("floor_friction")?.elements() {
        surfaces.push((
            surface.tag().to_string(),
            [
                surface.sim_num("mu_static")?,
                surface.sim_num("mu_kinetic")?,
            ],
        ));
    }
    Ok(surfaces)
}

/// Whether `sim:mop_module` says `tag` is true.
pub(super) fn mop_says(model: &Element, tag: &str) -> bool {
    model
        .sim("cleaning_mechanisms")
        .and_then(|tools| tools.sim("mop_module"))
        .and_then(|mop| mop.sim(tag))
        .is_ok_and(|v| v.node.text().is_some_and(|t| t.trim() == "true"))
}

/// A figure of a brush, which must be above zero.
fn brush_figure(brush: &Element, tag: &str) -> Result<f64, Error> {
    let number = brush.sim_num(tag)?;
    if number > 0.0 {
        Ok(number)
    } else {
        Err(Error::damaged(format!(
            "{}/sim:{tag}: must be positive",
            brush.path
        )))
    }
}

/// The main brush that sweeps: a drawing takes its place and width.
pub(super) fn main_brush(model: &Element) -> Result<Option<crate::session::MainBrush>, Error> {
    let Ok(tools) = model.sim("cleaning_mechanisms") else {
        return Ok(None);
    };
    let covered = mop_says(model, "attached") && mop_says(model, "disables_main_brush");
    let Some(brush) = tools.sim("main_brush").ok().filter(|_| !covered) else {
        return Ok(None);
    };
    Ok(Some(crate::session::MainBrush {
        position: brush.sim("position")?.numbers()?,
        width: brush_figure(&brush, "width")?,
        rpm: brush_figure(&brush, "rpm")?,
    }))
}

/// The side brushes: one of `sim:side_brush`, or a pair of `sim:side_brushes`.
/// Without `sim:blades` a brush has three, one of them ahead.
pub(super) fn side_brushes(model: &Element) -> Result<Vec<crate::session::SideBrush>, Error> {
    let Ok(tools) = model.sim("cleaning_mechanisms") else {
        return Ok(Vec::new());
    };
    let mut brushes = Vec::new();
    for brush in ["side_brush", "side_brushes"]
        .iter()
        .filter_map(|tag| tools.sim(tag).ok())
    {
        let sweep_radius = brush_figure(&brush, "sweep_radius")?;
        let rpm_normal = brush_figure(&brush, "rpm_normal")?;
        let rpm_wall_follow = brush_figure(&brush, "rpm_wall_follow")?;
        let blades = match brush.sim("blades") {
            Ok(item) => {
                let n = item.number()?;
                if n.fract() != 0.0 || !(1.0..=crate::view::BLADES as f64).contains(&n) {
                    return Err(Error::damaged(format!(
                        "{}: a side brush has 1 to {} blades",
                        item.path,
                        crate::view::BLADES
                    )));
                }
                n as u8
            }
            Err(_) => 3,
        };
        let blade_yaw = brush
            .sim("blade_yaw")
            .map_or(Ok(0.0), |item| item.number())?;
        let before = brushes.len();
        for place in ["position", "left_position", "right_position"] {
            if let Ok(position) = brush.sim(place) {
                brushes.push(crate::session::SideBrush {
                    position: position.numbers()?,
                    sweep_radius,
                    rpm_normal,
                    rpm_wall_follow,
                    blades,
                    blade_yaw,
                });
            }
        }
        if brushes.len() == before {
            return Err(Error::damaged(format!("{}: has no position", brush.path)));
        }
    }
    Ok(brushes)
}

/// The two speed limits of `sim:actuators_and_dynamics`, where it gives both.
pub(super) fn drive_limits(model: &Element) -> Result<Option<[f64; 2]>, Error> {
    let Ok(drives) = model.sim("actuators_and_dynamics") else {
        return Ok(None);
    };
    let figure = |tag: &str| match drives.sim(tag) {
        Ok(element) => element.number().map(Some),
        Err(_) => Ok(None),
    };
    Ok(figure("max_linear_velocity_firmware")?
        .zip(figure("max_angular_velocity")?)
        .map(|(v, w)| [v, w]))
}
