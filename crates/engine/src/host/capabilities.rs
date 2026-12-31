// SPDX-License-Identifier: Apache-2.0
//! What each kind of session of a robot implements: its operations, channels,
//! signals and buttons, and the faults its parts can have.
use super::*;
use crate::robot_classes::{emulated_pair, CommandLink};
use sweepersim_error::Error;

/// The fault and disturbance kinds, each with its targets and numeric
/// parameters, for `Input::Fault` with a `FaultTarget::ModelPart`.
pub fn fault_kinds() -> &'static [(
    &'static str,
    &'static [&'static str],
    &'static [&'static str],
)] {
    crate::physics::disturbances::KINDS
}

/// The targets of a fault of `kind`, whose list in [`fault_kinds`] is
/// `listed`, on `robot`: those of the parts it has.
pub fn fault_targets<'a>(kind: &str, listed: &[&'a str], robot: &'a RobotFacts) -> Vec<&'a str> {
    let has = |target: &&str| match *target {
        "wall_follow" => robot.wall_follow,
        "lidar" => robot.lidar.is_some(),
        "imu" => robot.imu,
        "cap" => robot.cap_switch,
        // One processor has no link to disturb.
        _ if target.starts_with("dock_ir.") => robot.dock_ir,
        _ if target.starts_with("link_") => !robot.direct,
        _ => Removable::ALL
            .iter()
            .find(|part| part.id() == *target)
            .is_none_or(|part| robot.removable_parts.contains(part)),
    };
    let mut targets =
        crate::physics::disturbances::targets(kind, listed, &robot.slots, &robot.floor_sensors);
    targets.retain(has);
    targets
}

pub(crate) fn all_faults() -> BTreeSet<String> {
    fault_kinds().iter().map(|k| k.0.to_string()).collect()
}

pub(crate) fn channel(
    id: &str,
    slot: Option<&str>,
    kind: ChannelKind,
    can_inject: bool,
) -> ChannelDescriptor {
    ChannelDescriptor {
        id: ChannelId(id.into()),
        aliases: Vec::new(),
        domain: slot.map_or(Domain::World, |s| Domain::Slot(SlotId(s.into()))),
        kind,
        can_inject,
    }
}

pub(crate) fn signal(id: &str, layer: SignalLayer, unit: &str) -> SignalDescriptor {
    SignalDescriptor {
        id: SignalId(id.into()),
        layer,
        unit: unit.into(),
    }
}

pub(crate) fn buttons(keys: &[&str]) -> BTreeSet<String> {
    keys.iter().map(|&key| key.into()).collect()
}

pub(crate) fn slots(
    execution: Execution,
    names: &[String; 2],
) -> BTreeMap<SlotId, SlotCapabilities> {
    names
        .iter()
        .map(|slot| {
            let caps = SlotCapabilities {
                execution,
                operations: BTreeSet::new(),
            };
            (SlotId(slot.clone()), caps)
        })
        .collect()
}

/// What the native adapter implements for the robot `value` names.
pub fn native_capabilities(value: Option<&str>) -> Result<Capabilities, Error> {
    Ok(native_for(&chosen(value)?.robot))
}

pub(super) fn native_for(robot: &Robot) -> Capabilities {
    use SessionOperation::*;
    let library = SlotCapabilities {
        execution: Execution::Native,
        operations: BTreeSet::new(),
    };
    Capabilities {
        operations: [
            Start,
            RunUntil,
            Resume,
            Pause,
            Stop,
            Reset,
            SetPace,
            Step,
            Observation,
            Metrics,
            Events,
            ConfigureTrace,
            Inject,
        ]
        .into_iter()
        .collect(),
        deadlines: DeadlineSupport::Any {
            resolution: VirtualDuration(MS),
        },
        input_landing: LandingSupport::Any {
            resolution: VirtualDuration(MS),
        },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        slots: robot
            .processors
            .iter()
            .filter(|p| p.role != Role::Neither)
            .map(|p| (SlotId(p.name.clone()), library.clone()))
            .collect(),
        channels: robot
            .buttons()
            .iter()
            .map(|key| {
                channel(
                    &format!("panel.key.{key}"),
                    None,
                    ChannelKind::DigitalLine,
                    false,
                )
            })
            // What a firmware library prints.
            .chain(
                crate::description::lanes(&robot.processors)
                    .iter()
                    .map(String::as_str)
                    .chain([crate::description::ALL])
                    .map(|slot| {
                        channel(
                            &format!("{slot}.console"),
                            None,
                            ChannelKind::ByteStream(Direction::Tx),
                            false,
                        )
                    }),
            )
            .collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: robot.slot(Role::Motion).map(|name| SlotId(name.into())),
        sync_step: true,
        native_tick: true,
        // The turret cap's switch is an input of firmware sessions only.
        buttons: buttons(&robot.buttons())
            .into_iter()
            .chain(robot.model.lds_cap_trigger.map(|_| "cap".into()))
            .collect(),
        fault_kinds: all_faults(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: None,
    }
}

/// What the emulated adapter implements for the robot `value` names, when its
/// Start/Clean press may be asked for at `start_press_at`; or why it has no
/// emulated processor.
pub fn emulated_capabilities(
    value: Option<&str>,
    start_press_at: Option<VirtualTime>,
) -> Result<Result<Capabilities, Error>, Error> {
    let robot = chosen(value)?.robot;
    if let Some(why) = crate::description::libraries_only(&robot) {
        return Ok(Err(Error::unsupported(why)));
    }
    Ok(match robot.topology() {
        Topology::Distributed => emulated_pair(&robot)
            .map(|pair| (pair.capabilities)(&robot, start_press_at))
            .ok_or_else(|| Error::unsupported(crate::description::board_refusal())),
        // Its one processor boots its flash image.
        Topology::Direct => {
            let slot = SlotCapabilities {
                execution: Execution::Emulated,
                operations: BTreeSet::new(),
            };
            let slots = crate::description::lanes(&robot.processors)
                .into_iter()
                .map(|id| (SlotId(id), slot.clone()));
            Ok(of_images(
                &robot,
                slots.collect(),
                (class_of(robot.board.as_deref()).link)(&robot),
            ))
        }
    })
}

/// What a session of one virtualised processor implements. Its own image's
/// registers and memory can be read.
pub(super) fn images_for(config: &SessionConfig, robot: &Robot) -> Capabilities {
    let flash =
        |image: &SlotImage| matches!(image.artifacts(), Some(ImageArtifacts::FlashImage(_)));
    // The programs of the flash image are what talks over the command link.
    let link = config
        .slots
        .values()
        .any(flash)
        .then(|| (class_of(robot.board.as_deref()).link)(robot))
        .flatten();
    let slot = |image: &SlotImage| SlotCapabilities {
        execution: Execution::Emulated,
        operations: match image {
            SlotImage::Custom { .. } => {
                [SlotOperation::Registers, SlotOperation::ReadPhysicalMemory].into()
            }
            _ => BTreeSet::new(),
        },
    };
    of_images(
        robot,
        config
            .slots
            .iter()
            .map(|(id, image)| (id.clone(), slot(image)))
            .collect(),
        link,
    )
}

fn of_images(
    robot: &Robot,
    slots: BTreeMap<SlotId, SlotCapabilities>,
    link: Option<CommandLink>,
) -> Capabilities {
    use SessionOperation::*;
    let tx = ChannelKind::ByteStream(Direction::Tx);
    Capabilities {
        operations: [
            Start,
            RunUntil,
            Resume,
            Pause,
            Stop,
            SetPace,
            Step,
            Observation,
            Metrics,
            Events,
            ConfigureTrace,
            Inject,
        ]
        .into_iter()
        .collect(),
        deadlines: DeadlineSupport::Any {
            resolution: VirtualDuration(MS),
        },
        input_landing: LandingSupport::Any {
            resolution: VirtualDuration(MS),
        },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        channels: slots
            .keys()
            .map(|id| channel(&format!("{}.console", id.0), Some(&id.0), tx, false))
            .chain(
                link.iter()
                    .map(|link| channel(&link.console, Some(&link.slot), tx, false)),
            )
            .collect(),
        slots,
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: None,
        sync_step: true,
        native_tick: false,
        buttons: buttons(&robot.buttons()),
        // One processor: no link, nothing to halt, and no switch under the
        // scanner's cap.
        fault_kinds: all_faults()
            .into_iter()
            .filter(|k| !k.starts_with("link_") && k != "processor_halt" && k != "cap_pressed")
            .collect(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: link.as_ref().map_or(&[], |link| link.commands),
        mcu_console: link.map(|link| ChannelId(link.console)),
    }
}
