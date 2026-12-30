// SPDX-License-Identifier: Apache-2.0
//! What each kind of session of a robot implements: its operations, channels,
//! signals and buttons, and the faults its parts can have.
use super::*;

/// The fault and disturbance kinds, each with its targets and numeric
/// parameters, for `Input::Fault` with a `FaultTarget::ModelPart`.
pub fn fault_kinds() -> &'static [(&'static str, &'static [&'static str], &'static [&'static str])] {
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
        _ => Removable::ALL.iter().find(|part| part.id() == *target).is_none_or(|part| robot.removable_parts.contains(part)),
    };
    let mut targets = crate::physics::disturbances::targets(kind, listed, &robot.slots, &robot.floor_sensors);
    targets.retain(has);
    targets
}

fn all_faults() -> BTreeSet<String> {
    fault_kinds().iter().map(|k| k.0.to_string()).collect()
}

fn channel(id: &str, slot: Option<&str>, kind: ChannelKind, can_inject: bool) -> ChannelDescriptor {
    ChannelDescriptor {
        id: ChannelId(id.into()),
        aliases: Vec::new(),
        domain: slot.map_or(Domain::World, |s| Domain::Slot(SlotId(s.into()))),
        kind,
        can_inject,
    }
}

fn signal(id: &str, layer: SignalLayer, unit: &str) -> SignalDescriptor {
    SignalDescriptor { id: SignalId(id.into()), layer, unit: unit.into() }
}

fn buttons(keys: &[&str]) -> BTreeSet<String> {
    keys.iter().map(|&key| key.into()).collect()
}

/// The emulated board's channels and signals are named after its Linux
/// processor (`ap.`) and its MCU (`mcu.`): the same ids after the slot names
/// the description gives them, navigating one first.
pub(crate) fn on_slots(id: &str, slots: &[String; 2]) -> String {
    [("ap.", &slots[0]), ("mcu.", &slots[1])]
        .into_iter()
        .find_map(|(wire, slot)| Some(format!("{slot}.{}", id.strip_prefix(wire)?)))
        .unwrap_or_else(|| id.into())
}

/// The emulated board's two slots; its own names for a robot without them.
pub(crate) fn board_slots(robot: &Robot) -> [String; 2] {
    <[String; 2]>::try_from(crate::description::lanes(&robot.processors)).unwrap_or_else(|_| ["ap".into(), "mcu".into()])
}

fn slots(execution: Execution, names: &[String; 2]) -> BTreeMap<SlotId, SlotCapabilities> {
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
pub fn native_capabilities(value: Option<&str>) -> Result<Capabilities, String> {
    Ok(native_for(&chosen(value)?.robot))
}

pub(super) fn native_for(robot: &Robot) -> Capabilities {
    use SessionOperation::*;
    let library = SlotCapabilities {
        execution: Execution::Native,
        operations: BTreeSet::new(),
    };
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, Reset, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        slots: robot.processors.iter().filter(|p| p.role != Role::Neither)
            .map(|p| (SlotId(p.name.clone()), library.clone())).collect(),
        channels: ["start", "dock", "spot"]
            .iter()
            .map(|key| channel(&format!("panel.key.{key}"), None, ChannelKind::DigitalLine, false))
            // What a firmware library prints.
            .chain(crate::description::lanes(&robot.processors).iter().map(String::as_str).chain([crate::description::ALL]).map(
                |slot| channel(&format!("{slot}.console"), None, ChannelKind::ByteStream(Direction::Tx), false),
            ))
            .collect(),
        signals: vec![
            signal("wheel.left.duty", SignalLayer::Actuator, "1"),
            signal("wheel.right.duty", SignalLayer::Actuator, "1"),
        ],
        focus_mcu: robot.slot(Role::Motion).map(|name| SlotId(name.into())),
        // A control tick contains four physics integrations.
        sync_step: true,
        native_tick: true,
        // The turret cap's switch is an input of firmware sessions only.
        buttons: buttons(&robot.buttons()).into_iter().chain(["cap".into()]).collect(),
        fault_kinds: all_faults(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: None,
    }
}

/// What the emulated adapter implements for the robot `value` names, when its
/// Start/Clean press may be asked for at `start_press_at`.
pub fn emulated_capabilities(value: Option<&str>, start_press_at: Option<VirtualTime>) -> Result<Capabilities, String> {
    Ok(emulated_for(&board_slots(&chosen(value)?.robot), start_press_at))
}

pub(super) fn emulated_for(names: &[String; 2], start_press_at: Option<VirtualTime>) -> Capabilities {
    use SessionOperation::*;
    let tx = ChannelKind::ByteStream(Direction::Tx);
    let rx = ChannelKind::ByteStream(Direction::Rx);
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::ConfiguredEnd,
        input_landing: LandingSupport::NextBoundary { preloaded: start_press_at.into_iter().collect() },
        pace_while_running: false,
        pace_factors: false,
        event_timing: StampTiming::Exact,
        slots: slots(Execution::Emulated, names),
        channels: vec![
            channel(&on_slots("ap.uart0.tx", names), Some(&names[0]), tx, false),
            channel(&on_slots("ap.uart0.rx", names), Some(&names[0]), rx, true),
            channel(&on_slots("mcu.usart1.tx", names), Some(&names[1]), tx, false),
            channel(&on_slots("mcu.usart2.tx", names), Some(&names[1]), tx, false),
            channel(&on_slots("mcu.usart2.rx", names), Some(&names[1]), rx, false),
            channel(&on_slots("mcu.spi2", names), Some(&names[1]), ChannelKind::SpiExchange, false),
            channel(&on_slots("mcu.imu.drdy", names), Some(&names[1]), ChannelKind::DigitalLine, false),
            channel(&on_slots("mcu.encoder.left", names), Some(&names[1]), ChannelKind::Encoder, false),
            channel(&on_slots("mcu.encoder.right", names), Some(&names[1]), ChannelKind::Encoder, false),
        ],
        signals: vec![
            signal("lidar.rays", SignalLayer::Sensor, "rays"),
            signal("lidar.data", SignalLayer::Sensor, "on"),
            signal("lidar.sent", SignalLayer::Sensor, "frames"),
            signal("lidar.skipped", SignalLayer::Sensor, "frames"),
            signal("lidar.motor", SignalLayer::Actuator, "on"),
            signal("lidar.drive", SignalLayer::Actuator, "1"),
            signal("lidar.rpm", SignalLayer::GroundTruth, "rpm"),
            signal(&on_slots("mcu.led.pwm_pct", names), SignalLayer::Actuator, "%"),
        ],
        focus_mcu: Some(SlotId(names[1].clone())),
        sync_step: false,
        native_tick: false,
        buttons: buttons(&["start", "dock", "spot"]),
        // The processor link and halts belong to firmware sessions.
        fault_kinds: all_faults().into_iter().filter(|k| !k.starts_with("link_") && k != "processor_halt").collect(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: Some(ChannelId(on_slots("mcu.usart1.tx", names))),
    }
}

/// What a session of the emulated board's MCU alone implements, with the slot
/// names `names` and the chip `image`; only its stand-in drives it.
pub(super) fn alone_for(names: &[String; 2], image: &SlotImage, stand_in: bool) -> Capabilities {
    use SessionOperation::*;
    let mcu = names[1].as_str();
    let link = on_slots("mcu.usart2.rx", names);
    let console = on_slots("mcu.usart1.rx", names);
    let whole = emulated_for(names, None);
    let mut slot = slots(Execution::Emulated, names);
    slot.retain(|id, _| id.0 == mcu);
    // Only an image its owner calls their own can be read back.
    if matches!(image, SlotImage::Custom { .. }) {
        let operations = &mut slot.get_mut(&SlotId(mcu.into())).expect("the MCU's slot").operations;
        operations.extend([SlotOperation::Registers, SlotOperation::ReadPhysicalMemory]);
    }
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        sync_step: true,
        slots: slot,
        channels: whole
            .channels
            .into_iter()
            .filter(|c| c.domain == Domain::Slot(SlotId(mcu.into())))
            // The stand-in's link and the service console take bytes too.
            .map(|c| ChannelDescriptor { can_inject: c.id.0 == link, ..c })
            .chain([channel(&console, Some(mcu), ChannelKind::ByteStream(Direction::Rx), true)])
            .collect(),
        signals: vec![signal(&on_slots("mcu.led.pwm_pct", names), SignalLayer::Actuator, "%")],
        // Placed by hand in a scene with room, and its own switches.
        fault_kinds: ["place", "bin_removed", "cap_pressed"].map(String::from).into(),
        drive: stand_in,
        milestones: [Milestone::McuReply, Milestone::ImuRead].into(),
        ..whole
    }
}

/// What a session of one virtualised processor implements. Its own image's
/// registers and memory can be read.
pub(super) fn images_for(config: &SessionConfig, robot: &Robot) -> Capabilities {
    use SessionOperation::*;
    let flash = |image: &SlotImage| matches!(image.artifacts(), Some(ImageArtifacts::FlashImage(_)));
    // The programs of the flash image are what talks over the command link.
    let link = config.slots.values().any(flash).then(|| (class_of(robot.board.as_deref()).link)(robot)).flatten();
    let slot = |image: &SlotImage| SlotCapabilities {
        execution: Execution::Emulated,
        operations: match image {
            SlotImage::Custom { .. } => [SlotOperation::Registers, SlotOperation::ReadPhysicalMemory].into(),
            _ => BTreeSet::new(),
        },
    };
    let tx = ChannelKind::ByteStream(Direction::Tx);
    Capabilities {
        operations: [Start, RunUntil, Resume, Pause, Stop, SetPace, Step, Observation, Metrics, Events, ConfigureTrace, Inject]
            .into_iter()
            .collect(),
        deadlines: DeadlineSupport::Any { resolution: VirtualDuration(MS) },
        input_landing: LandingSupport::Any { resolution: VirtualDuration(MS) },
        pace_while_running: true,
        pace_factors: true,
        event_timing: StampTiming::Exact,
        slots: config.slots.iter().map(|(id, image)| (id.clone(), slot(image))).collect(),
        channels: config
            .slots
            .keys()
            .map(|id| channel(&format!("{}.console", id.0), Some(&id.0), tx, false))
            .chain(link.iter().map(|link| channel(&link.console, Some(&link.slot), tx, false)))
            .collect(),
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
