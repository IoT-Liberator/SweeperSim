// SPDX-License-Identifier: Apache-2.0
//! What sessions of the S50's emulated board implement, both chips or its MCU
//! alone, and the slot names its channels and signals carry.

use crate::{
    description::Robot,
    host::{all_faults, buttons, channel, signal, slots},
    session::*,
};
use std::collections::BTreeSet;

const MS: u64 = 1_000_000;

/// The emulated board's channels and signals are named after its Linux
/// processor (`ap.`) and its MCU (`mcu.`): the same ids after the slot names
/// the description gives them, navigating one first.
pub(crate) fn on_slots(id: &str, slots: &[String; 2]) -> String {
    [("ap.", &slots[0]), ("mcu.", &slots[1])]
        .into_iter()
        .find_map(|(wire, slot)| Some(format!("{slot}.{}", id.strip_prefix(wire)?)))
        .unwrap_or_else(|| id.into())
}

/// The processor an `ap.` or `mcu.` id is on.
pub(crate) fn slot_of(id: &str, slots: &[String; 2]) -> Option<SlotId> {
    let wire = id.split_once('.')?.0;
    ["ap", "mcu"]
        .iter()
        .position(|&of| of == wire)
        .map(|at| SlotId(slots[at].clone()))
}

/// The emulated board's two slots; its own names for a robot without them.
pub(crate) fn board_slots(robot: &Robot) -> [String; 2] {
    <[String; 2]>::try_from(crate::description::lanes(&robot.processors))
        .unwrap_or_else(|_| ["ap".into(), "mcu".into()])
}

/// What the emulated adapter implements, with the slot names `names`, when its
/// Start/Clean press may be asked for at `start_press_at`.
pub(crate) fn emulated_for(
    names: &[String; 2],
    start_press_at: Option<VirtualTime>,
) -> Capabilities {
    use SessionOperation::*;
    let tx = ChannelKind::ByteStream(Direction::Tx);
    let rx = ChannelKind::ByteStream(Direction::Rx);
    Capabilities {
        operations: [
            Start,
            RunUntil,
            Resume,
            Pause,
            Stop,
            SetPace,
            Observation,
            Metrics,
            Events,
            ConfigureTrace,
            Inject,
        ]
        .into_iter()
        .collect(),
        deadlines: DeadlineSupport::ConfiguredEnd,
        input_landing: LandingSupport::NextBoundary {
            preloaded: start_press_at.into_iter().collect(),
        },
        pace_while_running: false,
        pace_factors: false,
        event_timing: StampTiming::Exact,
        slots: slots(Execution::Emulated, names),
        channels: vec![
            channel(&on_slots("ap.uart0.tx", names), Some(&names[0]), tx, false),
            channel(&on_slots("ap.uart0.rx", names), Some(&names[0]), rx, true),
            channel(
                &on_slots("mcu.usart1.tx", names),
                Some(&names[1]),
                tx,
                false,
            ),
            channel(
                &on_slots("mcu.usart2.tx", names),
                Some(&names[1]),
                tx,
                false,
            ),
            channel(
                &on_slots("mcu.usart2.rx", names),
                Some(&names[1]),
                rx,
                false,
            ),
            channel(
                &on_slots("mcu.spi2", names),
                Some(&names[1]),
                ChannelKind::SpiExchange,
                false,
            ),
            channel(
                &on_slots("mcu.imu.drdy", names),
                Some(&names[1]),
                ChannelKind::DigitalLine,
                false,
            ),
            channel(
                &on_slots("mcu.encoder.left", names),
                Some(&names[1]),
                ChannelKind::Encoder,
                false,
            ),
            channel(
                &on_slots("mcu.encoder.right", names),
                Some(&names[1]),
                ChannelKind::Encoder,
                false,
            ),
        ],
        signals: vec![
            signal("lidar.rays", SignalLayer::Sensor, "rays"),
            signal("lidar.data", SignalLayer::Sensor, "on"),
            signal("lidar.sent", SignalLayer::Sensor, "frames"),
            signal("lidar.skipped", SignalLayer::Sensor, "frames"),
            signal("lidar.motor", SignalLayer::Actuator, "on"),
            signal("lidar.drive", SignalLayer::Actuator, "1"),
            signal("lidar.rpm", SignalLayer::GroundTruth, "rpm"),
            signal(
                &on_slots("mcu.led.pwm_pct", names),
                SignalLayer::Actuator,
                "%",
            ),
        ],
        focus_mcu: Some(SlotId(names[1].clone())),
        sync_step: false,
        native_tick: false,
        buttons: buttons(&crate::robot_classes::PANEL_BUTTONS),
        // The processor link and halts belong to firmware sessions.
        fault_kinds: all_faults()
            .into_iter()
            .filter(|k| !k.starts_with("link_") && k != "processor_halt")
            .collect(),
        drive: false,
        milestones: BTreeSet::new(),
        commands: &[],
        mcu_console: Some(ChannelId(on_slots("mcu.usart1.tx", names))),
    }
}

/// What a session of the emulated board's MCU alone implements, with the slot
/// names `names` and the chip `image`; only its stand-in drives it.
pub(crate) fn alone_for(names: &[String; 2], image: &SlotImage, stand_in: bool) -> Capabilities {
    use SessionOperation::*;
    let mcu = names[1].as_str();
    let link = on_slots("mcu.usart2.rx", names);
    let console = on_slots("mcu.usart1.rx", names);
    let whole = emulated_for(names, None);
    let mut slot = slots(Execution::Emulated, names);
    slot.retain(|id, _| id.0 == mcu);
    // Only an image its owner calls their own can be read back.
    if matches!(image, SlotImage::Custom { .. }) {
        let operations = &mut slot
            .get_mut(&SlotId(mcu.into()))
            .expect("the MCU's slot")
            .operations;
        operations.extend([SlotOperation::Registers, SlotOperation::ReadPhysicalMemory]);
    }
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
        sync_step: true,
        slots: slot,
        channels: whole
            .channels
            .into_iter()
            .filter(|c| c.domain == Domain::Slot(SlotId(mcu.into())))
            // The stand-in's link and the service console take bytes too.
            .map(|c| ChannelDescriptor {
                can_inject: c.id.0 == link,
                ..c
            })
            .chain([channel(
                &console,
                Some(mcu),
                ChannelKind::ByteStream(Direction::Rx),
                true,
            )])
            .collect(),
        signals: vec![signal(
            &on_slots("mcu.led.pwm_pct", names),
            SignalLayer::Actuator,
            "%",
        )],
        // Placed by hand in a scene with room, and its own switches.
        fault_kinds: ["place", "bin_removed", "cap_pressed"]
            .map(String::from)
            .into(),
        drive: stand_in,
        milestones: [Milestone::McuReply, Milestone::ImuRead].into(),
        ..whole
    }
}
