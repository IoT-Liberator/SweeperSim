// SPDX-License-Identifier: Apache-2.0
//! The S50's MCU as a session of its own, with the class's stand-in on the
//! serial link where the Linux processor would be. The image is the free echo.
#[path = "common/echo.rs"]
mod echo_image;
#[path = "common/files.rs"]
mod files;
#[path = "common/talker.rs"]
mod talker_image;

use echo_image::echo;
use files::Scratch;
use talker_image::talker;
use std::{
    fs,
    num::{NonZeroU32, NonZeroU64, NonZeroUsize},
    path::Path,
    time::{Duration, Instant},
};
use sweepersim_engine::{
    host::{AppSession, EngineHost, ValueRow},
    session::*,
};

const MS: u64 = 1_000_000;

/// A started session of the S50 with `firmware` in its MCU and nothing else.
fn alone(temp: &Scratch, firmware: &[u8]) -> (EngineHost, std::sync::Arc<dyn Session>, SessionKey) {
    let image = temp.0.join("mcu.bin");
    fs::write(&image, firmware).unwrap();
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let config = SessionConfig {
        robot: RobotModel { id: "roborock_s50".into(), sdf: "builtin:roborock_s50".into(), model_config: None },
        scene: SceneConfig { asset: root.join("scenes/room.json"), start: StartPose::Dock },
        slots: [(SlotId("mcu".into()), SlotImage::Custom { artifacts: ImageArtifacts::Raw(image) })].into(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Parallel,
        recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 24).unwrap(), signal_interval: None },
        battery_soc: None,
        board: Default::default(),
        libraries: Default::default(),
        end: None,
    };
    let host = EngineHost::new(Default::default());
    let session = host.create(SessionRole::Independent, config).unwrap();
    let key = session.info().unwrap().key;
    session.start(key).unwrap();
    (host, session, key)
}

fn run_to(session: &dyn Session, key: SessionKey, ms: u64) -> StopReport {
    let until = RunUntil { deadline: Some(VirtualTime(ms * MS)), ..RunUntil::default() };
    finished(session, session.run_until(key, until).unwrap())
}

fn finished(session: &dyn Session, ticket: RunTicket) -> StopReport {
    let begun = Instant::now();
    loop {
        if let RunProgress::Complete(report) = session.poll_run(ticket).unwrap() {
            return report;
        }
        assert!(begun.elapsed() < Duration::from_secs(60), "the run did not finish");
        std::thread::sleep(Duration::from_millis(2));
    }
}

fn events(session: &dyn Session, key: SessionKey) -> Vec<Event> {
    on_channels(session, key, Vec::new())
}

fn on_channels(session: &dyn Session, key: SessionKey, channels: Vec<ChannelId>) -> Vec<Event> {
    let query = EventQuery {
        since: None,
        from: None,
        before: None,
        filter: EventFilter { channels, ..EventFilter::default() },
        limit: NonZeroUsize::new(100_000).unwrap(),
        max_bytes: NonZeroUsize::new(1 << 24).unwrap(),
    };
    session.events(key, query).unwrap().items.into_iter().map(|entry| entry.event).collect()
}

#[test]
fn the_console_is_heard_without_tracing() {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &talker());
    run_to(&*session, key, 100);
    let heard: Vec<_> = events(&*session, key)
        .into_iter()
        .filter_map(|event| match event {
            Event::ConsoleLine { channel, bytes } => Some((channel.0, bytes)),
            _ => None,
        })
        .collect();
    assert_eq!(heard, [("mcu.usart1.tx".to_string(), b"boot ok".to_vec())]);
    host.destroy(key).unwrap();
}

#[test]
fn the_stand_in_says_that_it_gives_up() {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &echo());
    let given_up = |session: &dyn Session| {
        events(session, key).iter().filter(|e| matches!(e, Event::Log(text) if text.contains("asks no more"))).count()
    };
    // Fifty questions, 100 ms apart, and an echo is no answer.
    run_to(&*session, key, 4900);
    assert_eq!(given_up(&*session), 0);
    run_to(&*session, key, 6000);
    assert_eq!(given_up(&*session), 1);
    host.destroy(key).unwrap();
}

#[test]
fn the_mcu_alone_steps_and_paces() {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &echo());
    session.configure_trace(key, true).unwrap();

    let step = session.step(key, StepUnit::SyncBoundary, NonZeroU32::new(10).unwrap()).unwrap();
    assert_eq!((step.completed_steps, step.clock.committed), (10, VirtualTime(10 * MS)));

    // Twice the robot's own speed: 400 ms of its time take 200 ms.
    session.set_pace(key, Pace::Factor(NonZeroU64::new(2000).unwrap())).unwrap();
    let begun = Instant::now();
    let until = RunUntil { deadline: Some(VirtualTime(410 * MS)), ..RunUntil::default() };
    let ticket = session.run_until(key, until).unwrap();
    let report = loop {
        if let RunProgress::Complete(report) = session.poll_run(ticket).unwrap() {
            break report;
        }
        assert!(begun.elapsed() < Duration::from_secs(60), "the run did not finish");
        std::thread::sleep(Duration::from_millis(2));
    };
    assert_eq!((report.reason, report.clock.committed), (StopReason::Deadline, VirtualTime(410 * MS)));
    assert!(begun.elapsed() >= Duration::from_millis(190), "{:?}", begun.elapsed());

    let events = events(&*session, key);
    // The stand-in asks for the version once the link is on, and hears its
    // question back.
    let sent = |channel: &str| {
        events.iter().any(|e| matches!(e, Event::Channel { id, .. } if id.0 == channel))
    };
    assert!(sent("mcu.usart2.rx") && sent("mcu.usart2.tx"), "nothing crossed the link");
    host.destroy(key).unwrap();
}

/// An F103 image that sends the version reply over the link again and again.
fn answering() -> Vec<u8> {
    let mut reply = vec![1, 64];
    reply.resize(66, 0);
    let frame = sweepersim_s50_serial_link::encode(&reply);
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x480bu16, // ldr r0, =APB1ENR
        0x490c,    // ldr r1, =USART2EN
        0x6001,    // str r1, [r0]
        0x480c,    // ldr r0, =USART2
        0x2107,    // movs r1, #7
        0x6081,    // str r1, [r0, #8] (BRR)
        0x490b,    // ldr r1, =UE|TE|RE
        0x60c1,    // str r1, [r0, #12]
        0x2401,    // again: movs r4, #1
        0x0424,    // lsls r4, r4, #16
        0x3c01,    // pause: subs r4, #1 (the line rests between two replies)
        0xd1fd,    // bne pause
        0xa209,    // adr r2, frame
        0x2400 | u16::try_from(frame.len()).unwrap(), // movs r4, #length
        0x7811,    // next: ldrb r1, [r2]
        0x6803,    // wait: ldr r3, [r0] (SR)
        0x061b,    // lsls r3, r3, #24 (TXE into sign)
        0xd5fc,    // bpl wait
        0x6041,    // str r1, [r0, #4]
        0x3201,    // adds r2, #1
        0x3c01,    // subs r4, #1
        0xd1f7,    // bne next
        0xe7f0,    // b again
        0xbf00,    // nop
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_101cu32, 1 << 17, 0x4000_4400, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image.extend(frame);
    image
}

fn now(session: &dyn Session, key: SessionKey, input: Input) {
    session.inject(key, Injection { when: Landing::NextBoundary, input }).unwrap();
}

/// What the stand-in puts on the link while it drives as asked: its speed
/// requests begin 1.1 s after the first answer.
fn sent_while_driving(forward_m_s: f64, yaw_rad_s: f64) -> Vec<u8> {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &answering());
    session.configure_trace(key, true).unwrap();
    run_to(&*session, key, 100);
    now(&*session, key, Input::Drive { forward_m_s, yaw_rad_s });
    run_to(&*session, key, 2000);
    let sent = on_channels(&*session, key, vec![ChannelId("mcu.usart2.rx".into())])
        .into_iter()
        .filter_map(|event| match event {
            Event::Channel { value: ChannelValue::Bytes(bytes), .. } => Some(bytes),
            _ => None,
        })
        .flatten()
        .collect();
    host.destroy(key).unwrap();
    sent
}

#[test]
fn a_drive_is_held_to_the_robots_own_speeds() {
    let fastest = sent_while_driving(0.3, 1.5);
    assert_eq!(sent_while_driving(9.0, 9.0), fastest);
    assert_ne!(sent_while_driving(0.0, 0.0), fastest, "braked is not driving");
}

#[test]
fn the_mcu_alone_is_placed_in_its_scene() {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &talker());
    run_to(&*session, key, 100);
    let parameters = [("x", 1.0), ("y", 1.5), ("yaw", 0.5)].map(|(name, value)| (name.into(), FaultValue::Number(value)));
    let place = FaultSpec {
        kind: "place".into(),
        target: FaultTarget::ModelPart("robot".into()),
        parameters: parameters.into(),
        duration: None,
    };
    now(&*session, key, Input::Fault(place));
    run_to(&*session, key, 600);
    let pose = session.observation(key).unwrap().truth.pose;
    assert!((pose.position_m[0] - 1.0).abs() < 1e-3 && (pose.position_m[1] - 1.5).abs() < 1e-3, "{pose:?}");
    assert!((pose.rpy_rad[2] - 0.5).abs() < 1e-3, "{pose:?}");
    host.destroy(key).unwrap();
}

#[test]
fn the_mcu_alone_runs_until_its_next_reply() {
    let temp = Scratch::new();
    let (host, session, key) = alone(&temp, &answering());
    let request = RunUntil { deadline: Some(VirtualTime(5000 * MS)), reaching: Some(Milestone::McuReply) };
    let mut last = VirtualTime(0);
    for _ in 0..2 {
        let ticket = session.run_until(key, request).unwrap();
        let report = finished(&*session, ticket);
        assert_eq!(report.reason, StopReason::Reached);
        assert!(report.clock.committed > last && report.clock.committed < VirtualTime(1000 * MS), "{report:?}");
        last = report.clock.committed;
    }
    host.destroy(key).unwrap();
}

/// `sweepersim run` with the image as the MCU's own, and what it wrote.
fn command_line(temp: &Scratch, options: &[&str]) -> (Option<i32>, String, String) {
    let image = temp.0.join("mcu.bin");
    fs::write(&image, echo()).unwrap();
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_sweepersim"))
        .args(["run", "--for", "100ms", "--trace", "--custom-firmware"])
        .arg(&image)
        .arg("--scene")
        .arg(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json"))
        .args(options)
        .output()
        .unwrap();
    let text = |bytes: &[u8]| String::from_utf8_lossy(bytes).into_owned();
    (out.status.code(), text(&out.stdout), text(&out.stderr))
}

#[test]
fn the_command_line_sends_serial_bytes_and_records_registers() {
    let temp = Scratch::new();
    let options = ["--send", "mcu.usart2.rx=c3@20ms", "--registers"];
    let (code, events, said) = command_line(&temp, &options);
    assert_eq!(code, Some(0), "{said}");
    let echoed = |line: &&str| line.contains("\"channel\":\"mcu.usart2.tx\",\"bytes\":\"c3\"");
    assert!(events.lines().any(|line| echoed(&line)), "{said}");
    let registers = events.lines().find(|line| line.starts_with("{\"record\":\"registers\""));
    let registers = registers.expect("the registers of the MCU");
    for name in ["\"slot\":\"mcu\"", "\"pc\":", "\"usart2.brr\":"] {
        assert!(registers.contains(name), "{name}: {registers}");
    }
}

#[test]
fn the_command_line_refuses_bytes_no_port_takes() {
    let temp = Scratch::new();
    let (code, _, said) = command_line(&temp, &["--send", "mcu.spi2=00"]);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("is not an input"), "{said}");
}

#[test]
fn the_service_console_takes_bytes_once_the_firmware_has_opened_it() {
    let temp = Scratch::new();
    // The echo image never programs USART1.
    let (code, _, said) = command_line(&temp, &["--send", "mcu.usart1.rx=41@20ms"]);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("USART1 has no programmed baud rate"), "{said}");
}

#[test]
fn a_time_not_before_the_end_is_refused_with_registers_too() {
    let temp = Scratch::new();
    // The run is 100 ms long, and an input lands at a whole millisecond.
    let late = [["--send", "mcu.usart2.rx=c3@5s"], ["--send", "mcu.usart2.rx=c3@99500us"], ["--press-start-at", "5s"]];
    for given in &late {
        for registers in [&["--registers"][..], &[]] {
            let (code, _, said) = command_line(&temp, &[&given[..], registers].concat());
            assert_eq!(code, Some(2), "{given:?} {said}");
            assert!(said.contains("not before the end"), "{said}");
        }
    }
    let (code, events, said) = command_line(&temp, &["--registers"]);
    assert_eq!(code, Some(0), "{said}");
    let header = events.lines().next().unwrap();
    assert!(header.contains("\"end_ns\":100000000"), "{header}");
}

#[test]
fn the_service_console_needs_a_time_for_its_bytes() {
    let temp = Scratch::new();
    let (code, _, said) = command_line(&temp, &["--send", "mcu.usart1.rx=41"]);
    assert_eq!(code, Some(2), "{said}");
    assert!(said.contains("mcu.usart1.rx=41@"), "{said}");
}

#[test]
fn without_the_stand_in_the_link_carries_only_what_is_sent() {
    let temp = Scratch::new();
    let heard = |events: &str| events.lines().filter(|l| l.contains("\"channel\":\"mcu.usart2.rx\"")).count();
    let (code, events, said) = command_line(&temp, &[]);
    assert_eq!(code, Some(0), "{said}");
    assert!(heard(&events) > 0, "the stand-in asked nothing");
    let (code, events, said) = command_line(&temp, &["--no-stand-in", "--send", "mcu.usart2.rx=c3@20ms"]);
    assert_eq!(code, Some(0), "{said}");
    assert_eq!(heard(&events), 1, "{said}");
    assert!(events.contains("\"channel\":\"mcu.usart2.tx\",\"bytes\":\"c3\""), "{said}");
}

#[test]
fn the_row_of_registers_gives_addresses() {
    let temp = Scratch::new();
    let image = temp.0.join("mcu.bin");
    fs::write(&image, echo()).unwrap();
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/room.json");
    let slots = [(SlotId("mcu".into()), SlotImage::Custom { artifacts: ImageArtifacts::Raw(image) })].into();
    let config = AppSession::config("roborock_s50", scene, slots).unwrap();
    let run = AppSession::open(config, Default::default(), None).unwrap();
    run.start().unwrap();
    let mut rows = vec![ValueRow::default(); 64];
    let count = run.registers(0, &mut rows).unwrap().count;
    let registers: Vec<(String, u64)> = rows[..count]
        .iter()
        .map(|row| (row.name.iter().take_while(|&&c| c != 0).map(|&c| c as u8 as char).collect(), row.value))
        .collect();
    let value = |name: &str| registers.iter().find(|(n, _)| n == name).map(|(_, value)| *value);
    // The echo's reset vector is 0x0800_0009: its first instruction, in Thumb state.
    assert_eq!((value("pc"), value("sp"), value("msp")), (Some(0x0800_0008), Some(0x2001_0000), Some(0x2001_0000)));
    let core: Vec<&str> = registers[..23].iter().map(|(name, _)| name.as_str()).collect();
    assert_eq!(core[13..], ["sp", "lr", "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri"]);
    run.stop().unwrap();
}
