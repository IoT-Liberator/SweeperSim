// SPDX-License-Identifier: Apache-2.0
//! The S50's MCU as a session of its own, with the class's stand-in on the
//! serial link where the Linux processor would be. The image is the free echo.
#[path = "common/echo.rs"]
mod echo_image;
#[path = "common/files.rs"]
mod files;

use echo_image::echo;
use files::Scratch;
use std::{
    fs,
    num::{NonZeroU32, NonZeroU64, NonZeroUsize},
    path::Path,
    time::{Duration, Instant},
};
use sweepersim_engine::{host::EngineHost, session::*};

const MS: u64 = 1_000_000;

/// An F103 image that writes `boot ok` on its console and nothing else.
fn talker() -> Vec<u8> {
    let mut image = 0x2001_0000u32.to_le_bytes().to_vec();
    image.extend(0x0800_0009u32.to_le_bytes());
    for op in [
        0x4809u16, // ldr r0, =APB2ENR
        0x490a,    // ldr r1, =USART1EN
        0x6001,    // str r1, [r0]
        0x480a,    // ldr r0, =USART1
        0x2107,    // movs r1, #7
        0x6081,    // str r1, [r0, #8] (BRR)
        0x4909,    // ldr r1, =UE|TE|RE
        0x60c1,    // str r1, [r0, #12]
        0xa209,    // adr r2, text
        0x7811,    // next: ldrb r1, [r2]
        0x2900,    // cmp r1, #0
        0xd005,    // beq end
        0x6803,    // wait: ldr r3, [r0] (SR)
        0x061b,    // lsls r3, r3, #24 (TXE into sign)
        0xd5fc,    // bpl wait
        0x6041,    // str r1, [r0, #4]
        0x3201,    // adds r2, #1
        0xe7f6,    // b next
        0xe7fe,    // end: b end
        0xbf00,    // nop
    ] {
        image.extend(op.to_le_bytes());
    }
    for word in [0x4002_1018u32, 1 << 14, 0x4001_3800, 0x200c] {
        image.extend(word.to_le_bytes());
    }
    image.extend(b"boot ok\n\0\0\0\0");
    image
}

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
    let session = host.create(SessionRole::Independent, CreateSession::Config(config)).unwrap();
    let key = session.info().unwrap().key;
    session.start(key).unwrap();
    (host, session, key)
}

fn run_to(session: &dyn Session, key: SessionKey, ms: u64) -> StopReport {
    let until = RunUntil { deadline: Some(VirtualTime(ms * MS)), ..RunUntil::default() };
    let ticket = session.run_until(key, until).unwrap();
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
    let query = EventQuery {
        since: None,
        from: None,
        before: None,
        around: None,
        filter: EventFilter::default(),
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
    session.configure_trace(key, TraceConfig { filter: EventFilter::default(), enabled: true }).unwrap();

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
