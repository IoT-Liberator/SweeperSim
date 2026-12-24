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

#[test]
fn the_mcu_alone_steps_and_paces() {
    let temp = Scratch::new();
    let image = temp.0.join("echo.bin");
    fs::write(&image, echo()).unwrap();
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let config = SessionConfig {
        robot: RobotModel { id: "roborock_s50".into(), sdf: "builtin:roborock_s50".into(), model_config: None },
        scene: SceneConfig { asset: root.join("scenes/room.json"), start: StartPose::Dock },
        slots: [(SlotId("mcu".into()), SlotImage::Custom { artifacts: ImageArtifacts::Raw(image) })].into(),
        seed: 0,
        pace: Pace::Maximum,
        coupling: Coupling::Serial,
        recording: RecordingConfig { max_trace_bytes: NonZeroU64::new(1 << 24).unwrap(), signal_interval: None },
        end: None,
    };
    let host = EngineHost::new(Default::default());
    let session = host.create(SessionRole::Independent, CreateSession::Config(config)).unwrap();
    let key = session.info().unwrap().key;
    session.configure_trace(key, TraceConfig { filter: EventFilter::default(), enabled: true }).unwrap();
    session.start(key).unwrap();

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

    let query = EventQuery {
        since: None,
        from: None,
        before: None,
        around: None,
        filter: EventFilter::default(),
        limit: NonZeroUsize::new(10_000).unwrap(),
        max_bytes: NonZeroUsize::new(1 << 24).unwrap(),
    };
    let events = session.events(key, query).unwrap().items;
    // The stand-in asks for the version once the link is on, and hears its
    // question back.
    let sent = |channel: &str| {
        events.iter().any(|e| matches!(&e.event, Event::Channel { id, .. } if id.0 == channel))
    };
    assert!(sent("mcu.usart2.rx") && sent("mcu.usart2.tx"), "nothing crossed the link");
    host.destroy(key).unwrap();
}
