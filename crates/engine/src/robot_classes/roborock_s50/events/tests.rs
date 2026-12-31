// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::robot_classes::roborock_s50::linux::{Clocks, MapFile, Pressed, Progress};

fn reader() -> Reader {
    Reader::new(["ap".into(), "mcu".into()], Some(4))
}

/// The board repeats a guest's `LDS_` line by itself; it stays a line.
#[test]
fn a_console_line_is_not_a_status() {
    let events = reader()
        .read(0, &Report::Milestone("LDS_MOTOR on".into()))
        .events;
    assert_eq!(events.len(), 1);
    assert_eq!(events[0].event, Event::Log("LDS_MOTOR on".into()));
}

/// The press that the board makes by itself is the session's input: it says
/// that it applied it, once.
#[test]
fn the_scheduled_press_answers_its_input() {
    let mut p = reader();
    let pressed = || Report::CleanPressed {
        at: 120.,
        outcome: Ok(Pressed {
            acknowledged: true,
            any_pressed: true,
            count: 1,
            last: None,
        }),
    };
    let events = p.read(2_880_000_000, &pressed()).events;
    let ticket = crate::session::InjectionId(std::num::NonZeroU64::new(4).unwrap());
    assert_eq!(
        events.last().unwrap().event,
        Event::InjectionApplied(ticket)
    );
    assert_eq!(p.read(2_880_000_000, &pressed()).events.len(), 1);
}

#[test]
fn terminal_mcu_ticks_do_not_retime_observations() {
    let mut p = reader();
    let before = p.read(
        0,
        &Report::McuEvents {
            rows: vec![[266_472_000, 6, 1, 0]],
            epochs: None,
        },
    );
    assert_eq!(p.terminal_mcu_ticks(), 266_472_000);
    let at = p.now();
    let clocks = |epochs| {
        Report::ClockTotals(Clocks {
            realtime: false,
            epochs,
            sync_gap_us: 500.,
            sync_peak_us: 500.,
            sleep_gap_peak_us: 0.,
        })
    };
    p.read(0, &clocks(None));
    assert_eq!(p.terminal_mcu_ticks(), 266_472_000);
    let clock = p.read(0, &clocks(Some((0, 0, 269_928_000))));
    assert!(matches!(clock.events[0].event, Event::Log(_)));
    assert_eq!(p.terminal_mcu_ticks(), 269_928_000);
    assert_eq!(p.mcu_ticks(), 266_472_000);
    assert_eq!(before.events[0].local.as_ref().unwrap().ticks, 266_472_000);
    assert_eq!(p.now(), at);
}

#[test]
fn the_worker_boundary_reaches_the_counters() {
    let progress = Progress {
        pc: 0,
        ap_ticks: 0,
        wall_s: 0.,
        irq: 27_725,
        svc: 0,
        uart2_tx: 0,
        mcu_rx: 0,
        tlv7: 0,
        sync_gap_us: 0.,
        sync_peak_us: 0.,
        idle_s: 0.,
        busy_s: 0.,
        quanta: 61_813,
        wait_s: 12.507,
        worker_s: 11.567,
        saturated: 0,
    };
    let counters = reader()
        .read(0, &Report::Progress(Box::new(progress)))
        .progress
        .unwrap();
    for expected in [
        ("ap.irq", 27_725),
        ("ap.worker.quanta", 61_813),
        ("ap.worker.saturated", 0),
        ("host_ns.ap.worker_wait", 12_507_000_000),
        ("host_ns.ap.worker_busy", 11_567_000_000),
    ] {
        assert!(
            counters.contains(&(expected.0.into(), expected.1)),
            "{expected:?} in {counters:?}"
        );
    }
}

#[test]
fn events_carry_the_moment_and_every_digit() {
    let mut p = reader();
    // 0.1 s of AP time.
    let pose = p.read(
        2_400_000,
        &Report::Pose {
            pose: [11.430_012_5, 3.32, 1.339_712_3],
            rays: 0,
        },
    );
    assert_eq!(
        (pose.events[0].time, pose.events[0].timing),
        (VirtualTime(100_000_000), StampTiming::Exact)
    );
    let Event::Truth(truth) = &pose.events[0].event else {
        panic!()
    };
    assert_eq!(truth.pose.position_m, [11.430_012_5, 3.32, 0.0]);
    let motor = p.read(
        2_400_000,
        &Report::Scanner {
            at: 0.1,
            change: Scanner::MotorOn { drive: 0.599_987 },
        },
    );
    assert_eq!(
        motor.events[1].event,
        Event::Signal {
            id: SignalId("lidar.drive".into()),
            value: 0.6
        }
    );
}

#[test]
fn mcu_events_and_maps_become_channel_events_and_raw_estimates() {
    let mut p = reader();
    // The link opened at AP tick 24_000 (1 ms) with the MCU at 180_000_000.
    let rows = vec![
        [180_036_000, 2, 170, 0],
        [180_036_100, 4, 1, 255],
        [180_040_000, 7, 1, 0],
    ];
    let trace = p.read(
        48_000,
        &Report::McuEvents {
            rows,
            epochs: Some((24_000, 180_000_000)),
        },
    );
    assert_eq!(trace.events.len(), 3);
    assert_eq!(
        trace.events[1].event,
        Event::Channel {
            id: ChannelId("mcu.spi2".into()),
            value: ChannelValue::SpiWords {
                bits: 8,
                mosi: 1,
                miso: 255
            },
        }
    );
    assert_eq!(trace.events[0].local.as_ref().unwrap().ticks, 180_036_000);
    assert_eq!(trace.events[0].time, VirtualTime(1_500_000));
    let maps = Maps {
        at: 30.0,
        files: vec![
            MapFile {
                name: "GridMap",
                found: Some((1024, 77, 0x00ff_00ff_00ff_00ff)),
                source: "walk:4/4".into(),
                dumped: Some("/dumps/GridMap-00030.0.bin".into()),
            },
            MapFile {
                name: "ChargerPose",
                found: None,
                source: "walk-none".into(),
                dumped: None,
            },
        ],
        busy_s: 1.0,
        idle_s: 2.0,
        host_us: 17,
    };
    let map = p.read(720_000_000, &Report::Maps(Box::new(maps)));
    let Event::Estimate(estimate) = &map.events[0].event else {
        panic!()
    };
    assert_eq!(estimate.raw.len(), 1);
    assert_eq!(estimate.raw[0].bytes, 1024);
    assert_eq!(estimate.raw[0].digest, "fnv1a64:00ff00ff00ff00ff");
    assert_eq!(
        estimate.raw[0].file.as_deref(),
        Some(std::path::Path::new("/dumps/GridMap-00030.0.bin"))
    );
}

/// An event of the MCU is stamped with its own moment, not with the moment the
/// board heard of it; one whose moment is unknown says only that it is not
/// before the start.
#[test]
fn mcu_events_carry_their_own_time() {
    let mut p = reader();
    // Two lamp readings and a reset, all heard of at 1 s of AP time.
    let heard = 24_000_000;
    let stamp = |typed: &[Happening]| (typed[0].time, typed[0].timing);
    let first = p.read(
        heard,
        &Report::Lamp {
            pct: 1.,
            mcu_ticks: 7,
            at: Some(36_000_000),
        },
    );
    let second = p.read(
        heard,
        &Report::Lamp {
            pct: 2.,
            mcu_ticks: 8,
            at: Some(43_200_000),
        },
    );
    assert_eq!(
        stamp(&first.events),
        (VirtualTime(500_000_000), StampTiming::Exact)
    );
    assert_eq!(
        stamp(&second.events),
        (VirtualTime(600_000_000), StampTiming::Exact)
    );
    let reset = p.read(
        heard,
        &Report::McuReset {
            source: "IWDG",
            ticks: 9,
            count: 1,
            at: Some(72_000),
        },
    );
    assert_eq!(
        stamp(&reset.events),
        (VirtualTime(1_000_000), StampTiming::Exact)
    );
    let line = p.read(
        heard,
        &Report::McuConsole {
            text: "boot".into(),
            at: Some(144_000),
        },
    );
    assert_eq!(
        stamp(&line.events),
        (VirtualTime(2_000_000), StampTiming::Exact)
    );
    let values = vec![("sense.wall.adc".into(), 3.0)];
    let sense = p.read(
        heard,
        &Report::Sense {
            mcu_ticks: 9,
            values,
            at: Some(216_000),
        },
    );
    assert_eq!(
        stamp(&sense.events),
        (VirtualTime(3_000_000), StampTiming::Exact)
    );
    let unknown = p.read(
        heard,
        &Report::McuConsole {
            text: "boot".into(),
            at: None,
        },
    );
    assert_eq!(
        stamp(&unknown.events),
        (VirtualTime(0), StampTiming::NotBefore)
    );
}

/// What a chip says about itself is the run's to show, under its processor.
#[test]
fn the_motion_chip_s_notice_is_told_as_its_own() {
    let events = reader()
        .read(0, &Report::McuNotice("BMI160 range unsupported.".into()))
        .events;
    assert_eq!(
        events[0].event,
        Event::Log("BMI160 range unsupported.".into())
    );
    assert_eq!(events[0].slot, Some(crate::session::SlotId("mcu".into())));
}
