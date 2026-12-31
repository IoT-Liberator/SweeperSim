// SPDX-License-Identifier: Apache-2.0
//! Two sessions of one program, in different scenes, each read what it reads
//! alone: of every kind of row, nothing is shared.
#[path = "common/files.rs"]
mod files;
#[path = "common/talker.rs"]
mod talker_image;

use files::{build_dir, built, Scratch};
use std::{collections::BTreeMap, fs, path::Path, path::PathBuf};
use sweepersim_engine::host::{AppSession, HostSettings, Taken};
use sweepersim_engine::session::*;

fn scene(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../scenes")
        .join(name)
}

fn open(scene_name: &str, slot: &str, image: SlotImage) -> AppSession {
    let slots = [(SlotId(slot.into()), image)].into();
    let mut config = AppSession::config("roborock_s50", scene(scene_name), slots).unwrap();
    config.pace = Pace::Maximum;
    AppSession::open(config, HostSettings::default(), None).unwrap()
}

/// Every row a kind holds: all of a history, or the state as it stands.
fn rows<T: Copy + Default>(mut read: impl FnMut(u64, &mut [T]) -> Option<Taken>) -> Vec<T> {
    let mut out = vec![T::default(); 1 << 16];
    let (mut all, mut cursor) = (Vec::new(), 0);
    loop {
        let taken = read(cursor, &mut out).expect("a buffer that is long enough");
        if taken.count == 0 {
            return all;
        }
        all.extend_from_slice(&out[..taken.count]);
        cursor = taken.next;
    }
}

/// What a session tells, a list of numbers for each kind. The numbers that name
/// a physics worker or follow the computer's clock are left out.
fn told(session: &AppSession) -> BTreeMap<&'static str, Vec<f64>> {
    let marks = rows(|a, o| session.marks(a, o));
    let pins = rows(|a, o| session.pins(a, o));
    let console = rows(|a, o| session.console(a, o));
    let signals = rows(|a, o| session.signals(a, o));
    // After the rows whose ids they name.
    let names: Vec<_> = rows(|after, out| session.names(after, out));
    let name = |list: u32, id: u32| {
        let row = names
            .iter()
            .find(|row| row.list == list && row.id == id)
            .expect("every id has a name");
        row.name
            .iter()
            .take_while(|byte| **byte != 0)
            .map(|&byte| f64::from(byte))
            .fold(0.0, |sum, byte| sum * 7.0 + byte)
            % 1e9
    };
    let mut kinds = BTreeMap::new();
    let mut put = |kind, values: Vec<f64>| {
        kinds.insert(kind, values);
    };
    put(
        "poses",
        rows(|a, o| session.poses(a, o))
            .iter()
            .flat_map(|r| [r.ns as f64, r.x, r.y, r.yaw])
            .collect(),
    );
    let mut trail = vec![[0.0; 2]; sweepersim_engine::host::TRAIL_POINTS];
    let count = session.trail(0, &mut trail).unwrap().count;
    put("trail", trail[..count].iter().flatten().copied().collect());
    put(
        "signals",
        signals
            .iter()
            .flat_map(|r| [r.ns as f64, f64::from(r.signal), r.value])
            .collect(),
    );
    put(
        "marks",
        marks
            .iter()
            .filter(|r| r.kind != 1)
            .flat_map(|r| [f64::from(r.kind), r.value])
            .collect(),
    );
    put(
        "pins",
        pins.iter()
            .flat_map(|r| [r.tick as f64, name(1, r.channel), f64::from(r.value)])
            .collect(),
    );
    put(
        "console",
        console
            .iter()
            .flat_map(|r| {
                r.bytes[..usize::from(r.length)]
                    .iter()
                    .map(|&b| f64::from(b))
            })
            .collect(),
    );
    put(
        "truth",
        rows(|a, o| once(a, session.truth(a, o)))
            .iter()
            .flat_map(|r| [r.pose[0], r.pose[1], r.pose[2], r.ns as f64])
            .collect(),
    );
    put(
        "live",
        rows(|a, o| once(a, session.live(a, o)))
            .iter()
            .flat_map(|r| [r.pose[0], r.pose[1], r.ns as f64])
            .collect(),
    );
    put(
        "physics",
        rows(|a, o| session.physics(a, o))
            .iter()
            .flat_map(|r| [r.ns as f64, r.roll, r.yaw_rate])
            .collect(),
    );
    put(
        "soft",
        rows(|a, o| once(a, session.soft_skin(a, o)))
            .iter()
            .flatten()
            .map(|&v| f64::from(v))
            .collect(),
    );
    put(
        "scan",
        rows(|a, o| once(a, session.scan(a, o)))
            .iter()
            .flat_map(|r| [f64::from(r.bin), r.to[0], r.to[1]])
            .collect(),
    );
    put(
        "map",
        rows(|a, o| once(a, session.robot_map(a, o)))
            .iter()
            .map(|&b: &u8| f64::from(b))
            .collect(),
    );
    put(
        "path",
        rows(|a, o| once(a, session.robot_path(a, o)))
            .iter()
            .flatten()
            .copied()
            .collect(),
    );
    put(
        "progress",
        rows(|a, o| once(a, session.progress(a, o)))
            .iter()
            .map(|r| r.ns as f64)
            .collect(),
    );
    let counters = rows(|a, o| once(a, session.counters(a, o)));
    let counted = |row: &&sweepersim_engine::host::ValueRow| !row.name.starts_with(b"host_ns");
    put(
        "counters",
        counters
            .iter()
            .filter(counted)
            .map(|r| r.value as f64)
            .collect(),
    );
    put(
        "mcu",
        rows(|a, o| once(a, session.mcu(a, o)))
            .iter()
            .flat_map(|r| [r.tick as f64, r.imu_bytes as f64])
            .collect(),
    );
    put(
        "registers",
        rows(|a, o| once(a, session.registers(a, o)))
            .iter()
            .map(|r| r.value as f64)
            .collect(),
    );
    put(
        "reports",
        rows(|a, o| session.reports(a, o))
            .iter()
            .flat_map(|r| [r.ns as f64, r.accel[2]])
            .collect(),
    );
    put(
        "derived",
        rows(|a, o| once(a, session.derived(a, o)))
            .iter()
            .flat_map(|r| [r.distance_m, r.reachable_m2, r.covered_m2, r.dock_m])
            .collect(),
    );
    kinds
}

/// A latest state read as a history of at most one block: nothing after it.
fn once(after: u64, taken: Option<Taken>) -> Option<Taken> {
    taken.map(|taken| Taken {
        count: if after == 0 { taken.count } else { 0 },
        ..taken
    })
}

fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(a, b)| (a - b).abs() <= 1e-9 * a.abs().max(1.0))
}

/// Run `length` in each session, a part at a time and in turn.
fn run(sessions: &[&AppSession], length: u64) {
    for session in sessions {
        session.start().unwrap();
        session.set_trace(true).unwrap();
        session
            .input(Input::Button {
                id: "start".into(),
                hold: VirtualDuration(250_000_000),
            })
            .unwrap();
    }
    for _ in 0..4 {
        for session in sessions {
            session.step(VirtualDuration(length / 4)).unwrap();
        }
    }
}

/// `open` a session in each of two scenes: alone each, then side by side.
/// `expected` are the kinds the runs have something of, and `differ` those the
/// scene decides.
fn apart(open: impl Fn(&str) -> AppSession, length: u64, expected: &[&str], differ: &[&str]) {
    let scenes = [
        "../crates/engine/tests/fixtures/room.json",
        "default/house.json",
    ];
    let alone = scenes.map(|name| {
        let session = open(name);
        run(&[&session], length);
        told(&session)
    });
    let beside = scenes.map(&open);
    run(&[&beside[0], &beside[1]], length);
    for (i, session) in beside.iter().enumerate() {
        for (kind, values) in told(session) {
            assert!(
                same(&values, &alone[i][kind]),
                "{kind} in {} beside another run",
                scenes[i]
            );
        }
    }
    for kind in expected {
        assert!(
            !alone[0][kind].is_empty() && !alone[1][kind].is_empty(),
            "no {kind}"
        );
    }
    for kind in differ {
        assert!(
            !same(&alone[0][kind], &alone[1][kind]),
            "{kind} does not tell the scenes apart"
        );
    }
}

#[test]
fn two_runs_of_libraries_never_mix() {
    let library = built(&build_dir(), "minimal_universal");
    let open = |name: &str| {
        open(
            name,
            "all",
            SlotImage::FirmwareLibrary {
                path: library.clone(),
            },
        )
    };
    let expected = [
        "poses", "trail", "signals", "marks", "pins", "truth", "live", "physics", "scan",
        "progress", "counters", "derived",
    ];
    apart(
        open,
        4_000_000_000,
        &expected,
        &["poses", "truth", "live", "scan", "derived"],
    );
}

#[test]
fn two_mcus_alone_never_mix() {
    let temp = Scratch::new();
    let image = temp.0.join("mcu.bin");
    fs::write(&image, talker_image::talker()).unwrap();
    let artifacts = ImageArtifacts::Raw(image);
    let open = |name: &str| {
        open(
            name,
            "mcu",
            SlotImage::Custom {
                artifacts: artifacts.clone(),
            },
        )
    };
    let expected = [
        "pins",
        "truth",
        "live",
        "scan",
        "mcu",
        "registers",
        "progress",
    ];
    apart(open, 1_000_000_000, &expected, &["truth", "live", "scan"]);
}
