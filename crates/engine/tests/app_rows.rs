// SPDX-License-Identifier: Apache-2.0
//! What the rows of an app's run say, read through `AppSession`.
#[path = "common/answering.rs"]
mod answering_image;
#[path = "common/files.rs"]
mod files;
#[allow(dead_code)]
#[path = "common/mcp_client.rs"]
mod mcp_client;

use answering_image::answering;
use files::{build_dir, built, Scratch};
use std::path::{Path, PathBuf};
use sweepersim_engine::host::{
    AppSession, DerivedRow, HostSettings, MapHead, Taken, MAP_BYTES, MAP_OK, PATH_POINTS,
};
use sweepersim_engine::session::*;

fn library_run(library: PathBuf, trace_bytes: u64) -> AppSession {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.recording.max_trace_bytes = std::num::NonZeroU64::new(trace_bytes).unwrap();
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    session
}

fn step(session: &AppSession, ms: u64) {
    session.step(VirtualDuration(ms * 1_000_000)).unwrap();
}

fn derived(session: &AppSession) -> DerivedRow {
    let mut row = [DerivedRow::default()];
    assert_eq!(session.derived(0, &mut row).unwrap().count, 1);
    row[0]
}

fn press_start(session: &AppSession) {
    session
        .input(Input::Button {
            id: "start".into(),
            hold: VirtualDuration(250_000_000),
        })
        .unwrap();
}

/// Forty seconds of driving: the oldest physics steps and events are gone long
/// before the end, and somebody who reads the sums only then has them all.
#[test]
fn a_reader_of_derived_values_that_comes_late_loses_nothing() {
    let library = built(&build_dir(), "minimal_universal");
    let late = library_run(library.clone(), 1 << 14);
    let all_along = library_run(library, 1 << 24);
    press_start(&late);
    press_start(&all_along);
    // A strong push drags the wheels: a slip early in the run.
    let push = || {
        Input::Fault(FaultSpec {
            kind: "push".into(),
            target: FaultTarget::ModelPart("robot".into()),
            parameters: vec![
                ("force_x".into(), FaultValue::Number(40.0)),
                ("force_y".into(), FaultValue::Number(40.0)),
            ],
            duration: Some(VirtualDuration(1_000_000_000)),
        })
    };
    late.input(push()).unwrap();
    all_along.input(push()).unwrap();
    let (mut cursor, mut slipping) = (0, 0u64);
    let mut steps = vec![Default::default(); 8192];
    for _ in 0..8 {
        step(&late, 5_000);
        step(&all_along, 5_000);
        let taken = all_along.physics(cursor, &mut steps).unwrap();
        assert_eq!(taken.next, cursor + taken.count as u64, "a step was lost");
        cursor = taken.next;
        slipping += steps[..taken.count]
            .iter()
            .filter(|row| row.flags & 0b1100 != 0)
            .count() as u64;
        derived(&all_along);
    }
    let (late, all_along) = (derived(&late), derived(&all_along));
    assert!(
        slipping > 0 && all_along.distance_m > 3.0,
        "{slipping} {all_along:?}"
    );
    assert!(
        (late.slip_s - slipping as f64 / 400.0).abs() < 1e-9,
        "{} of {slipping} steps",
        late.slip_s
    );
    assert!(
        (late.distance_m - all_along.distance_m).abs() < 1e-9,
        "{late:?} {all_along:?}"
    );
    assert!(
        (late.covered_m2 - all_along.covered_m2).abs() < 1e-9 && late.covered_m2 > 0.5,
        "{late:?} {all_along:?}"
    );
}

#[test]
fn placing_the_robot_is_no_travel() {
    let session = library_run(built(&build_dir(), "minimal_universal"), 1 << 24);
    step(&session, 1_000);
    session.input(Input::place(2.0, 1.5, 0.0)).unwrap();
    step(&session, 1_000);
    let row = derived(&session);
    assert!(row.distance_m < 0.01 && row.top_speed_m_s < 0.05, "{row:?}");
}

/// A firmware that turns the scanner for a second and then lets it stand.
#[test]
fn a_scanner_that_stands_has_no_scan() {
    let temp = Scratch::new();
    let source = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/firmware/scan_stops.c");
    let library = temp
        .0
        .join(format!("scan_stops{}", std::env::consts::DLL_SUFFIX));
    files::compile_c_library(&source, &library);
    let session = library_run(library, 1 << 24);
    let mut rays = vec![Default::default(); 4096];
    step(&session, 900);
    let turning = session.scan(0, &mut rays).unwrap();
    assert!(turning.count > 100, "{}", turning.count);
    step(&session, 6_000);
    let standing = session.scan(turning.next, &mut rays).unwrap();
    assert_eq!(standing.count, 0);
    assert_ne!(standing.next, turning.next, "the reader is not told");
    assert_eq!(session.scan(standing.next, &mut rays), Some(standing));
}

const MS: u64 = 1_000_000;

/// Everything a history holds.
fn history<T: Clone + Default>(mut read: impl FnMut(u64, &mut [T]) -> Option<Taken>) -> Vec<T> {
    let (mut all, mut after, mut rows) = (Vec::new(), 0, vec![T::default(); 4096]);
    loop {
        let taken = read(after, &mut rows).unwrap();
        assert_eq!(taken.next, after + taken.count as u64, "rows were lost");
        all.extend_from_slice(&rows[..taken.count]);
        after = taken.next;
        if taken.count == 0 {
            return all;
        }
    }
}

fn latest<T: Clone + Default>(read: impl FnOnce(u64, &mut [T]) -> Option<Taken>) -> Option<T> {
    let mut row = [T::default()];
    (read(0, &mut row).unwrap().count == 1).then(|| row[0].clone())
}

/// Every row says when in the session's own time: none is later than where the
/// run stands, and what tells the present is at most a sample old.
fn assert_in_the_runs_time(session: &AppSession) {
    let now = session.state().unwrap().ns;
    let late = now + 5 * MS;
    // The newest of a history, or a latest state, is of the present.
    let present = |what: &str, ns: u64, sample: u64| {
        assert!(
            ns <= late && ns + sample >= now,
            "{what} at {ns} ns, the run at {now} ns"
        );
    };
    let none_later = |what: &str, mut all: Vec<u64>| {
        all.sort_unstable();
        assert!(
            all.last().is_none_or(|&ns| ns <= late),
            "{what} at {all:?} ns, the run at {now} ns"
        );
    };
    let truth = latest(|after, out| session.truth(after, out)).expect("a true pose");
    present("truth", truth.ns, 25 * MS);
    if let Some(live) = latest(|after, out| session.live(after, out)) {
        present("live", live.ns, 25 * MS);
    }
    if let Some(row) = latest(|after, out| session.progress(after, out)) {
        present("progress", row.ns, 0);
    }
    if let Some(row) = latest(|after, out| session.derived(after, out)) {
        present("derived", row.ns, 250 * MS);
    }
    if let Some(row) = latest(|after, out| session.mcu(after, out)) {
        present("mcu", row.ns, 250 * MS);
    }
    let physics = history(|after, out| session.physics(after, out));
    present(
        "physics",
        physics.last().expect("steps of the physics").ns,
        5 * MS,
    );
    // From the session's start on: no step of what came before it.
    assert!(
        physics.windows(2).all(|pair| pair[0].ns < pair[1].ns),
        "physics steps out of order"
    );
    assert!(
        physics.len() as u64 <= now / (5 * MS / 2) + 2,
        "{} steps in {now} ns",
        physics.len()
    );
    let mut rays = vec![Default::default(); 4096];
    let taken = session.scan(0, &mut rays).unwrap();
    if let Some(newest) = rays[..taken.count].iter().map(|row| row.ns).max() {
        // A turn of the scanner, at most.
        present("scan", newest, 250 * MS);
    }
    none_later(
        "poses",
        history(|after, out| session.poses(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
    none_later(
        "signals",
        history(|after, out| session.signals(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
    none_later(
        "marks",
        history(|after, out| session.marks(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
    none_later(
        "console",
        history(|after, out| session.console(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
    none_later(
        "pins",
        history(|after, out| session.pins(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
    none_later(
        "reports",
        history(|after, out| session.reports(after, out))
            .iter()
            .map(|row| row.ns)
            .collect(),
    );
}

/// One second of a traced run with `slots` filled, then what its rows say.
fn assert_rows_in_the_runs_time(mut config: SessionConfig, host: HostSettings) {
    config.end = Some(VirtualTime(1000 * MS));
    let session = AppSession::open(config, host, None).unwrap();
    session.set_trace(true).unwrap();
    session.start().unwrap();
    session.resume().unwrap();
    let mut news = 0;
    while let Some(now) = session.wait(news) {
        news = now;
        if session.state().unwrap().state != SessionState::Running {
            break;
        }
    }
    assert_in_the_runs_time(&session);
    assert_eq!(session.stop().unwrap().error, None);
}

fn config(slots: &[(&str, SlotImage)]) -> SessionConfig {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = slots
        .iter()
        .map(|(slot, image)| (SlotId((*slot).into()), image.clone()))
        .collect();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config.recording.max_trace_bytes = std::num::NonZeroU64::new(1 << 24).unwrap();
    config
}

fn registers(name: &str) -> SlotImage {
    SlotImage::RegisterLibrary {
        path: built(&build_dir(), name),
    }
}

fn mcu_image(temp: &Scratch) -> SlotImage {
    let image = temp.0.join("mcu.bin");
    std::fs::write(&image, answering()).unwrap();
    SlotImage::Custom {
        artifacts: ImageArtifacts::Raw(image),
    }
}

/// The motion processor of a board starts before the run does: what its body
/// tells is in the run's time all the same.
#[test]
fn a_boards_rows_are_in_the_runs_time() {
    let slots = [
        ("ap", registers("s50_ap_registers")),
        ("mcu", registers("s50_mcu_registers")),
    ];
    assert_rows_in_the_runs_time(config(&slots), HostSettings::default());
    let temp = Scratch::new();
    let slots = [
        ("ap", registers("s50_ap_registers")),
        ("mcu", mcu_image(&temp)),
    ];
    assert_rows_in_the_runs_time(config(&slots), HostSettings::default());
}

#[test]
fn a_library_runs_rows_are_in_its_time() {
    let library = SlotImage::FirmwareLibrary {
        path: built(&build_dir(), "minimal_universal"),
    };
    assert_rows_in_the_runs_time(config(&[("all", library)]), HostSettings::default());
}

/// The map and pose two libraries print on their consoles are the run's.
#[test]
fn a_library_runs_map_is_the_one_its_libraries_print() {
    let temp = Scratch::new();
    let file = mcp_client::compile_firmware(
        &temp.0,
        "fixtures/mcp_drive_firmware.rs",
        "mapper",
        Some(r#"kind="mapper""#),
    );
    let library = || SlotImage::FirmwareLibrary {
        path: temp.0.join(&file),
    };
    let session = AppSession::open(
        config(&[("ap", library()), ("mcu", library())]),
        HostSettings::default(),
        None,
    )
    .unwrap();
    session.start().unwrap();
    step(&session, 2_000);
    let mut block = vec![0; MAP_BYTES];
    let taken = session.robot_map(0, &mut block).unwrap();
    let (head, _, _) = MapHead::split(&block[..taken.count]).expect("a block");
    assert_eq!(
        (head.status, head.width, head.height, head.pose_valid),
        (MAP_OK, 60, 20, 1)
    );
    assert!(head.x > 0.0, "{head:?}");
    assert!(
        session
            .robot_path(0, &mut vec![[0.0; 2]; PATH_POINTS])
            .unwrap()
            .count
            > 1
    );
}

#[test]
fn an_mcu_alones_rows_are_in_its_time() {
    let temp = Scratch::new();
    assert_rows_in_the_runs_time(
        config(&[("mcu", mcu_image(&temp))]),
        HostSettings::default(),
    );
}

/// Both processors emulated, the Linux one by a kernel that only loops.
#[test]
#[ignore = "needs SWEEPERSIM_UNICORN_DIR with the patched Unicorn and its shims, and the built worker"]
fn two_emulated_processors_rows_are_in_the_runs_time() {
    let dir = PathBuf::from(
        std::env::var_os("SWEEPERSIM_UNICORN_DIR").expect("set SWEEPERSIM_UNICORN_DIR"),
    );
    let library = dir.join(if cfg!(windows) {
        "unicorn.dll"
    } else {
        "libunicorn.2.dylib"
    });
    let worker = build_dir().join(format!(
        "sweepersim-unicorn-worker{}",
        std::env::consts::EXE_SUFFIX
    ));
    let temp = Scratch::new();
    let boot = temp.0.join("boot");
    std::fs::create_dir_all(boot.join("app")).unwrap();
    let entry = |name: &str| {
        let mut entry = format!(
            "070701{}{:08x}{}{:08x}{:08x}",
            "0".repeat(48),
            0,
            "0".repeat(32),
            name.len() + 1,
            0
        );
        entry = format!("{entry}{name}\0");
        entry.extend(std::iter::repeat_n(
            '\0',
            entry.len().next_multiple_of(4) - entry.len(),
        ));
        entry
    };
    for (name, bytes) in [
        ("params", vec![0; 64]),
        ("fex.bin", vec![0; 4]),
        ("app/start", b"none".to_vec()),
        (
            "flat.cpio",
            format!("{}{}", entry("init"), entry("TRAILER!!!")).into_bytes(),
        ),
    ] {
        std::fs::write(boot.join(name), bytes).unwrap();
    }
    let kernel = temp.0.join("kernel");
    // b .
    std::fs::write(&kernel, 0xeaff_fffeu32.to_le_bytes()).unwrap();
    let linux = SlotImage::Custom {
        artifacts: ImageArtifacts::BootDirectory {
            root: boot,
            kernel: Some(kernel),
        },
    };
    let host = HostSettings {
        unicorn_library: Some(library),
        shim_dir: Some(dir),
        unicorn_worker: Some(worker),
    };
    assert_rows_in_the_runs_time(config(&[("ap", linux), ("mcu", mcu_image(&temp))]), host);
}

/// The K10+, its processor virtualised, booting a kernel that only loops.
#[cfg(target_os = "macos")]
#[test]
#[ignore = "creates a VM and needs the built worker"]
fn a_virtualised_processors_rows_are_in_the_runs_time() {
    let temp = Scratch::new();
    let file = |name: &str, bytes: &[u8]| {
        let path = temp.0.join(name);
        std::fs::write(&path, bytes).unwrap();
        path
    };
    // An AArch64 `Image`: a branch over its header, the magic, and `b .`.
    let mut image = [0u8; 68];
    image[..4].copy_from_slice(&0x1400_0010u32.to_le_bytes());
    image[56..60].copy_from_slice(b"ARM\x64");
    image[64..].copy_from_slice(&0x1400_0000u32.to_le_bytes());
    let kernel = ImageArtifacts::Kernel {
        image: file("Image", &image),
        tree: file(
            "tree.dtb",
            &sweepersim_hypervisor_worker::fdt::build(256 << 20, 4, "", None),
        ),
        initrd: None,
    };
    // The hypervisor takes only a program signed for it.
    let worker = temp.0.join("sweepersim-hypervisor-worker");
    std::fs::copy(build_dir().join("sweepersim-hypervisor-worker"), &worker)
        .expect("build the worker first");
    let repository = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let signed = std::process::Command::new("codesign")
        .args(["--force", "--sign", "-", "--entitlements"])
        .arg(repository.join("crates/hypervisor-worker/entitlements.plist"))
        .arg(&worker)
        .status()
        .unwrap();
    assert!(signed.success());
    // The only test of this program that names one.
    std::env::set_var("SWEEPERSIM_HYPERVISOR_WORKER", &worker);
    let robot = repository.join("robots/k10-plus/robot.sdf");
    let slots = [(
        SlotId("linux".into()),
        SlotImage::Custom { artifacts: kernel },
    )]
    .into();
    let config = AppSession::config(
        robot.to_str().unwrap(),
        repository.join("crates/engine/tests/fixtures/room.json"),
        slots,
    )
    .unwrap();
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    session.resume().unwrap();
    let begun = std::time::Instant::now();
    while session.state().unwrap().ns < 1000 * MS {
        assert!(
            begun.elapsed().as_secs() < 60,
            "a second of the run did not pass: {:?}",
            session.state()
        );
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    session.pause().unwrap();
    assert_in_the_runs_time(&session);
    assert_eq!(session.stop().unwrap().error, None);
}

/// The newest live row of a library run of `robot` in `scene`, a tenth of a
/// second in.
fn library_row(robot: &str, scene: &str) -> sweepersim_engine::host::LiveRow {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join(scene);
    let library = built(&build_dir(), "minimal_universal");
    let slots = [(
        SlotId("all".into()),
        SlotImage::FirmwareLibrary { path: library },
    )]
    .into();
    let mut config = AppSession::config(robot, scene, slots).unwrap();
    config.pace = Pace::Maximum;
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    step(&session, 100);
    latest(|after, out| session.live(after, out)).expect("a live row")
}

/// What the engine simulates of a part is in the row, whatever runs the
/// firmware: with a station in the scene and without one.
#[test]
fn a_library_runs_row_tells_what_the_engine_simulates() {
    use sweepersim_engine::view::Signals;
    let docked = library_row("roborock_s50", "../../scenes/default/house.json");
    let told = Signals::from(&docked);
    assert_eq!(
        (told.wall, told.cliff_adc, told.ir, told.dock[0]),
        (2, 1, 1, 2),
        "{docked:?}"
    );
    assert!(
        docked.wall > 0 && docked.cliff_adc.iter().all(|&code| code > 2000),
        "{docked:?}"
    );
    // Neither the K10+ nor this room has a station; the K10+ has no floor
    // codes and no wall sensor.
    let bare = Signals::from(&library_row(
        "switchbot_k10_plus",
        "../../scenes/bathroom/bathroom.json",
    ));
    assert_eq!((bare.wall, bare.cliff_adc, bare.ir), (0, 0, 2));
    assert_eq!(bare.cliff[..3], [2; 3]);
    // No wall response, no wiring for floor codes, and no battery figures, so
    // neither the receivers nor the contacts are simulated.
    let unwired = Signals::from(&library_row("roborock_s6_pure", "tests/fixtures/room.json"));
    assert_eq!((unwired.wall, unwired.cliff_adc, unwired.ir), (0, 0, 0));
    let g1 = Signals::from(&library_row(
        "xiaomi_mijia_g1_mjstg1",
        "tests/fixtures/room.json",
    ));
    assert_eq!((g1.wall, g1.cliff_adc, g1.ir), (0, 0, 0));
}
