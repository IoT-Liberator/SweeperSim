// SPDX-License-Identifier: Apache-2.0

use super::*;
use crate::library_runner::firmware::test_library;
use crate::{
    host::{AppSession, HostSettings, RecordInputs},
    library_runner::engine::{Engine, LibrarySet},
    scene::command::SceneSpec,
    session::{SlotId, SlotImage, VirtualDuration},
};

/// Its own, which the other tests' libraries do not push this one out of.
static OWN: Ahead = Ahead(Mutex::new(Vec::new()));

fn awaited(ahead: &Ahead, path: &Path, copies: usize) {
    for _ in 0..500 {
        if ahead.ready(path) >= copies {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    panic!("{copies} copies of {} never stood ready", path.display());
}

fn prepare(path: &Path, copies: usize) {
    OWN.prepare(path, std::fs::read(path).unwrap(), copies);
    awaited(&OWN, path, copies);
}

#[test]
fn a_copy_made_ready_is_what_the_next_load_takes() {
    let file = test_library("counter");
    prepare(&file, 2);
    let ready: Vec<PathBuf> = OWN.held()[0].copies.iter().map(|c| c.0.clone()).collect();
    assert_ne!(ready[0], ready[1]);
    let step = |loaded: &Loaded| loaded.table.step.map(|f| f as usize);
    let (first, second) = (OWN.take(&file).unwrap(), OWN.take(&file).unwrap());
    assert_ne!(step(&first), step(&second));

    // A changed file is copied anew.
    prepare(&file, 1);
    let other = test_library("other_board");
    std::fs::copy(&other, &file).unwrap();
    let changed = OWN.take(&file).unwrap();
    assert_eq!(changed.made_for().0.as_deref(), Some("g1_mainboard"));
    std::fs::remove_file(file).unwrap();
    std::fs::remove_file(other).unwrap();
}

#[test]
fn making_ready_runs_nothing_of_a_library() {
    static ALONE: Ahead = Ahead(Mutex::new(Vec::new()));
    let file = test_library("dies_on_load");
    ALONE.prepare(&file, std::fs::read(&file).unwrap(), 2);
    awaited(&ALONE, &file, 2);
    std::fs::remove_file(file).unwrap();
}

#[test]
fn a_library_is_loaded_once_to_be_asked_and_made_ready_by_no_question() {
    let file = test_library("counter");
    assert_eq!(made_for(&file).unwrap().1, "ap mcu");
    let loads = LOADS.with(std::cell::Cell::get);
    assert_eq!(made_for(&file).unwrap().1, "ap mcu");
    assert_eq!(LOADS.with(std::cell::Cell::get), loads);
    assert_eq!(AHEAD.ready(&file), 0);
    std::fs::remove_file(file).unwrap();
}

#[test]
fn what_processes_that_are_gone_left_is_swept() {
    let directory = std::env::temp_dir().join(format!("sweepersim-sweep-{}", std::process::id()));
    std::fs::create_dir_all(&directory).unwrap();
    let dll = std::env::consts::DLL_SUFFIX;
    let gone = [
        "sweepersim-11.lock".to_string(),
        format!("sweepersim-11-0{dll}"),
        format!("sweepersim-11-1{dll}"),
        // Without a lock file nobody holds it.
        format!("sweepersim-12-0{dll}"),
        "sweepersim-13.lock".to_string(),
        // The caller's own number, of an earlier process.
        format!("sweepersim-14-0{dll}"),
    ];
    let kept = [
        "sweepersim-21.lock".to_string(),
        format!("sweepersim-21-0{dll}"),
        "sweepersim-14.lock".to_string(),
        format!("sweepersim-test-11-0-counter{dll}"),
        format!("sweepersim-11{dll}"),
        format!("sweepersim-11-x{dll}"),
        format!("other-11-0{dll}"),
    ];
    for name in gone.iter().chain(&kept) {
        std::fs::write(directory.join(name), "").unwrap();
    }
    let living = hold(&directory.join("sweepersim-21.lock"));
    assert!(living.is_some());
    sweep(&directory, 14);
    for name in &gone {
        assert!(!directory.join(name).exists(), "{name} was kept");
    }
    for name in &kept {
        assert!(directory.join(name).exists(), "{name} was removed");
    }
    drop(living);
    std::fs::remove_dir_all(directory).unwrap();
}

/// The loader resolves the path it is given, as of `/var` on macOS: the file
/// is still named as the user gave it.
#[test]
fn a_file_that_does_not_load_is_named_as_given() {
    let directory = std::env::temp_dir().join(format!("sweepersim-load-{}", std::process::id()));
    std::fs::create_dir_all(directory.join("inner")).unwrap();
    let file = directory.join("inner").join("..").join("text");
    std::fs::write(&file, "not a library").unwrap();
    let said = open_library(&file, Path::new("notes.txt")).err().unwrap();
    assert!(
        said.to_string()
            .starts_with("notes.txt could not be loaded"),
        "{said}"
    );
    assert!(
        !said
            .to_string()
            .contains(&format!("sweepersim-load-{}", std::process::id())),
        "{said}"
    );
    std::fs::remove_dir_all(directory).unwrap();
}

/// Set for the process that runs one of these tests and nothing else.
const ALONE: &str = "SWEEPERSIM_TEST_ALONE";

/// The copies and bodies that starts have had to make themselves.
fn cold() -> (u64, u64) {
    let bodies = crate::physics::COLD_BODIES.load(Ordering::Relaxed) as u64;
    (COLD.load(Ordering::Relaxed), bodies)
}

fn repository(file: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(file)
}

/// A second of a run in the house as an app makes it, and its recording.
fn recorded(library: &Path, name: &str) -> Vec<u8> {
    let path = library.to_path_buf();
    let slots = [(SlotId("all".into()), SlotImage::FirmwareLibrary { path })];
    let scene = repository("scenes/default/house.json");
    let mut config = AppSession::config("roborock_s50", scene, slots.into()).unwrap();
    let path = std::env::temp_dir().join(format!("{name}-{}.rec", std::process::id()));
    config.libraries.record = Some(RecordInputs {
        path: path.clone(),
        from_ms: 0,
        to_ms: None,
        max_bytes: 1 << 30,
        slot: None,
    });
    let session = AppSession::open(config, HostSettings::default(), None).unwrap();
    session.start().unwrap();
    session.step(VirtualDuration(1_000_000_000)).unwrap();
    assert_eq!(session.state().unwrap().ns, 1_000_000_000);
    assert_eq!(session.stop().unwrap().error, None);
    drop(session);
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    bytes
}

/// What the command line does: the libraries in a world, with no app.
fn started_without_an_app(library: &Path) {
    let robot = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    let libraries = [("all".to_string(), library.to_path_buf())];
    let library_set = LibrarySet::of(std::sync::Arc::new(robot), &libraries).unwrap();
    let scene = format!("lidar 40 40 0.1 2 2 0 {}", ".".repeat(1600));
    let scene = SceneSpec::parse(&scene).unwrap();
    drop(Engine::open(&library_set, &scene, None, None, Default::default()).unwrap());
}

fn in_a_process_of_its_own() {
    let library = test_library("scan");
    // Without an app, nothing is made ready for a next start.
    started_without_an_app(&library);
    started_without_an_app(&library);
    assert_eq!(cold(), (2, 2));
    assert_eq!(AHEAD.ready(&library), 0);

    let first = recorded(&library, "first");
    assert_eq!(cold(), (3, 3));
    awaited(&AHEAD, &library, 1);
    let second = recorded(&library, "second");
    assert_eq!(cold(), (3, 3), "the second start made its own");
    assert!(first == second, "a prepared run differs");

    awaited(&AHEAD, &library, 1);
    let both: Vec<Vec<u8>> = std::thread::scope(|scope| {
        let runs = ["left", "right"].map(|name| {
            let library = &library;
            scope.spawn(move || recorded(library, name))
        });
        runs.map(|run| run.join().unwrap()).into()
    });
    assert!(both.iter().all(|run| *run == first), "two at once differ");

    // The other order: unprepared after prepared.
    awaited(&AHEAD, &library, 1);
    AHEAD.held().clear();
    let robot = crate::description::resolve_value("roborock_s50")
        .unwrap()
        .robot;
    drop(crate::physics::SPARE.take(&robot.model));
    let before = cold();
    let again = recorded(&library, "again");
    assert_eq!(cold(), (before.0 + 1, before.1 + 1));
    assert!(again == first, "an unprepared run differs");
    std::fs::remove_file(library).unwrap();
}

/// A run that found its copies and its body ready is byte for byte the run that
/// made them itself, and a second start makes neither.
#[test]
fn a_prepared_run_is_the_unprepared_run() {
    if std::env::var_os(ALONE).is_some() {
        return in_a_process_of_its_own();
    }
    let name = "library_runner::loaded::tests::a_prepared_run_is_the_unprepared_run";
    let run = std::process::Command::new(std::env::current_exe().unwrap())
        .args(["--exact", name, "--nocapture"])
        .env(ALONE, "1")
        .output()
        .unwrap();
    let said = String::from_utf8_lossy(&run.stdout);
    let error = String::from_utf8_lossy(&run.stderr);
    assert!(run.status.success(), "{said}{error}");
    assert!(said.contains("1 passed"), "{said}");
}
