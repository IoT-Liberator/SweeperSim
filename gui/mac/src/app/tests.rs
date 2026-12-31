//! Runs driven through the functions of `app.h` themselves.
mod form;

use super::{
    actions::sweepersim_app_do_v1, exports::*, read::sweepersim_app_read_v1, rows::*, state::*,
    watch::*, *,
};
use crate::abi::Write;
use serde_json::{json, Value};
use std::{
    ffi::{c_void, CString},
    path::{Path, PathBuf},
    process::Command,
    ptr, thread,
    time::{Duration, Instant},
};
use sweepersim_engine::host::{LiveRow, McuRow, TruthRow, ValueRow};

#[path = "../../../../crates/engine/tests/common/files.rs"]
#[allow(dead_code)]
mod files;

fn repository() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn recordings() -> PathBuf {
    std::env::temp_dir().join(format!("sweepersim-app-{}", std::process::id()))
}

unsafe extern "C" fn keep(user: *mut c_void, bytes: *const u8, len: usize) {
    // SAFETY: `user` is the `Vec` of `said_by`, and the bytes hold for the call.
    unsafe { (*user.cast::<Vec<u8>>()).extend_from_slice(std::slice::from_raw_parts(bytes, len)) }
}

fn said_by(call: impl FnOnce(Option<Write>, *mut c_void) -> i32) -> (i32, String) {
    let mut bytes = Vec::<u8>::new();
    let status = call(Some(keep), (&mut bytes as *mut Vec<u8>).cast());
    (status, String::from_utf8(bytes).unwrap())
}

fn c(value: &Value) -> CString {
    CString::new(value.to_string()).unwrap()
}

/// The handle, driven as the Swift app drives it.
struct Handle(*mut App);

impl Handle {
    fn open() -> Self {
        Self::open_keeping(None, "")
    }

    /// A handle that keeps what is chosen in `preferences`.
    fn open_keeping(preferences: Option<&Path>, robot: &str) -> Self {
        let config = c(&json!({
            "resources": repository(), "libraries": files::build_dir(),
            "recordings": recordings(), "language": "en",
            "preferences": preferences, "robot": robot,
        }));
        let mut app = ptr::null_mut();
        // SAFETY: a NUL-terminated text and room for the handle, both alive for the call.
        let (status, why) = said_by(|out, user| unsafe {
            sweepersim_app_open_v1(config.as_ptr(), &mut app, out, user)
        });
        assert_eq!((status, why.as_str()), (0, ""));
        Self(app)
    }

    fn tell(&mut self, action: Value) -> (i32, String) {
        let action = c(&action);
        // SAFETY: the handle is from `open` and this thread's until it is dropped; the action is
        // NUL-terminated.
        said_by(|out, user| unsafe { sweepersim_app_do_v1(self.0, action.as_ptr(), out, user) })
    }

    fn act(&mut self, action: Value) {
        assert_eq!(self.tell(action), (0, String::new()));
    }

    fn poll(&mut self) -> State {
        let mut state = State::default();
        // SAFETY: the handle is from `open` and this thread's until it is dropped; `state` is this
        // frame's.
        unsafe { sweepersim_app_poll_v1(self.0, &mut state) };
        state
    }

    /// Poll until `ready`.
    fn until(&mut self, what: &str, mut ready: impl FnMut(&mut Self, &State) -> bool) -> State {
        let end = Instant::now() + Duration::from_secs(60);
        loop {
            let state = self.poll();
            if ready(self, &state) {
                return state;
            }
            assert!(Instant::now() < end, "never came: {what}; {}", self.said());
            thread::sleep(Duration::from_millis(5));
        }
    }

    fn read(&self, what: Value) -> Value {
        let what = c(&what);
        // SAFETY: the handle is from `open` and this thread's until it is dropped; the question is
        // NUL-terminated.
        let (status, said) = said_by(|out, user| unsafe {
            sweepersim_app_read_v1(self.0, what.as_ptr(), out, user)
        });
        assert_eq!(status, 0, "{said}");
        serde_json::from_str(&said).unwrap()
    }

    fn said(&self) -> Value {
        self.read(json!("said"))
    }

    fn rows<T: Copy>(&self, kind: u32, from: u64) -> Vec<T> {
        let mut count = 0;
        // SAFETY: the handle is from `open` and this thread's until it is dropped; `count` is this
        // frame's.
        let rows = unsafe { sweepersim_app_rows_v1(self.0, kind, from, &mut count) };
        if count == 0 {
            assert!(rows.is_null());
            return Vec::new();
        }
        // SAFETY: the app lends `count` rows of the kind, until the next poll.
        unsafe { std::slice::from_raw_parts(rows.cast::<T>(), count as usize) }.to_vec()
    }

    fn export(&self, job: Value) -> String {
        let job = c(&job);
        // SAFETY: the handle is from `open` and this thread's until it is dropped; the job is NUL-
        // terminated.
        let job = unsafe { sweepersim_app_job_v1(self.0, job.as_ptr()) };
        assert!(!job.is_null());
        // A job is finished off the main thread.
        let job = job as usize;
        thread::spawn(move || {
            // SAFETY: the job is from `job_v1` and finished once, here.
            let (status, text) = said_by(|out, user| unsafe {
                sweepersim_job_finish_v1(job as *mut Job, out, user)
            });
            assert_eq!(status, 0);
            text
        })
        .join()
        .unwrap()
    }

    fn close(mut self) {
        self.act(json!("close"));
        self.until("closed", |_, s| s.flags & CLOSED != 0);
    }
}

impl Drop for Handle {
    fn drop(&mut self) {
        // SAFETY: the handle is from `open` and freed once, here.
        unsafe { sweepersim_app_free_v1(self.0) };
    }
}

fn library_run() -> Value {
    json!({"start": {
        "scene": repository().join("crates/engine/tests/fixtures/room.json"),
        "whole": files::built(&files::build_dir(), "minimal_universal"),
    }})
}

fn running(app: &mut Handle) -> State {
    app.until("a run that goes on", |_, s| {
        s.flags & (RUNNING | STARTING | PAUSED) == RUNNING && s.tick > 0 && s.flags & POSE != 0
    })
}

#[test]
fn a_run_starts_pauses_steps_resets_stops_and_closes() {
    let mut app = Handle::open();
    let ready = app.poll();
    assert_eq!((ready.run, ready.flags), (0, 0));
    assert_eq!(app.said()["phase"], "Ready");
    assert!(app.rows::<LiveRow>(LIVE, 0).is_empty());

    app.act(library_run());
    let starting = app.poll();
    assert_ne!(starting.flags & (BUSY | RUNNING), 0);
    let state = running(&mut app);
    assert_eq!(state.run, 1);
    assert_eq!(state.flags & (BUSY | BENCH | BOARD), BUSY);
    assert_ne!(state.flags & TAKES_SPEED, 0);
    assert_eq!(state.speed_asked, 1.);
    let said = app.said();
    assert_eq!(
        (said["phase"].as_str(), said["fault"].as_str()),
        (Some("Running"), Some(""))
    );
    assert_eq!(said["parts"]["logic_analyzer"], false);
    let telemetry = PathBuf::from(said["recording"].as_str().unwrap());
    assert!(telemetry.starts_with(recordings()) && telemetry.is_file());
    assert!(Path::new(said["log_file"].as_str().unwrap()).is_file());

    // Lent rows after a poll.
    let state = app.until("live rows", |_, s| s.live_revision > 0);
    let live: Vec<LiveRow> = app.rows(LIVE, 0);
    assert_eq!(live.len(), 1);
    assert_eq!(
        state.tick,
        (u128::from(live[0].ns) * 72).div_ceil(1000) as u64
    );
    let truth: Vec<TruthRow> = app.rows(TRUTH, 0);
    assert_eq!(truth[0].pose, state.pose);
    assert!(app.rows::<LiveRow>(LIVE, 1).is_empty());
    assert!(app.rows::<u8>(999, 0).is_empty());
    // SAFETY: the handle is from `open` and this thread's until it is dropped.
    let view = unsafe { sweepersim_app_view_v1(app.0) };
    assert!(!view.is_null());
    assert!(app.poll().physics_revision > 0);

    app.act(json!("play"));
    let paused = app.poll();
    assert_ne!(paused.flags & PAUSED, 0, "pause shows at the click");
    assert_eq!(app.said()["phase"], "Paused");
    // The answer to the pause, and what was told before it.
    thread::sleep(Duration::from_millis(200));
    let at = app.poll().tick;
    app.act(json!({"step": 72_000}));
    assert_ne!(app.poll().flags & (STEPPING | PAUSED), 0);
    app.until("the step", |_, s| s.tick > at && s.flags & STEPPING == 0);

    // The last of the speed list, 4×.
    app.act(json!({"speed": 4}));
    assert_eq!(app.poll().speed_asked, 4.);
    app.act(json!("play"));
    app.until("a speed", |_, s| s.speed_reached > 0.);

    // Reset: another run of the same settings, at the chosen speed.
    let consoles = app.poll().consoles_revision;
    app.act(json!("again"));
    let again = app.until("the run after it", |_, s| s.run == 2 && s.tick > 0);
    assert_eq!(again.speed_asked, 4.);
    assert!(again.consoles_revision >= consoles);

    app.act(json!("stop"));
    let stopped = app.until("the end", |_, s| s.flags & (RUNNING | BUSY) == 0);
    assert_eq!(stopped.run, 2);
    assert_eq!(app.said()["phase"], "Stopped");
    assert_eq!(app.said()["fault"], "");
    app.close();
}

#[test]
fn a_refusal_comes_from_do_and_the_runs_own_from_said() {
    let mut app = Handle::open();
    for wrong in [
        json!("jump"),
        json!({"speed": 99}),
        json!({"key": "power"}),
        json!({"fit": ["lid", true]}),
        json!({"start": {"scnee": "room.json"}}),
    ] {
        let (status, why) = app.tell(wrong.clone());
        assert!(status == 1 && !why.is_empty(), "{wrong}: {status} {why}");
    }
    app.act(library_run());
    running(&mut app);
    app.act(json!({"command": "no-such-command"}));
    app.until("the refusal", |app, _| app.said()["fault"] != "");
    assert_eq!(app.said()["phase"], "Running");
    app.close();
}

#[test]
fn a_scene_that_is_missing_at_the_first_start_opens_the_built_in_one() {
    let mut app = Handle::open();
    let missing = json!({"start": {
        "scene": "no-such-scene.json",
        "whole": files::built(&files::build_dir(), "minimal_universal"),
    }});
    app.act(missing.clone());
    let built_in = running(&mut app);
    assert_eq!(built_in.run, 1);
    let said = app.said();
    assert_eq!(said["fault"], "no-such-scene.json does not exist.");
    let scene = said["scene"].as_str().unwrap().to_owned();
    assert!(Path::new(&scene).is_file(), "{said}");

    // With a run open, a start that fails keeps it, and says why.
    app.act(json!("stop"));
    app.until("the end", |_, s| s.flags & (RUNNING | BUSY) == 0);
    let tick = app.poll().tick;
    app.act(missing);
    let failed = app.until("the failure", |app, s| {
        s.flags & BUSY == 0 && app.said()["fault"] != ""
    });
    assert_eq!((failed.run, failed.tick), (1, tick));
    assert!(!app.rows::<LiveRow>(LIVE, 0).is_empty());
    assert!(!app.said()["parts"].is_null());
    assert_eq!(app.said()["scene"], scene.as_str());
    assert_eq!(app.said()["fault"], "no-such-scene.json does not exist.");
    app.close();
}

#[test]
fn another_thread_watches_the_true_place_while_the_run_goes_on() {
    let mut app = Handle::open();
    // SAFETY: the handle is from `open` and this thread's until it is dropped.
    let watch = unsafe { sweepersim_app_watch_v1(app.0) } as usize;
    let truth = move || {
        let (mut run, mut row) = (0, TruthRow::default());
        // SAFETY: the watch is not freed before this thread is joined, and any thread may read it.
        let told =
            unsafe { sweepersim_watch_truth_v1(watch as *const Watcher, &mut run, &mut row) };
        (told == 1).then_some((run, row))
    };
    assert!(truth().is_none());
    app.act(library_run());
    running(&mut app);
    let seen = thread::spawn(move || {
        let end = Instant::now() + Duration::from_secs(60);
        let (first_run, first) = loop {
            if let Some(seen) = truth() {
                break seen;
            }
            assert!(Instant::now() < end);
        };
        // The run goes on although nobody polls.
        while truth().unwrap().1.sequence == first.sequence {
            assert!(Instant::now() < end);
        }
        first_run
    });
    assert_eq!(seen.join().unwrap(), 1);
    // The watch outlives the app and then has no run.
    drop(app);
    assert!(truth().is_none());
    // SAFETY: freed once; the thread that read it has been joined.
    unsafe { sweepersim_watch_free_v1(watch as *mut Watcher) };
}

#[test]
fn closing_during_a_run_leaves_whole_files() {
    let mut app = Handle::open();
    app.act(library_run());
    running(&mut app);
    let log = app.said()["log_file"].as_str().unwrap().to_owned();
    app.act(json!("close"));
    app.until("closed", |_, s| s.flags & CLOSED != 0);
    let log = std::fs::read_to_string(log).unwrap();
    assert!(log.ends_with('\n'));
    let last = log.lines().last().unwrap();
    assert!(serde_json::from_str::<Value>(last).is_ok(), "{last}");
}

#[test]
fn the_mcu_alone_tells_its_console_transfers_and_registers() {
    let firmware = sweepersim_gui_shared::self_test::fixture("echo")
        .unwrap()
        .flash;
    let mut app = Handle::open();
    app.act(json!({"start": {
        "scene": repository().join("crates/engine/tests/fixtures/room.json"),
        "flash": firmware,
    }}));
    let waiting = app.until("the bench", |_, s| s.run > 0 && s.registers_revision > 0);
    assert_eq!(waiting.flags & (BENCH | PAUSED), BENCH | PAUSED);
    assert!(!app.rows::<ValueRow>(REGISTERS, 0).is_empty());
    assert_eq!(app.rows::<McuRow>(MCU, 0).len(), 1);

    app.act(json!("play"));
    let line = "The test firmware has started";
    app.until("the console", |app, _| {
        app.read(json!({"console": {"linux": false, "after": 0}}))["lines"][0] == line
    });
    let state = app.poll();
    assert!(state.consoles_revision > 0);
    let console = app.read(json!({"console": {"linux": false, "after": 0}}));
    let total = console["total"].as_u64().unwrap();
    let none = app.read(json!({"console": {"linux": false, "after": total}}));
    assert_eq!(none["lines"], json!([]));

    let sent = state.transfers[1];
    assert_eq!(sent, line.len() as u64 + 1);

    // The words of the run are taken from the session by its number.
    let asked = |run| {
        json!({"run": run, "selection": "usart1", "running": true, "bench": true,
        "emulated": true, "motor": true, "has_board": true})
    };
    let card = app.read(json!({"card": asked(state.run)}));
    assert!(card["registers"][0][1].is_string(), "{card}");
    assert_eq!(card["counts"]["usart1_tx"], format!("{sent} B"));
    let latest = app.read(json!({"latest": asked(state.run)}));
    assert_eq!(latest.as_array().unwrap().len(), 8);
    let dump = app.read(json!({"dump": asked(state.run)}));
    assert!(dump.as_str().unwrap().contains("PC "), "{dump}");
    let detail = app.read(json!({"detail": asked(state.run)}));
    assert!(!detail.as_array().unwrap().is_empty(), "{detail}");
    assert!(app.read(json!({"card": asked(0)}))["registers"].is_null());
    let mut out = [Transfer::default(); 4];
    let mut upto = 0;
    // SAFETY: the handle is from `open` and this thread's until it is dropped; `out` holds the four
    // rows asked for.
    let count =
        unsafe { sweepersim_app_transfers_v1(app.0, 1, u64::MAX, out.as_mut_ptr(), 4, &mut upto) };
    assert_eq!((count, upto), (4, sent));
    assert_eq!(out[3].value, u64::from(b'\n'));
    assert!(out.windows(2).all(|two| two[0].tick <= two[1].tick));
    // SAFETY: the handle is from `open` and this thread's until it is dropped; no rows are asked
    // for, so none is written.
    let before = unsafe { sweepersim_app_transfers_v1(app.0, 1, 0, ptr::null_mut(), 0, &mut upto) };
    assert_eq!((before, upto), (0, 0));

    let csv = app.export(json!({"transfers": {"mcu": true, "linux": true, "tick": u64::MAX}}));
    assert!(csv.lines().count() as u64 > sent, "{csv}");
    assert!(!app.export(json!("scan")).is_empty());

    app.act(json!({"place": [0.5, 0.5, 0.]}));
    app.act(json!({"drive": [0.1, 0.]}));
    app.until("the bench drives", |_, s| s.flags & PAUSED == 0);
    app.close();
}

#[test]
fn a_panic_becomes_a_fault_of_the_run() {
    let mut app = Handle::open();
    app.act(library_run());
    running(&mut app);
    // SAFETY: the handle is this thread's, and nothing is lent.
    let inner = unsafe { &mut *app.0 };
    let mut state = State::default();
    inner.survive(&mut state, |_| panic!("as a poll may"));
    assert_eq!((state.run, state.flags & (RUNNING | BUSY)), (0, 0));
    let said = app.said();
    assert_eq!(said["phase"], "Error");
    assert_ne!(said["fault"], "");
}

/// `app.h` compiles on its own as C, and its layouts are those of this crate.
#[test]
fn the_header_declares_the_layouts_of_the_app() {
    macro_rules! layout {
        ($c:literal, $rust:ty, $($field:ident),+) => {{
            let mut lines = format!("_Static_assert(sizeof({c}) == {s}u, \"{c}\");\n",
                c = $c, s = size_of::<$rust>());
            $(lines += &format!(
                "_Static_assert(offsetof({c}, {f}) == {o}u, \"{c}.{f}\");\n",
                c = $c, f = stringify!($field), o = std::mem::offset_of!($rust, $field));)+
            lines
        }};
    }
    let mut source = String::from("#include <stddef.h>\n#include \"app.h\"\n");
    source += &layout!(
        "sweepersim_app_state",
        State,
        run,
        flags,
        reserved,
        tick,
        speed_asked,
        speed_reached,
        gap_ms,
        lamp_pct,
        pose,
        transfers,
        said_revision,
        consoles_revision,
        live_revision,
        physics_revision,
        map_revision,
        scan_revision,
        trail_revision,
        soft_revision,
        cloud_list,
        cloud_points,
        counters_revision,
        registers_revision,
        gaps_revision,
        samples_lost,
        events_lost
    );
    source += &layout!("sweepersim_app_gap", Gap, from, to);
    source += &layout!(
        "sweepersim_transfer",
        Transfer,
        tick,
        channel,
        reserved,
        value,
        reply
    );
    for (name, value) in [
        ("BUSY", BUSY),
        ("STARTING", STARTING),
        ("RUNNING", RUNNING),
        ("PAUSED", PAUSED),
        ("STOPPING", STOPPING),
        ("STEPPING", STEPPING),
        ("AWAITING", AWAITING),
        ("BENCH", BENCH),
        ("BOARD", BOARD),
        ("TAKES_SPEED", TAKES_SPEED),
        ("TAKES_STEP", TAKES_STEP),
        ("GAP", GAP),
        ("LAGGING", LAGGING),
        ("CLOSED", CLOSED),
        ("POSE", POSE),
        ("CHANNELS", CHANNELS as u32),
        ("LIVE", LIVE),
        ("TRUTH", TRUTH),
        ("MCU", MCU),
        ("REGISTERS", REGISTERS),
        ("COUNTERS", COUNTERS),
        ("TRAIL", TRAIL),
        ("SCAN", SCAN),
        ("SOFT", SOFT),
        ("MAP", MAP),
        ("MAP_CLASSES", MAP_CLASSES),
        ("MAP_ROOMS", MAP_ROOMS),
        ("ROOMS", ROOMS),
        ("PATH", PATH),
        ("CLOUD", CLOUD),
        ("GAPS", GAPS),
    ] {
        source += &format!("_Static_assert(SWEEPERSIM_APP_{name} == {value}u, \"{name}\");\n");
    }
    // The rows are lent as the engine lays them out, under the names of session.h.
    for (name, size) in [
        ("live", size_of::<LiveRow>()),
        ("truth", size_of::<TruthRow>()),
        ("mcu", size_of::<McuRow>()),
        ("value", size_of::<ValueRow>()),
        ("point", size_of::<[f64; 2]>()),
        ("ray", size_of::<sweepersim_engine::host::RayRow>()),
        ("triangle", size_of::<[f32; 10]>()),
        ("map", size_of::<sweepersim_engine::host::MapHead>()),
        ("room", size_of::<sweepersim_engine::derived::RoomLabel>()),
        (
            "cloud_point",
            size_of::<sweepersim_engine::host::CloudRow>(),
        ),
    ] {
        source +=
            &format!("_Static_assert(sizeof(sweepersim_{name}_v1) == {size}u, \"{name}\");\n");
    }
    let folder = files::Scratch::new();
    let file = folder.0.join("layouts.c");
    std::fs::write(&file, source).unwrap();
    let status = Command::new("cc")
        .args(["-std=c11", "-Wall", "-Wextra", "-Werror", "-c"])
        .arg("-I")
        .arg(env!("CARGO_MANIFEST_DIR"))
        .arg(&file)
        .arg("-o")
        .arg(folder.0.join("layouts.o"))
        .status()
        .expect("a C compiler");
    assert!(status.success());
}

/// How long a poll holds the main thread, at the highest speed of the list.
/// It takes two minutes; alone on the computer, with
/// `cargo test --release -p sweepersim-mac measure_poll -- --ignored --nocapture`.
#[test]
#[ignore = "a measurement"]
fn measure_poll() {
    let firmware = sweepersim_gui_shared::self_test::fixture("echo")
        .unwrap()
        .flash;
    let room = repository().join("crates/engine/tests/fixtures/room.json");
    let bench = json!({"start": {"scene": room, "flash": firmware}});
    for (name, start) in [("library run", library_run()), ("MCU alone, traced", bench)] {
        let mut app = Handle::open();
        app.act(json!({"speed": 4}));
        app.act(json!({"wants": {"transfers": true, "cloud": true}}));
        app.act(start);
        app.until("the run", |_, s| s.run > 0);
        if name.starts_with("MCU") {
            app.act(json!("play"));
        }
        let mut times = Vec::new();
        let mut first = None;
        let end = Instant::now() + Duration::from_secs(60);
        let mut last = State::default();
        while Instant::now() < end {
            thread::sleep(Duration::from_millis(16));
            let began = Instant::now();
            last = app.poll();
            times.push(began.elapsed());
            first.get_or_insert(last.tick);
        }
        times.sort();
        let at = |part: usize| times[(times.len() - 1) * part / 100];
        println!(
            "POLL {name}: n {} median {:?} p99 {:?} max {:?}; reached {:.1}x, {:.0} virtual s",
            times.len(),
            at(50),
            at(99),
            at(100),
            last.speed_reached,
            (last.tick - first.unwrap()) as f64 / 72e6,
        );
        app.close();
    }
}
