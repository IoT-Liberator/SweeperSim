//! The session screen through the functions of `app.h`: the form, what is
//! remembered and the saved board paths.
use super::*;
use sweepersim_gui_shared::strings as s;

/// A job of the board paths or of a description, finished off the main thread.
fn work(app: &Handle, job: Value) -> (i32, String) {
    let job = c(&job);
    // SAFETY: the handle of this thread and a NUL-terminated text.
    let job = unsafe { sweepersim_app_job_v1(app.0, job.as_ptr()) };
    assert!(!job.is_null());
    let job = job as usize;
    thread::spawn(move || {
        // SAFETY: the job just made, finished once.
        said_by(|out, user| unsafe { sweepersim_job_finish_v1(job as *mut Job, out, user) })
    })
    .join()
    .unwrap()
}

/// The row of the draft's field `name`.
fn field<'a>(form: &'a Value, name: &str) -> &'a Value {
    let files = form["files"].as_array().unwrap();
    let found = files.iter().find(|file| file["file"] == name);
    found.unwrap_or_else(|| panic!("no field {name} in {form}"))
}

#[test]
fn the_form_chooses_what_runs_and_what_was_chosen_is_offered_again() {
    let kept = recordings().join("kept");
    let _ = std::fs::remove_dir_all(&kept);
    std::fs::create_dir_all(&kept).unwrap();
    let scene = repository().join("crates/engine/tests/fixtures/room.json");
    let flash = kept.join("flash.bin");
    // A stack pointer, a reset vector and a branch to itself.
    let mut image = Vec::new();
    for word in [0x2000_ff00_u32, 0x0800_0009] {
        image.extend(word.to_le_bytes());
    }
    image.extend(0xe7fe_u16.to_le_bytes());
    std::fs::write(&flash, image).unwrap();

    let mut app = Handle::open_keeping(Some(&kept), "");
    app.act(json!({"form": "open"}));
    let form = app.read(json!("form"));
    assert_eq!(form["rows"].as_array().unwrap().len(), 2);
    let chosen = app.read(json!("chosen"));
    assert_eq!(chosen["board"], false);

    // The bench, without a flash image, cannot start; with one it can.
    let bench = form["rows"][1]["options"].as_array().unwrap().len() - 1;
    app.act(json!({"form": {"processor": [1, bench]}}));
    let form = app.read(json!("form"));
    assert_eq!(form["bench"], true);
    assert!(form["refusal"].is_string());
    assert_eq!(field(&form, "mcu_image")["value"], "None selected");
    // The draft is not what runs until it is applied.
    assert_eq!(app.read(json!("chosen"))["bench"], false);
    app.act(json!({"form": {"file": ["mcu_image", flash]}}));
    assert!(app.read(json!("form"))["refusal"].is_null());
    app.act(json!({"form": "apply"}));
    let chosen = app.read(json!("chosen"));
    assert_eq!(chosen["bench"], true);
    assert_eq!(chosen["mcu_file"], "flash.bin");
    assert_eq!(chosen["revision"], 1);

    // Saved paths are for an emulated board; a bench is refused by its files.
    assert_eq!(work(&app, json!({"board": "present"})), (0, "false".into()));

    app.act(json!({"run": scene}));
    app.until("the bench", |_, s| s.run == 1 && s.flags & STARTING == 0);
    app.close();

    // Offered again, and nothing has started by itself.
    let mut again = Handle::open_keeping(Some(&kept), "");
    assert_eq!(again.poll().run, 0);
    assert_eq!(again.read(json!("chosen"))["bench"], true);
    drop(again);
    // A robot of the command line's own is not replaced.
    let other = Handle::open_keeping(Some(&kept), "switchbot_k10_plus");
    assert_eq!(other.read(json!("chosen"))["robot"], "switchbot_k10_plus");
    drop(other);
    // A file that is gone is named in the form.
    std::fs::remove_file(&flash).unwrap();
    let mut gone = Handle::open_keeping(Some(&kept), "");
    gone.act(json!({"form": "open"}));
    let warning = field(&gone.read(json!("form")), "mcu_image")["warning"].clone();
    assert!(warning.as_str().unwrap().contains("flash.bin"), "{warning}");
    drop(gone);
    std::fs::remove_dir_all(kept).unwrap();
}

#[test]
fn libraries_of_each_processor_come_back_beside_no_example_for_the_robot() {
    let kept = recordings().join("libraries");
    let _ = std::fs::remove_dir_all(&kept);
    std::fs::create_dir_all(&kept).unwrap();
    let scene = repository().join("crates/engine/tests/fixtures/room.json");
    let own = kept.join("own.dylib");

    let mut app = Handle::open_keeping(Some(&kept), "");
    app.act(json!({"form": "open"}));
    app.act(json!({"form": {"whole_robot": false}}));
    for name in ["mcu_library", "navigation_library"] {
        app.act(json!({"form": {"file": [name, own]}}));
    }
    app.act(json!({"form": "apply"}));
    app.act(json!({"run": scene}));
    app.close();

    let mut again = Handle::open_keeping(Some(&kept), "");
    again.act(json!({"form": "open"}));
    let form = again.read(json!("form"));
    for name in ["mcu_library", "navigation_library"] {
        assert_eq!(field(&form, name)["path"], json!(own), "{form}");
    }
    drop(again);
    std::fs::remove_dir_all(kept).unwrap();
}

#[test]
fn board_paths_are_saved_loaded_and_removed_as_jobs() {
    let kept = recordings().join("board");
    let _ = std::fs::remove_dir_all(&kept);
    std::fs::create_dir_all(&kept).unwrap();
    let scene = repository().join("crates/engine/tests/fixtures/room.json");
    let (flash, image) = (kept.join("flash.bin"), kept.join("linux.img"));
    std::fs::write(&flash, b"x").unwrap();
    std::fs::write(&image, b"x").unwrap();

    let mut app = Handle::open_keeping(Some(&kept), "");
    app.act(json!({"form": "open"}));
    // The last form of the Linux image before the bench is a flash image.
    let lines = app.read(json!("form"))["rows"][1]["options"]
        .as_array()
        .unwrap()
        .len();
    app.act(json!({"form": {"processor": [1, lines - 2]}}));
    app.act(json!({"form": {"processor": [0, 1]}}));
    app.act(json!({"form": {"file": ["linux_image", image]}}));
    app.act(json!({"form": {"file": ["mcu_image", flash]}}));
    let saved = app.read(json!("form"));
    assert_eq!(saved["board"], true);
    let save = json!({"board": {"save": {"scene": scene}}});
    assert_eq!(work(&app, save), (0, String::new()));
    assert_eq!(work(&app, json!({"board": "present"})), (0, "true".into()));

    app.act(json!({"form": "open"}));
    assert_ne!(app.read(json!("form"))["board"], true);
    let (status, text) = work(&app, json!({"board": "load"}));
    assert_eq!(status, 0, "{text}");
    app.act(json!({"form": {"loaded": text}}));
    assert_eq!(app.read(json!("form")), saved);

    assert_eq!(work(&app, json!({"board": "remove"})), (0, String::new()));
    let (status, why) = work(&app, json!({"board": "load"}));
    assert!(status == 1 && !why.is_empty(), "{status} {why}");
    // A description that cannot be read says why, and is not chosen.
    let (status, why) = work(&app, json!({"read_robot": kept.join("none.sdf")}));
    assert!(status == 1 && !why.is_empty(), "{status} {why}");
    app.close();
    std::fs::remove_dir_all(kept).unwrap();
}

#[test]
fn a_choice_that_cannot_be_kept_is_told() {
    let flash = sweepersim_gui_shared::self_test::fixture("echo")
        .unwrap()
        .flash;
    // A file where the folder of what is kept should be.
    let folder = recordings().join("not a folder");
    std::fs::create_dir_all(recordings()).unwrap();
    std::fs::write(&folder, "").unwrap();
    let mut app = Handle::open_keeping(Some(&folder), "");
    app.act(json!({"form": "open"}));
    let form = app.read(json!("form"));
    let bench = form["rows"][1]["options"].as_array().unwrap().len() - 1;
    app.act(json!({"form": {"processor": [1, bench]}}));
    app.act(json!({"form": {"file": ["mcu_image", flash]}}));
    app.act(json!({"form": "apply"}));
    app.act(json!({"run": repository().join("crates/engine/tests/fixtures/room.json")}));
    app.until("the failed write", |app, _| app.said()["fault"] != "");
    app.close();
}

#[test]
fn a_chip_id_pasted_into_the_form_is_kept_for_the_run_and_nowhere_else() {
    let kept = recordings().join("chip-id");
    let _ = std::fs::remove_dir_all(&kept);
    std::fs::create_dir_all(&kept).unwrap();
    let scene = repository().join("crates/engine/tests/fixtures/room.json");
    // An image alone in its folder; made up, so the run does not start.
    let image = kept.join("linux.img");
    std::fs::write(&image, b"x").unwrap();
    const ID: &str = "000102030405060708090a0b0c0d0e0f";
    let look = |app: &mut Handle| {
        assert_eq!(work(app, json!("chip_id")), (0, String::new()));
        app.act(json!({"form": "chip_id_looked"}));
        app.read(json!("form"))["chip_id"].clone()
    };

    let mut app = Handle::open_keeping(Some(&kept), "roborock_s50");
    app.act(json!({"form": "open"}));
    assert!(app.read(json!("form"))["chip_id"].is_null(), "libraries");
    let lines = app.read(json!("form"))["rows"][1]["options"]
        .as_array()
        .unwrap()
        .len();
    app.act(json!({"form": {"processor": [1, lines - 2]}}));
    app.act(json!({"form": {"processor": [0, 1]}}));
    app.act(json!({"form": {"file": ["linux_image", image]}}));
    app.act(json!({"form": {"file": ["mcu_image", image]}}));
    assert!(app.read(json!("form"))["chip_id"]["unread"].is_string());
    let field = look(&mut app);
    assert_eq!(field["note"], json!(s::settings_chip_id_missing()));
    assert!(field["unread"].is_null(), "{field}");
    app.act(json!({"form": {"chip_id": "01"}}));
    assert!(app.read(json!("form"))["refusal"].is_string());
    app.act(json!({"form": {"chip_id": format!("{ID}\n")}}));
    assert!(app.read(json!("form"))["refusal"].is_null());
    app.act(json!({"form": "apply"}));
    assert!(!app.read(json!("chosen")).to_string().contains("0102"));
    app.act(json!({"run": scene}));
    app.until("the start's end", |_, s| s.flags & STARTING == 0);
    assert!(!app.said().to_string().contains("0102"), "{}", app.said());

    // The next form reads it from its file.
    app.act(json!({"form": "open"}));
    assert_eq!(look(&mut app)["text"], json!(ID));
    app.close();
    let preferences = std::fs::read_to_string(kept.join("preferences.json")).unwrap();
    assert!(!preferences.contains("0102"), "{preferences}");
    assert_eq!(
        std::fs::read(kept.join("chip_id_roborock_s50.bin"))
            .unwrap()
            .len(),
        16
    );
    std::fs::remove_dir_all(kept).unwrap();
}
