// SPDX-License-Identifier: Apache-2.0
//! An app whose files lie apart from its program says where, as a macOS bundle
//! does. The places are the process's, so this test is a program of its own.
use std::{fs, path::PathBuf, thread, time::Duration};
use sweepersim_gui_shared::{
    library, scenes, set_places, viewer, Keep, Places, Recordings, Session, Settings,
};

#[path = "../../../crates/engine/tests/common/files.rs"]
#[allow(dead_code)]
mod files;

#[test]
fn the_files_are_taken_from_where_the_app_says() {
    let scratch = files::Scratch::new();
    let resources = scratch.0.join("Contents/Resources");
    let libraries = scratch.0.join("Contents/Frameworks");
    let recordings = scratch.0.join("recordings");
    for folder in [&resources.join("Viewer"), &libraries] {
        fs::create_dir_all(folder).unwrap();
    }
    set_places(Places {
        resources: resources.clone(),
        libraries: libraries.clone(),
        recordings: Recordings {
            folder: recordings.clone(),
            keep: Keep::Newest(10),
        },
    });
    assert!(scenes()
        .iter()
        .all(|(_, file)| file.starts_with(resources.join("scenes"))));
    assert_eq!(viewer(), resources.join("Viewer/telemetry-view.html"));
    assert_eq!(library(), files::library(&libraries, "minimal_universal"));

    // A run, with its library from the bundle and its log where the app keeps
    // recordings.
    let built = files::built(&files::build_dir(), "minimal_universal");
    fs::copy(built, library()).unwrap();
    let scene = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../crates/engine/tests/fixtures/room.json");
    let mut run = Session::start(Settings {
        scene,
        whole: library(),
        ..Settings::default()
    })
    .unwrap();
    let log = run.log_file().unwrap();
    assert_eq!(log.parent(), Some(recordings.as_path()), "{log:?}");
    run.stop();
    for _ in 0..6000 {
        if !run.running() {
            break;
        }
        thread::sleep(Duration::from_millis(10));
        run.poll();
    }
    assert_eq!((run.status, run.error.as_str()), (Some(0), ""));
}
