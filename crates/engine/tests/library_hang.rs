// SPDX-License-Identifier: Apache-2.0
//! A firmware library that does not finish loading: no run starts in the process
//! after it, and the process still ends. What hangs holds the system's loader, so
//! it runs in a process of its own, which this one ends if it does not.
#[cfg(unix)]
#[path = "common/answering.rs"]
mod answering_image;
#[path = "common/files.rs"]
mod files;

use files::Scratch;
use std::path::Path;
use sweepersim_engine::host::*;
use sweepersim_engine::session::*;

fn config(slot: &str, image: SlotImage) -> SessionConfig {
    let scene = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/room.json");
    let slots = [(SlotId(slot.into()), image)].into();
    let mut config = AppSession::config("roborock_s50", scene, slots).unwrap();
    config.pace = Pace::Maximum;
    config
}

fn refusal_of(slot: &str, image: SlotImage) -> Option<String> {
    AppSession::open(config(slot, image), HostSettings::default(), None)
        .err()
        .map(|e| e.to_string())
}

/// Told by the test instead of a hang, which not every system can be given.
#[test]
fn after_a_stuck_library_every_start_is_refused_with_the_same_sentence() {
    let temp = Scratch::new();
    let image = temp.0.join("mcu.bin");
    std::fs::write(&image, [0; 8]).unwrap();
    let raw = SlotImage::Custom {
        artifacts: ImageArtifacts::Raw(image.clone()),
    };
    let earlier =
        AppSession::open(config("mcu", raw.clone()), HostSettings::default(), None).unwrap();

    let why = declare_stuck_library(Path::new("stuck.so"));
    assert!(
        why.starts_with("stuck.so is still loading")
            && why.ends_with("until SweeperSim is restarted."),
        "{why}"
    );
    assert_eq!(declare_stuck_library(Path::new("another.so")), why);
    assert_eq!(earlier.start().unwrap_err().to_string(), why);
    assert_eq!(refusal_of("mcu", raw).as_deref(), Some(why));
    let library = SlotImage::FirmwareLibrary { path: image };
    assert_eq!(refusal_of("all", library).as_deref(), Some(why));
}

#[cfg(unix)]
mod hung {
    use super::*;
    use crate::answering_image::answering;
    use crate::files::compile_c_library;
    use std::{
        fs::File,
        path::PathBuf,
        process::Command,
        thread,
        time::{Duration, Instant},
    };

    /// The directory the child process works in.
    const DIRECTORY: &str = "SWEEPERSIM_HUNG_DIRECTORY";
    /// How the child ends, which it does without exit handlers.
    const LEFT: i32 = 42;

    fn library(directory: &Path) -> PathBuf {
        directory.join(if cfg!(target_os = "macos") {
            "hangs.dylib"
        } else {
            "hangs.so"
        })
    }

    /// Run the ignored test `child` on a library of `source`, in a process
    /// which is ended if it does not end itself.
    fn in_its_own_process(child: &str, source: &str) -> Scratch {
        let temp = Scratch::new();
        let file = temp.0.join("hangs.c");
        std::fs::write(&file, source).unwrap();
        compile_c_library(&file, &library(&temp.0));
        std::fs::write(temp.0.join("mcu.bin"), answering()).unwrap();
        let mut process = Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                &format!("hung::{child}"),
                "--ignored",
                "--nocapture",
            ])
            .env(DIRECTORY, &temp.0)
            .spawn()
            .unwrap();
        let begun = Instant::now();
        let status = loop {
            if let Some(status) = process.try_wait().unwrap() {
                break status;
            }
            if begun.elapsed() > Duration::from_secs(120) {
                let _ = process.kill();
                let _ = process.wait();
                panic!("the process with the library did not end");
            }
            thread::sleep(Duration::from_millis(50));
        };
        assert_eq!(status.code(), Some(LEFT), "{status}");
        temp
    }

    /// Do `work` in the child and leave, however it went: an exit would wait for
    /// the loader.
    fn child(work: impl FnOnce(&Path)) {
        let Some(directory) = std::env::var_os(DIRECTORY).map(PathBuf::from) else {
            return;
        };
        set_library_load_limit(Duration::from_millis(500));
        let went = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| work(&directory)));
        leave_if_library_stuck(if went.is_ok() { LEFT } else { 1 });
        std::process::exit(1);
    }

    #[test]
    fn a_library_that_hangs_while_it_loads_is_named_and_the_process_still_ends() {
        let source = "#include <unistd.h>\n__attribute__((constructor)) static void hang(void) { for (;;) pause(); }\n";
        in_its_own_process("hangs_for_ever", source);
    }

    #[test]
    #[ignore = "the child process of a test"]
    fn hangs_for_ever() {
        child(|directory| {
            let hangs = library(directory);
            let raw = SlotImage::Custom {
                artifacts: ImageArtifacts::Raw(directory.join("mcu.bin")),
            };
            let slot = SlotImage::FirmwareLibrary {
                path: hangs.clone(),
            };
            let file = |name: &str| File::create(directory.join(name)).unwrap();
            let record = Recording {
                file: file("run.tlm"),
                power: false,
            };
            let hung = AppSession::open(
                config("all", slot.clone()),
                HostSettings::default(),
                Some(record),
            )
            .unwrap();
            hung.record_events(Box::new(file("run.jsonl"))).unwrap();
            let why = hung.start().unwrap_err();
            assert!(
                why.to_string().contains(&*hangs.to_string_lossy())
                    && why.to_string().contains("still loading"),
                "{why}"
            );
            assert_eq!(
                hung.stop().map(|ended| ended.state),
                Ok(SessionState::Failed)
            );
            assert_eq!(refusal_of("mcu", raw).as_deref(), Some(&*why.to_string()));
            assert_eq!(refusal_of("all", slot).as_deref(), Some(&*why.to_string()));
        });
    }

    #[test]
    fn a_library_that_loads_after_the_limit_changes_nothing_and_stays_loaded() {
        let source = r#"#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
static void mark(const char *name) {
    char path[4096];
    snprintf(path, sizeof path, "%s/%s", getenv("SWEEPERSIM_HUNG_DIRECTORY"), name);
    fclose(fopen(path, "w"));
}
__attribute__((constructor)) static void slow(void) { sleep(3); mark("loaded"); }
__attribute__((destructor)) static void gone(void) { mark("unloaded"); }
"#;
        let temp = in_its_own_process("loads_late", source);
        assert!(temp.0.join("loaded").exists(), "the library never returned");
        assert!(
            !temp.0.join("unloaded").exists(),
            "the library was unloaded"
        );
    }

    #[test]
    #[ignore = "the child process of a test"]
    fn loads_late() {
        child(|directory| {
            let slot = SlotImage::FirmwareLibrary {
                path: library(directory),
            };
            let session =
                AppSession::open(config("all", slot.clone()), HostSettings::default(), None)
                    .unwrap();
            let why = session.start().unwrap_err();
            let loaded = directory.join("loaded");
            for _ in 0..600 {
                if loaded.exists() {
                    break;
                }
                thread::sleep(Duration::from_millis(50));
            }
            // For what follows the constructor on the loader's thread.
            thread::sleep(Duration::from_secs(1));
            assert_eq!(refusal_of("all", slot).as_deref(), Some(&*why.to_string()));
        });
    }
}
