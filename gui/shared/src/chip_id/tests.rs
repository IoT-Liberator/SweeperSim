// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::preferences::Preferences;
use crate::setup::{File, Setup};

/// The test ID, which is nobody's.
const ID: Id = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15];
const TEXT: &str = "000102030405060708090a0b0c0d0e0f";

struct Folder(PathBuf);

impl Folder {
    fn new(name: &str) -> Self {
        let folder = std::env::temp_dir().join(format!("chip-id-{name}-{}", std::process::id()));
        fs::create_dir_all(folder.join("boot")).unwrap();
        Self(folder)
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

/// The settings screen of an S50 that boots from a flash image in `folder`.
fn form(folder: &Path) -> (Setup, impl Fn(File) -> PathBuf + Clone) {
    let image = folder.join("boot/emmc.img");
    let setup = Setup::new(&Settings {
        robot: "roborock_s50".into(),
        linux_image: image.clone(),
        flash: "mcu.bin".into(),
        ..Settings::default()
    })
    .unwrap();
    let path = move |file| match file {
        File::LinuxImage => image.clone(),
        File::McuImage => "mcu.bin".into(),
        _ => PathBuf::new(),
    };
    (setup, path)
}

#[test]
fn thirty_two_digits_are_taken_with_their_separators() {
    for text in [
        TEXT.to_owned(),
        TEXT.to_uppercase(),
        format!("{TEXT}\n"),
        format!("  {TEXT}\r\n"),
        "00:01:02:03:04:05:06:07:08:09:0a:0b:0c:0d:0e:0f".into(),
        "0x00010203 0x04050607-08090a0b 0X0c0d0e0f".into(),
    ] {
        assert_eq!(parse(&text), Ok(Some(ID)), "{text:?}");
    }
    assert_eq!(parse(" \n"), Ok(None));
}

#[test]
fn a_wrong_id_is_told_without_being_repeated() {
    let short = &TEXT[..30];
    let odd = format!("{short}zz");
    for text in [short, &odd, &TEXT.repeat(2)] {
        let why = parse(text).unwrap_err();
        assert!(!why.contains("0102") && !why.contains("zz"), "{why}");
    }
    assert!(parse(short).unwrap_err().contains("30"));
}

#[test]
fn the_kept_file_is_the_user_s_alone_and_goes_when_emptied() {
    let folder = Folder::new("file");
    let edit = |id| Edit {
        robot: "roborock_s50".into(),
        id,
    };
    let kept = file(&folder.0, "roborock_s50");
    store(&folder.0, &edit(Some([0; 16]))).unwrap();
    store(&folder.0, &edit(Some(ID))).unwrap();
    assert_eq!(fs::read(&kept).unwrap(), ID);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = fs::metadata(&kept).unwrap().permissions().mode();
        assert_eq!(mode & 0o777, 0o600);
    }
    assert_eq!(
        fs::read_dir(&folder.0).unwrap().count(),
        2,
        "boot and the file"
    );
    store(&folder.0, &edit(None)).unwrap();
    store(&folder.0, &edit(None)).unwrap();
    assert!(!kept.exists());
}

#[test]
fn the_field_says_where_the_run_s_id_comes_from() {
    let folder = Folder::new("states");
    let (mut setup, path) = form(&folder.0);
    let ask = |setup: &Setup| setup.chip_id_ask(&folder.0, path.clone()).unwrap();
    let note = |setup: &Setup| setup.chip_id(path.clone()).unwrap().note;
    // Nothing is said before the disk was read.
    assert_eq!(note(&setup), "");
    setup.chip_id_looked(ask(&setup).look());
    assert_eq!(note(&setup), s::settings_chip_id_missing());
    fs::write(folder.0.join("boot/sid16.bin"), ID).unwrap();
    setup.chip_id_looked(ask(&setup).look());
    assert_eq!(note(&setup), s::settings_chip_id_beside());
    setup.set_chip_id(&format!("{TEXT}\n"));
    assert_eq!(note(&setup), s::settings_chip_id_given());
    setup.set_chip_id("12");
    let row = setup.chip_id(path.clone()).unwrap();
    assert!(row.wrong);
    let mut cfg = Settings::default();
    assert_eq!(setup.apply(&mut cfg, path.clone()), Err(row.note));
}

/// What a file portal hands a sandboxed app: the image and nothing beside it.
#[test]
fn an_image_alone_in_its_folder_has_no_id_until_one_is_pasted() {
    let folder = Folder::new("portal");
    fs::write(folder.0.join("boot/emmc.img"), "made up").unwrap();
    let (mut setup, path) = form(&folder.0);
    let looked = |setup: &mut Setup| {
        let ask = setup.chip_id_ask(&folder.0, path.clone()).unwrap();
        setup.chip_id_looked(ask.look());
        setup.chip_id(path.clone()).unwrap().note
    };
    assert_eq!(looked(&mut setup), s::settings_chip_id_missing());
    // One that is there and cannot be read is missing too. Not for root.
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let beside = folder.0.join("boot/sid16.bin");
        fs::write(&beside, ID).unwrap();
        fs::set_permissions(&beside, fs::Permissions::from_mode(0)).unwrap();
        if fs::File::open(&beside).is_err() {
            assert_eq!(looked(&mut setup), s::settings_chip_id_missing());
        }
        fs::remove_file(beside).unwrap();
    }
    setup.set_chip_id(TEXT);
    assert_eq!(looked(&mut setup), s::settings_chip_id_given());
}

#[test]
fn a_session_started_right_after_pasting_is_given_the_file() {
    let folder = Folder::new("run");
    // A file beside the image does not win over the ID given.
    fs::write(folder.0.join("boot/sid16.bin"), [0xff; 16]).unwrap();
    let robot = crate::catalog::robot("roborock_s50").unwrap();
    let (mut setup, path) = form(&folder.0);
    let start = |setup: &Setup| {
        let mut cfg = Settings {
            chip_id_folder: Some(folder.0.clone()),
            ..Settings::default()
        };
        setup.apply(&mut cfg, path.clone()).unwrap();
        for_run(&cfg, &robot).unwrap()
    };
    assert_eq!(start(&setup), None, "the engine looks beside the image");
    // No look at the disk in between.
    setup.set_chip_id(&format!("{TEXT}\r\n"));
    let given = start(&setup).unwrap();
    assert_eq!(fs::read(&given).unwrap(), ID);
    // A form that was not touched keeps it, one that was emptied removes it.
    let (mut again, _) = form(&folder.0);
    assert_eq!(start(&again), Some(given.clone()));
    again.chip_id_looked(again.chip_id_ask(&folder.0, path.clone()).unwrap().look());
    assert_eq!(again.chip_id(path.clone()).unwrap().text, TEXT);
    again.set_chip_id("");
    assert_eq!(start(&again), None);
    assert!(!given.exists());
}

/// Every file under `folder`, but the app's ID file.
fn written(folder: &Path) -> Vec<(PathBuf, Vec<u8>)> {
    let mut all = Vec::new();
    for entry in fs::read_dir(folder).unwrap() {
        let path = entry.unwrap().path();
        if path.is_dir() {
            all.extend(written(&path));
        } else if path != file(folder, "roborock_s50") {
            all.push((path.clone(), fs::read(&path).unwrap()));
        }
    }
    all
}

fn holds_the_id(bytes: &[u8]) -> bool {
    let text = String::from_utf8_lossy(bytes).to_lowercase();
    text.contains(TEXT)
        || text.contains("00:01:02:03")
        || text.contains("0, 1, 2, 3, 4, 5, 6, 7")
        || text.contains("0,1,2,3,4,5,6,7")
        || bytes.windows(16).any(|window| window == ID)
}

#[test]
fn no_preference_saved_path_or_recording_holds_the_id() {
    let folder = Folder::new("traces");
    let (mut setup, path) = form(&folder.0);
    setup.set_chip_id(TEXT);
    let mut cfg = Settings::default();
    setup.apply(&mut cfg, path).unwrap();
    // The preferences and the last board.
    let mut kept = Preferences::default();
    kept.chosen.remember(&cfg);
    kept.save(&Preferences::file_in(&folder.0)).unwrap();
    for made in ["boot/emmc.img", "mcu.bin", "scene.json"] {
        fs::write(folder.0.join(made), "made up").unwrap();
    }
    let board = Settings {
        scene: folder.0.join("scene.json"),
        flash: folder.0.join("mcu.bin"),
        ..cfg.clone()
    };
    board.save(&Settings::board_file(&folder.0)).unwrap();
    // A recorded run that was handed the change: its telemetry and events.
    let run = Settings {
        chip_id_folder: Some(folder.0.clone()),
        chip_id: cfg.chip_id.clone(),
        record: folder.0.join("run.tlm"),
        scene: Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../crates/engine/tests/fixtures/room.json"),
        ..Settings::example()
    };
    let session = crate::Session::start(run).unwrap();
    drop(session);
    assert!(file(&folder.0, "roborock_s50").is_file());
    let written = written(&folder.0);
    assert!(written.len() >= 6, "{:?}", written.len());
    for (path, bytes) in written {
        assert!(!holds_the_id(&bytes), "{}", path.display());
    }
}
