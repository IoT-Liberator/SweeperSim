// SPDX-License-Identifier: Apache-2.0
use super::*;

/// A copy of the S50's description, changed, in a file of its own.
fn description(name: &str, change: impl Fn(String) -> String) -> String {
    let file = std::env::temp_dir().join(format!("setup-{}-{name}.sdf", std::process::id()));
    std::fs::write(&file, change(ROBOTS[0].sdf.to_owned())).unwrap();
    file.to_str().unwrap().to_owned()
}

fn of(robot: &str) -> Setup {
    Setup::new(&Settings {
        robot: robot.to_owned(),
        ..Settings::default()
    })
    .unwrap()
}

fn built_in() -> Setup {
    of("")
}

fn none(_: File) -> PathBuf {
    PathBuf::new()
}
/// Every field filled.
fn full(file: File) -> PathBuf {
    PathBuf::from(file.title())
}

fn choose(setup: &mut Setup, row: usize, option: usize) {
    setup.change(Change::Processor(row, option), none).unwrap();
}

fn shown(setup: &Setup) -> Vec<(String, String, Vec<File>)> {
    setup
        .rows()
        .into_iter()
        .zip(setup.slots())
        .map(|(r, slot)| (r.title, r.options[r.selected].clone(), setup.files(slot)))
        .collect()
}

fn applied(setup: &Setup) -> Settings {
    let mut cfg = Settings::default();
    setup.apply(&mut cfg, full).unwrap();
    cfg
}

#[test]
fn slots_come_from_the_catalog() {
    // Other slot names, and chips the engine does not know: each row is called
    // by its slot and takes libraries only.
    let other = of(&description("other", |sdf| {
        sdf.replace(
            "sim:processor name=\"ap\" chip=\"Allwinner R16\"",
            "sim:processor name=\"brain\" chip=\"XY1\"",
        )
        .replace(
            "sim:processor name=\"mcu\" chip=\"STM32F103\"",
            "sim:processor name=\"wheels\" chip=\"unknown\"",
        )
        .replace("<sim:board>s50_mainboard</sim:board>", "")
    }));
    assert_eq!(
        shown(&other),
        [
            (
                "Processor wheels".to_owned(),
                "Native library".to_owned(),
                vec![File::McuLibrary]
            ),
            (
                "Processor brain · XY1".to_owned(),
                "Native library".to_owned(),
                vec![File::NavigationLibrary]
            ),
        ]
    );
    assert!(other.libraries_only().is_some());
}

#[test]
fn each_form_takes_its_files_and_coupled_processors_follow() {
    let mut s50 = built_in();
    choose(&mut s50, 1, 2);
    let rows = shown(&s50);
    assert_eq!(rows[0].0, "MCU · STM32F103 (Cortex-M3)");
    assert_eq!(rows[1].2, [File::LinuxImage]);
    assert!(s50.shows(File::LinuxImage) && !s50.shows(File::BootDirectory));
    assert!(!s50.offers_map_saving() && s50.warning(full).is_some() && s50.warning(none).is_none());
    choose(&mut s50, 1, 1);
    assert_eq!(shown(&s50)[1].2, [File::BootDirectory, File::Kernel]);
    assert!(s50.offers_map_saving() && s50.warning(full).is_none());
    let cfg = applied(&s50);
    assert!(s50.is_board() && cfg.board() && !cfg.linux_library && cfg.nav.as_os_str().is_empty());

    let mut tight = of(&description("tight", |sdf| {
        sdf.replace("tightly_coupled=\"false\"", "tightly_coupled=\"true\"")
    }));
    choose(&mut tight, 1, 1);
    assert_eq!(shown(&tight)[0].2, [File::McuImage]);
    choose(&mut tight, 0, 0);
    assert_eq!(shown(&tight)[1].2, [File::NavigationLibrary]);
    // The bench is the emulated MCU alone.
    let bench = tight.rows()[1].options.len() - 1;
    choose(&mut tight, 1, bench);
    assert_eq!(shown(&tight)[1].2, []);
    assert!(!tight.is_board() && applied(&tight).bench());
}

#[test]
fn an_empty_needed_file_is_named_and_starts_nothing() {
    let without = |setup: &Setup, empty: &[File]| {
        setup.apply(&mut Settings::default(), |file| {
            if empty.contains(&file) {
                PathBuf::new()
            } else {
                full(file)
            }
        })
    };
    let says = |setup: &Setup, empty: &[File]| without(setup, empty).unwrap_err();
    let mut s50 = built_in();
    assert_eq!(says(&s50, &File::ALL), "Choose an MCU library.");
    choose(&mut s50, 0, 1);
    choose(&mut s50, 1, 1);
    assert_eq!(
        says(&s50, &[File::BootDirectory]),
        "Choose a Linux boot directory."
    );
    // As on the Mac, the Linux processor of a board first.
    assert_eq!(says(&s50, &File::ALL), "Choose a Linux boot directory.");
    assert_eq!(says(&s50, &[File::McuImage]), "Choose an MCU flash image.");
    without(&s50, &[File::Kernel]).unwrap();
    choose(&mut s50, 1, 2);
    assert_eq!(
        says(&s50, &[File::LinuxImage]),
        "Choose a Linux flash image."
    );
}

#[test]
fn a_saved_preset_loads_as_it_was() {
    let folder = std::env::temp_dir().join(format!("setup-{}-preset", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let library = folder.join("library");
    std::fs::write(&library, b"").unwrap();
    let existing = |file| match file {
        File::BootDirectory => folder.clone(),
        File::Kernel => PathBuf::new(),
        _ => library.clone(),
    };
    let preset = folder.join("board.json");
    let robot = description("preset", |sdf| sdf);
    // The MCU line, the Linux line, and the box for two libraries.
    for (mcu, linux, board) in [(0, 0, true), (0, 1, false), (1, 0, false)] {
        let mut setup = of(&robot);
        choose(&mut setup, 0, mcu);
        choose(&mut setup, 1, linux);
        setup.change(Change::LibraryBoard(board), none).unwrap();
        let mut cfg = Settings {
            scene: library.clone(),
            ..Settings::default()
        };
        setup.apply(&mut cfg, existing).unwrap();
        cfg.save(&preset).unwrap();
        let loaded = Settings::load(&preset).unwrap();
        assert_eq!(
            (
                &loaded.mcu,
                &loaded.nav,
                loaded.linux_library,
                &loaded.robot
            ),
            (&cfg.mcu, &cfg.nav, cfg.linux_library, &robot)
        );
        let again = Setup::new(&loaded).unwrap();
        assert_eq!(shown(&again), shown(&setup));
        assert_eq!(again.library_board(), board);
    }
    // A preset of an earlier version: the images of a board.
    let json = serde_json::json!({"scene": library, "flash": library, "boot": folder,
        "kernel": "", "linux_image": ""});
    std::fs::write(&preset, json.to_string()).unwrap();
    let old = Settings::load(&preset).unwrap();
    assert!(old.board() && old.robot.is_empty() && !old.linux_library);
}

#[test]
fn a_change_of_robot_keeps_the_choices() {
    let mut setup = built_in();
    choose(&mut setup, 0, 1);
    choose(&mut setup, 1, 1);
    let chosen = shown(&setup);
    let copy = description("copy", |sdf| sdf);
    setup.change(Change::RobotFile(&copy), none).unwrap();
    assert_eq!(shown(&setup), chosen);
    // One that takes libraries only, and back.
    setup.change(Change::Robot(1), none).unwrap();
    assert!(!setup.is_board() && setup.libraries_only().is_some());
    setup.change(Change::Robot(0), none).unwrap();
    assert_eq!(shown(&setup), chosen);
}

#[test]
fn a_description_of_the_users_own_is_listed_or_refused() {
    let mut setup = built_in();
    let bad = description("bad", |_| "<sdf/>".to_owned());
    let why = setup.change(Change::RobotFile(&bad), none).unwrap_err();
    assert_eq!(why, crate::catalog::robot(&bad).err().unwrap());
    assert_eq!(setup.robots().0.len(), ROBOTS.len());

    let own = description("own", |sdf| {
        sdf.replace("<sim:board>s50_mainboard</sim:board>", "")
    });
    setup.change(Change::RobotFile(&own), none).unwrap();
    let (lines, chosen) = setup.robots();
    assert_eq!(chosen, ROBOTS.len());
    assert_eq!(
        lines[chosen],
        Path::new(&own).file_name().unwrap().to_str().unwrap()
    );
    // It stays listed, and the session is checked against it.
    setup.change(Change::Robot(0), none).unwrap();
    setup.change(Change::Robot(chosen), none).unwrap();
    let mut cfg = applied(&setup);
    assert_eq!(cfg.robot, own);
    cfg.boot = PathBuf::from("boot");
    assert_eq!(
        Some(cfg.check().unwrap_err().as_str()),
        setup.libraries_only()
    );
}

#[test]
fn libraries_are_suggested_for_a_change_that_wants_others() {
    let folder = std::env::temp_dir().join(format!("setup-{}-examples", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let [fw, any, ap] = [
        "sweepersim_fw_s50",
        "native_firmware_example",
        "sweepersim_node_s50_ap",
    ]
    .map(|name| beside(&folder, name));
    std::fs::write(&fw, b"").unwrap();
    std::fs::write(&any, b"").unwrap();
    let mut setup = built_in();
    setup.examples = (folder.clone(), Some(setup.robot.profile));
    let holds = |mcu: &Path, nav: &Path| {
        let (mcu, nav) = (mcu.to_owned(), nav.to_owned());
        move |file| match file {
            File::McuLibrary => mcu.clone(),
            File::NavigationLibrary => nav.clone(),
            _ => PathBuf::new(),
        }
    };
    let empty = Path::new("");
    let own = Path::new("own");
    // On the board the SIL examples do not fit; without the board's Linux
    // example that field is emptied.
    let suggested = setup.change(Change::LibraryBoard(true), holds(&any, &fw));
    assert_eq!(
        suggested.unwrap(),
        [
            (File::McuLibrary, fw.clone()),
            (File::NavigationLibrary, PathBuf::new())
        ]
    );
    std::fs::write(&ap, b"").unwrap();
    let suggested = setup.change(Change::LibraryBoard(false), holds(own, empty));
    assert_eq!(suggested.unwrap(), [(File::NavigationLibrary, fw.clone())]);
    let suggested = setup.change(Change::LibraryBoard(true), holds(own, &fw));
    assert_eq!(suggested.unwrap(), [(File::NavigationLibrary, ap.clone())]);
    // Nothing changed, so a field the reader emptied stays empty.
    let suggested = setup.change(Change::LibraryBoard(true), none);
    assert_eq!(suggested.unwrap(), []);
    // Another profile: the example that names none.
    setup.change(Change::LibraryBoard(false), none).unwrap();
    setup.examples.1 = Some(setup.robot.profile + 1);
    let other = description("profile", |sdf| sdf);
    let suggested = setup.change(Change::RobotFile(&other), holds(&fw, empty));
    assert_eq!(
        suggested.unwrap(),
        [
            (File::McuLibrary, any.clone()),
            (File::NavigationLibrary, any.clone())
        ]
    );
}
