// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::beside;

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
        .replace(
            "sim:circuit processor=\"mcu\"",
            "sim:circuit processor=\"wheels\"",
        )
        .replace(
            "sim:circuit processor=\"ap\"",
            "sim:circuit processor=\"brain\"",
        )
        .replace(">mcu:", ">wheels:")
        .replace("<sim:board>s50_mainboard</sim:board>", "")
    }));
    // One library for the whole robot, where the reader wants it. Whether it is
    // on at first depends on the examples built beside the engine.
    assert!(other.offers_whole_robot());
    let mut other = other;
    other.change(Change::WholeRobot(true), none).unwrap();
    assert_eq!(shown(&other)[0].2, [File::RobotLibrary]);
    assert!(shown(&other)[1].2.is_empty());
    other.change(Change::WholeRobot(false), none).unwrap();
    assert_eq!(
        shown(&other),
        [
            (
                "Processor wheels".to_owned(),
                "Firmware library".to_owned(),
                vec![File::McuLibrary]
            ),
            (
                "Processor brain · XY1".to_owned(),
                "Firmware library".to_owned(),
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
    tight.change(Change::WholeRobot(true), none).unwrap();
    choose(&mut tight, 1, 1);
    assert_eq!(shown(&tight)[0].2, [File::McuImage]);
    choose(&mut tight, 0, 0);
    assert_eq!(shown(&tight)[0].2, [File::RobotLibrary]);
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
    s50.change(Change::WholeRobot(true), none).unwrap();
    assert_eq!(says(&s50, &File::ALL), "Choose the robot library.");
    s50.change(Change::WholeRobot(false), none).unwrap();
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
        setup.change(Change::WholeRobot(false), none).unwrap();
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
    // One library for the whole robot.
    let mut setup = of(&robot);
    setup.change(Change::WholeRobot(true), none).unwrap();
    let mut cfg = Settings {
        scene: library.clone(),
        ..Settings::default()
    };
    choose(&mut setup, 0, 0);
    choose(&mut setup, 1, 0);
    setup.apply(&mut cfg, existing).unwrap();
    cfg.check().unwrap();
    assert_eq!((&cfg.whole, &cfg.mcu), (&library, &PathBuf::new()));
    assert!(Setup::new(&cfg).unwrap().is_whole());
    // A preset of an earlier version: the images of a board.
    let json = serde_json::json!({"scene": library, "flash": library, "boot": folder,
        "kernel": "", "linux_image": ""});
    std::fs::write(&preset, json.to_string()).unwrap();
    let old = Settings::load(&preset).unwrap();
    assert!(old.board() && old.robot.is_empty() && !old.linux_library);
}

#[test]
fn each_robot_keeps_its_own_sources_and_files() {
    // The Linux image's and boot directory's fields, and nothing else.
    let holds = |image: &'static str, boot: &'static str| {
        move |file| match file {
            File::LinuxImage => PathBuf::from(image),
            File::BootDirectory => PathBuf::from(boot),
            _ => PathBuf::new(),
        }
    };
    let field = |file, text: &str| (file, PathBuf::from(text));
    let copy = description("copy", |sdf| sdf);
    let first_start = shown(&of(&copy));
    let mut setup = built_in();
    choose(&mut setup, 0, 1);
    choose(&mut setup, 1, 2);
    let mine = shown(&setup);

    // A robot with no choice of its own is as on a first start.
    let fields = setup
        .change(Change::RobotFile(&copy), holds("s50.img", ""))
        .unwrap();
    assert!(fields.contains(&field(File::LinuxImage, "")), "{fields:?}");
    assert_eq!(shown(&setup), first_start);
    choose(&mut setup, 1, 1);
    let theirs = shown(&setup);

    let fields = setup.change(Change::Robot(0), holds("", "boot")).unwrap();
    assert_eq!(shown(&setup), mine);
    assert!(fields.contains(&field(File::LinuxImage, "s50.img")));
    assert!(fields.contains(&field(File::BootDirectory, "")));

    // Also once the settings were applied and are opened again.
    let mut cfg = Settings::default();
    setup
        .apply(&mut cfg, |file| match file {
            File::BootDirectory => PathBuf::new(),
            _ => full(file),
        })
        .unwrap();
    let mut again = Setup::new(&cfg).unwrap();
    let fields = again.change(Change::RobotFile(&copy), full).unwrap();
    assert_eq!(shown(&again), theirs);
    assert!(fields.contains(&field(File::BootDirectory, "boot")));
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
    let [any, pair] = ["minimal_universal", "sweep_s50"].map(|name| beside(&folder, name));
    for file in [&any, &pair] {
        std::fs::write(file, b"").unwrap();
    }
    let offers = |slots: &[(&str, &PathBuf)]| {
        slots
            .iter()
            .map(|(slot, file)| (slot.to_string(), (*file).clone()))
            .collect()
    };
    let mut setup = built_in();
    setup.examples = folder.clone();
    // A robot that one library is made for: it goes to both processors.
    setup.robot.offered = offers(&[("ap", &pair), ("mcu", &pair)]);
    assert!(!setup.is_whole());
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
    // On the board there is no example: a register library is the reader's.
    let suggested = setup.change(Change::LibraryBoard(true), holds(&pair, own));
    assert_eq!(suggested.unwrap(), [(File::McuLibrary, PathBuf::new())]);
    // Without the board, what is offered; the reader's own library stays.
    let suggested = setup.change(Change::LibraryBoard(false), holds(empty, own));
    assert_eq!(suggested.unwrap(), [(File::McuLibrary, pair.clone())]);
    // Nothing changed, so a field the reader emptied stays empty.
    let suggested = setup.change(Change::LibraryBoard(false), none);
    assert_eq!(suggested.unwrap(), []);
    // A robot that no library is made for takes the whole-robot example.
    setup.change(Change::LibraryBoard(false), none).unwrap();
    setup.robot.offered = offers(&[("all", &any)]);
    assert!(setup.is_whole() && !setup.offers_library_board());
    let suggested = setup.change(Change::WholeRobot(false), none);
    assert_eq!(suggested.unwrap(), []);
    let suggested = setup.change(Change::WholeRobot(true), none);
    assert_eq!(suggested.unwrap(), [(File::RobotLibrary, any.clone())]);
}

#[test]
fn another_robot_starts_with_the_library_made_for_it() {
    // As the screen of a session that had the two example libraries.
    let example = |file: File| crate::libraries().join(file.title());
    let mut setup = built_in();
    setup.whole = Some(false);
    setup.change(Change::Robot(1), example).unwrap();
    assert_eq!(setup.whole, None);
    // The reader's own libraries keep the choice.
    setup.whole = Some(false);
    setup.change(Change::Robot(0), full).unwrap();
    assert_eq!(setup.whole, Some(false));
}

#[test]
fn a_one_processor_robot_takes_a_library_or_its_image_and_no_mcu_file() {
    let mut k10 = of("switchbot_k10_plus");
    let rows = k10.rows();
    assert_eq!(rows.len(), 1);
    assert!(!rows[0].motion);
    assert!(!k10.shows(File::McuImage) && !k10.shows(File::McuLibrary));
    // Where the computer cannot run its processor there is no image to choose,
    // and the screen says why.
    let Some(form) = k10.forms(LINUX).first().cloned() else {
        assert_eq!(rows[0].options.len(), 1);
        assert!(k10.libraries_only().is_some());
        return;
    };
    assert_eq!(rows[0].options.len(), 2);
    choose(&mut k10, 0, 1);
    assert_eq!(shown(&k10)[0].2, [File::LinuxImage]);
    assert!(rows[0].title.contains("RK3308"), "{}", rows[0].title);
    let empty = k10.apply(&mut Settings::default(), none);
    assert_eq!(empty.unwrap_err(), "Choose a Linux flash image.");
    assert_eq!(k10.warning(full).map(str::to_owned), form.warning);
    let cfg = applied(&k10);
    assert!(cfg.board() && !cfg.linux_library && cfg.flash.as_os_str().is_empty());
}

#[test]
fn a_form_with_a_file_the_app_does_not_know_is_not_offered() {
    let mut s50 = built_in();
    let before = s50.rows()[1].options.len();
    let linux = s50
        .robot
        .processors
        .iter_mut()
        .find(|p| p.role == "navigation")
        .unwrap();
    let mut unknown = linux.images[0].clone();
    unknown.files = vec!["a_new_kind".into()];
    linux.images.insert(0, unknown);
    assert_eq!(s50.rows()[1].options.len(), before);
}

#[test]
fn a_linux_image_stays_with_its_robot() {
    let line = |name| ROBOTS.iter().position(|r| r.name == name).unwrap();
    let (s50, k10) = (line("roborock_s50"), line("switchbot_k10_plus"));
    // The image's field holds `text`, the others nothing.
    let holds = |text: &'static str| {
        move |file| match file {
            File::LinuxImage => PathBuf::from(text),
            _ => PathBuf::new(),
        }
    };
    let image = |text: &str| (File::LinuxImage, PathBuf::from(text));
    let mut setup = built_in();
    let to_k10 = setup.change(Change::Robot(k10), holds("s50.img")).unwrap();
    assert!(to_k10.contains(&image("")));
    let back = setup.change(Change::Robot(s50), holds("k10.img")).unwrap();
    assert!(back.contains(&image("s50.img")));
    // The settings keep it for the next time the screen is opened.
    let mut cfg = Settings::default();
    let _ = setup.apply(&mut cfg, holds("s50.img"));
    let mut again = Setup::new(&cfg).unwrap();
    let to_k10 = again.change(Change::Robot(k10), holds("s50.img")).unwrap();
    assert!(to_k10.contains(&image("k10.img")));
}

#[test]
fn libraries_for_each_processor_come_back_with_their_robot() {
    let example = |file: File| crate::libraries().join(file.title());
    let own = |file: File| match file {
        File::McuLibrary | File::NavigationLibrary => PathBuf::from(file.title()),
        _ => PathBuf::new(),
    };
    let mut setup = built_in();
    setup.change(Change::WholeRobot(false), none).unwrap();
    setup.change(Change::Robot(1), own).unwrap();
    // The other robot shows its examples; leaving it gives the two back.
    let back = setup.change(Change::Robot(0), example).unwrap();
    assert!(back.contains(&(File::McuLibrary, own(File::McuLibrary))));
    assert_eq!(setup.whole, Some(false));
    // Also when the settings were applied and read again in between.
    setup.change(Change::Robot(1), own).unwrap();
    let mut cfg = Settings::default();
    let _ = setup.apply(&mut cfg, example);
    let mut again = Setup::new(&cfg).unwrap();
    again.change(Change::Robot(0), example).unwrap();
    assert_eq!(again.whole, Some(false));
}

#[test]
fn a_file_field_says_what_stands_in_it_and_how_to_go_back() {
    // Named here: a build tree may not hold the example yet.
    let mut setup = built_in();
    let bundled = PathBuf::from("examples/library");
    setup.robot.offered.insert("all".into(), bundled.clone());
    let name = bundled.file_name().unwrap().to_string_lossy().into_owned();
    let at = setup.field(File::RobotLibrary, &bundled);
    assert_eq!(at.note, Some(s::settings_bundled_example(&name)));
    assert_eq!(at.back, None);
    for current in [Path::new(""), Path::new("own.so")] {
        let back = setup.field(File::RobotLibrary, current).back;
        assert_eq!(back, Some((s::btn_use_bundled(), bundled.clone())));
    }
    let kernel = setup.field(File::Kernel, Path::new("Image"));
    assert_eq!(kernel.back, Some((s::btn_use_default(), PathBuf::new())));
    let empty = setup.field(File::Kernel, Path::new(""));
    assert_eq!(
        (empty.note, empty.back),
        (Some(s::settings_kernel_default()), None)
    );
    let flash = setup.field(File::McuImage, Path::new("flash.bin"));
    assert_eq!(flash.back, Some((s::btn_clear(), PathBuf::new())));
    let none = setup.field(File::McuImage, Path::new(""));
    assert_eq!(
        (none.note, none.back),
        (Some(s::settings_none_selected()), None)
    );
}

#[test]
fn the_choices_say_what_a_run_has_before_any_file_is_chosen() {
    let mut setup = built_in();
    assert!(setup.motion_is_library() && !setup.emulates_linux() && !setup.is_bench());
    // Two libraries: a whole-robot run, without the motor controller's pins.
    assert!(!setup.parts().logic_analyzer && setup.parts().motor_controller);
    assert_eq!(setup.row_files().len(), setup.rows().len());

    // The last line of the second picker is the bench.
    let bench = setup.rows()[1].options.len() - 1;
    choose(&mut setup, 1, bench);
    assert!(setup.is_bench() && !setup.motion_is_library());
    assert!(setup.parts().logic_analyzer && !setup.parts().robot_map);
    assert_eq!(setup.row_files(), [vec![File::McuImage], vec![]]);

    // Its own Linux, from the first form of its image.
    choose(&mut setup, 1, 1);
    assert!(setup.emulates_linux() && setup.parts().console_input);
    assert_eq!(setup.row_files()[1], [File::BootDirectory, File::Kernel]);
}

#[test]
fn the_cpu_engine_is_chosen_by_what_the_catalog_says_of_the_processor() {
    // No choice for a processor that cannot be run either way, nor before an
    // image is chosen to run on one that can.
    assert!(built_in().cpu().is_none());
    let mut k10 = of("switchbot_k10_plus");
    if k10.cpu().is_none() {
        k10.change(Change::Processor(0, 1), none).unwrap();
    }
    let row = k10.cpu().expect("the K10+ runs its own image either way");
    // Its processor's line says where it starts from, not how it is run.
    let line = &k10.rows()[0];
    assert_eq!(line.options[line.selected], s::settings_flash_image());
    let can = row.refused.is_none();
    let emulated = row.options.len() - 1;
    k10.set_cpu(emulated);
    assert_eq!(k10.cpu().unwrap().selected, emulated);
    assert_eq!(applied(&k10).cpu, CpuEngine::Emulated);
    // It stays with its robot, and no other robot takes it.
    let s50 = ROBOTS.iter().position(|r| r.name == "roborock_s50");
    let k10_line = ROBOTS.iter().position(|r| r.name == "switchbot_k10_plus");
    k10.change(Change::Robot(s50.unwrap()), none).unwrap();
    assert_eq!(applied(&k10).cpu, CpuEngine::Automatic);
    k10.change(Change::Robot(k10_line.unwrap()), none).unwrap();
    assert_eq!(applied(&k10).cpu, CpuEngine::Emulated);
    // A saved "Virtualised" is not asked for where nothing virtualises.
    let saved = Settings {
        cpu: CpuEngine::Virtualised,
        linux_image: "image".into(),
        robot: "switchbot_k10_plus".into(),
        ..Settings::default()
    };
    let wanted = CpuEngine::Virtualised.within(can);
    assert_eq!(applied(&Setup::new(&saved).unwrap()).cpu, wanted);
}
