// SPDX-License-Identifier: Apache-2.0
use super::*;

fn described(name: &str, change: impl Fn(String) -> String) -> Setup {
    let sdf = std::fs::read_to_string(crate::root().join("robots/s50/robot.sdf"))
        .or_else(|_| {
            std::fs::read_to_string(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../../robots/s50/robot.sdf"
            ))
        })
        .unwrap();
    let file = std::env::temp_dir().join(format!("setup-{}-{name}.sdf", std::process::id()));
    std::fs::write(&file, change(sdf)).unwrap();
    let robot = crate::catalog::robot(file.to_str().unwrap()).unwrap();
    std::fs::remove_file(file).unwrap();
    Setup::new(robot, &Settings::default())
}

fn shown(setup: &Setup) -> Vec<(String, String, Vec<File>)> {
    setup
        .rows()
        .into_iter()
        .map(|r| (r.title, r.options[r.selected].clone(), r.files))
        .collect()
}

#[test]
fn slots_come_from_the_catalog() {
    // Other slot names, and chips the engine does not know: each row is called
    // by its slot and takes libraries only.
    let other = described("other", |sdf| {
        sdf.replace(
            "sim:processor name=\"ap\" chip=\"Allwinner R16\"",
            "sim:processor name=\"brain\" chip=\"XY1\"",
        )
        .replace(
            "sim:processor name=\"mcu\" chip=\"STM32F103\"",
            "sim:processor name=\"wheels\" chip=\"unknown\"",
        )
        .replace("<sim:board>s50_mainboard</sim:board>", "")
    });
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
                "Native navigation library".to_owned(),
                vec![File::NavigationLibrary]
            ),
        ]
    );
    assert!(other.libraries_only().is_some());
}

#[test]
fn each_form_takes_its_files_and_coupled_processors_follow() {
    let mut s50 = described("s50", |sdf| sdf);
    s50.choose(1, 2);
    let rows = shown(&s50);
    assert_eq!(rows[0].0, "MCU · STM32F103 (Cortex-M3)");
    assert_eq!(rows[1].2, [File::LinuxImage]);
    assert!(!s50.offers_map_saving() && s50.warning(File::LinuxImage).is_some());
    s50.choose(1, 1);
    assert_eq!(shown(&s50)[1].2, [File::BootDirectory, File::Kernel]);
    assert!(s50.offers_map_saving() && s50.warning(File::BootDirectory).is_none());
    let mut cfg = Settings::default();
    s50.apply(&mut cfg, |file| PathBuf::from(file.title()));
    assert!(cfg.board() && cfg.linux_library == false && cfg.nav.as_os_str().is_empty());

    let mut tight = described("tight", |sdf| {
        sdf.replace("tightly_coupled=\"false\"", "tightly_coupled=\"true\"")
    });
    tight.choose(1, 1);
    assert_eq!(shown(&tight)[0].2, [File::McuImage]);
    tight.choose(0, 0);
    assert_eq!(shown(&tight)[1].2, [File::NavigationLibrary]);
    // The bench is the emulated MCU alone.
    let bench = tight.rows()[1].options.len() - 1;
    tight.choose(1, bench);
    assert_eq!(shown(&tight)[1].2, []);
    let mut cfg = Settings::default();
    tight.apply(&mut cfg, |file| PathBuf::from(file.title()));
    assert!(cfg.bench());
}
