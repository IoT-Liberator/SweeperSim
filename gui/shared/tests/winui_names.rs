//! The Windows app finds the elements of its window by name, and a name the
//! markup does not have ends the program when it is first looked up. Its source
//! is read here, where no window is needed.
use std::{collections::BTreeSet, fs, path::Path};

/// Capitalised words of the source that name no element: values of XAML and of
/// files, a command, a prefix and the stems of the settings' fields.
const OTHER: [&str; 16] = [
    "Boot",
    "False",
    "Flash",
    "Kernel",
    "LinuxImage",
    "Menu",
    "None",
    "Normal",
    "OpenFile",
    "Pick",
    "Record",
    "Scene",
    "SemiBold",
    "SweeperSim",
    "True",
    "Whole",
];

fn sources(extension: &str) -> String {
    let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../WinUI3/src");
    let files = fs::read_dir(folder).unwrap().map(|entry| entry.unwrap());
    files
        .filter(|file| file.path().extension().is_some_and(|e| e == extension))
        .map(|file| fs::read_to_string(file.path()).unwrap())
        .collect()
}

#[test]
fn every_element_the_windows_app_looks_up_is_in_its_markup() {
    let markup = sources("xaml");
    let named: BTreeSet<&str> = markup
        .split("x:Name=\"")
        .skip(1)
        .filter_map(|rest| rest.split('"').next())
        .collect();
    let code = sources("rs");
    // A string literal of one capitalised word, not all in capitals.
    let word = |text: &&str| {
        text.starts_with(|c: char| c.is_ascii_uppercase())
            && text.chars().all(|c| c.is_ascii_alphanumeric())
            && text.chars().any(|c| c.is_ascii_lowercase())
    };
    let looked_up = code.split('"').filter(word);
    // The consoles' elements, whose names are put together.
    let consoles = ["Linux", "Mcu"].into_iter().flat_map(|console| {
        ["Scroll", "Title", "Count", "Follow"].map(|part| format!("{console}{part}"))
    });
    let missing: BTreeSet<String> = looked_up
        .filter(|name| !OTHER.contains(name))
        .map(str::to_owned)
        .chain(consoles)
        .filter(|name| !named.contains(name.as_str()))
        .collect();
    assert!(missing.is_empty(), "not in the markup: {missing:?}");
}
