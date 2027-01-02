// SPDX-License-Identifier: Apache-2.0
//! The keyboard shortcuts of the three apps, read from `data/shortcuts.json`:
//! each command, its key and the modifiers held with it on each platform.
use crate::strings as s;
use serde::Deserialize;
use std::sync::OnceLock;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Command {
    RunPause,
    Step,
    Stop,
    Reset,
    Simulation,
    McuFocus,
    Model,
    Physics,
    OpenScene,
    SessionSettings,
    RobotColumn,
    Inspector,
    AnalyzerWindow,
    KeyA,
    KeyB,
    KeyC,
    ZoomIn,
    ZoomOut,
    ZoomFit,
    MainMenu,
    Shortcuts,
    Quit,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Modifier {
    Control,
    Shift,
    Alt,
    Option,
    Command,
}

/// One line of the data: `key` is the one shown, `also` are others that do the
/// same. A platform without modifiers listed has no key for the command.
#[derive(Deserialize)]
struct Shortcut {
    command: Command,
    key: String,
    #[serde(default)]
    also: Vec<String>,
    linux: Option<Vec<Modifier>>,
    windows: Option<Vec<Modifier>>,
}

impl Shortcut {
    /// The modifiers on the platform this is built for, Linux's elsewhere.
    fn held(&self) -> Option<&[Modifier]> {
        if cfg!(windows) {
            self.windows.as_deref()
        } else {
            self.linux.as_deref()
        }
    }
}

#[derive(Deserialize)]
struct Data {
    commands: Vec<Shortcut>,
}

fn data() -> &'static [Shortcut] {
    static DATA: OnceLock<Data> = OnceLock::new();
    let read = || serde_json::from_str(include_str!("../data/shortcuts.json"));
    &DATA
        .get_or_init(|| read().expect("data/shortcuts.json"))
        .commands
}

impl Command {
    fn entry(self) -> Option<(&'static Shortcut, &'static [Modifier])> {
        let entry = data().iter().find(|entry| entry.command == self)?;
        Some((entry, entry.held()?))
    }

    /// The key without its modifiers, by the data's name for it.
    pub fn key(self) -> &'static str {
        self.entry().map_or("", |(entry, _)| &entry.key)
    }

    pub fn modifiers(self) -> &'static [Modifier] {
        self.entry().map_or(&[], |(_, held)| held)
    }

    /// Every key that gives the command, as GTK writes an accelerator; the
    /// first is the one shown.
    pub fn accelerators(self) -> Vec<String> {
        let Some((entry, held)) = self.entry() else {
            return Vec::new();
        };
        let held: String = held.iter().map(|m| format!("<{m:?}>")).collect();
        let keys = std::iter::once(&entry.key).chain(&entry.also);
        keys.map(|key| format!("{held}{}", gtk_name(key))).collect()
    }

    /// What a tooltip or the list of shortcuts shows, such as `Ctrl+Shift+I`.
    pub fn label(self) -> String {
        let held = self.modifiers().iter().map(|m| match m {
            Modifier::Control => "Ctrl".to_owned(),
            other => format!("{other:?}"),
        });
        held.chain([printed(self.key())])
            .collect::<Vec<_>>()
            .join("+")
    }

    /// The command a key press gives, by the data's name for the key. A plus is
    /// typed with Shift on some keyboards, which therefore does not count there.
    pub fn of_press(key: &str, control: bool, shift: bool, alt: bool) -> Option<Command> {
        data().iter().find_map(|entry| {
            let held = entry.held()?;
            let has = |m| held.contains(&m);
            let ours = entry.key == key || entry.also.iter().any(|other| other == key);
            let shift_fits = shift == has(Modifier::Shift) || entry.key == "plus";
            (ours && control == has(Modifier::Control) && alt == has(Modifier::Alt) && shift_fits)
                .then_some(entry.command)
        })
    }
}

/// GDK's name of a key.
fn gtk_name(key: &str) -> &str {
    match key {
        "right" => "Right",
        "numpad_plus" => "KP_Add",
        "numpad_minus" => "KP_Subtract",
        "numpad_0" => "KP_0",
        "f10" => "F10",
        other => other,
    }
}

/// A key as it is printed on it.
fn printed(key: &str) -> String {
    match key {
        "space" => s::shortcut_space(),
        "right" => s::shortcut_right(),
        "period" => ".".into(),
        "comma" => ",".into(),
        "question" => "?".into(),
        "plus" => "+".into(),
        "minus" => "-".into(),
        other => other.to_uppercase(),
    }
}

/// The shortcuts the app lists, each with its keys and what it does, in the
/// order of the menu.
pub fn listed() -> Vec<(String, String)> {
    use Command::*;
    let all: [(&[Command], String); 15] = [
        (&[RunPause], s::cmd_run_or_pause()),
        (&[Step], s::cmd_step()),
        (&[Reset], s::cmd_reset()),
        (&[Stop], s::cmd_stop()),
        (
            &[Simulation, McuFocus, Model, Physics],
            s::shortcut_switch_view(),
        ),
        (&[ZoomIn, ZoomOut, ZoomFit], s::shortcut_zoom()),
        (&[RobotColumn], s::shortcut_robot_sidebar()),
        (&[Inspector], s::inspector_short()),
        (&[AnalyzerWindow], s::panel_analyzer()),
        (&[KeyA, KeyB, KeyC], s::shortcut_physical_keys()),
        (&[OpenScene], s::open_panel_title()),
        (&[SessionSettings], s::settings_title()),
        (&[MainMenu], s::menu_main()),
        (&[Shortcuts], s::menu_shortcuts()),
        (&[Quit], s::menu_quit()),
    ];
    all.into_iter()
        .filter(|(commands, _)| commands[0].entry().is_some())
        .map(|(commands, what)| (run(commands), what))
        .collect()
}

/// `Ctrl+1 / 2 / 3`: the modifier once for a run of keys.
fn run(commands: &[Command]) -> String {
    let rest = commands[1..].iter().map(|c| printed(c.key()));
    std::iter::once(commands[0].label())
        .chain(rest)
        .collect::<Vec<_>>()
        .join(" / ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn no_key_is_used_twice_on_a_platform() {
        let raw: serde_json::Value =
            serde_json::from_str(include_str!("../data/shortcuts.json")).unwrap();
        for platform in ["mac", "linux", "windows"] {
            let mut used = HashSet::new();
            for entry in raw["commands"].as_array().unwrap() {
                let Some(held) = entry[platform].as_array() else {
                    continue;
                };
                let mut held: Vec<&str> = held.iter().map(|m| m.as_str().unwrap()).collect();
                held.sort_unstable();
                let also = entry["also"].as_array().into_iter().flatten();
                for key in std::iter::once(&entry["key"]).chain(also) {
                    let press = (held.clone(), key.as_str().unwrap().to_owned());
                    assert!(used.insert(press), "{platform}: {entry}");
                }
            }
        }
    }

    /// The sources of an app that may name a command.
    fn sources(folder: &str, extension: &str) -> String {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("..")
            .join(folder);
        let mut text = String::new();
        let mut folders = vec![root];
        while let Some(folder) = folders.pop() {
            for entry in std::fs::read_dir(folder).unwrap() {
                let path = entry.unwrap().path();
                if path.is_dir() {
                    folders.push(path);
                } else if path.extension().is_some_and(|e| e == extension) {
                    text += &std::fs::read_to_string(path).unwrap();
                }
            }
        }
        text
    }

    #[test]
    fn every_command_of_the_data_is_wired_in_its_apps() {
        let raw: serde_json::Value =
            serde_json::from_str(include_str!("../data/shortcuts.json")).unwrap();
        let gtk = sources("GTK4/src", "rs");
        // The table that fills the markup does not press anything.
        let windows = include_str!("../../WinUI3/src/input.rs");
        let markup = include_str!("../../WinUI3/src/shell.xaml");
        let swift = sources("SwiftUI/app", "swift")
            + &sources("SwiftUI/screens", "swift")
            + &sources("SwiftUI/panels", "swift")
            + &sources("SwiftUI/session", "swift");
        for entry in raw["commands"].as_array().unwrap() {
            let name = entry["command"].as_str().unwrap();
            let camel: String = name
                .split('_')
                .map(|word| word[..1].to_uppercase() + &word[1..])
                .collect();
            let lower = camel[..1].to_lowercase() + &camel[1..];
            if !entry["linux"].is_null() {
                // The robot's keys get theirs from the key of the panel.
                let named = if name.starts_with("key_") {
                    "key.command()".to_owned()
                } else {
                    format!("Command::{camel}")
                };
                assert!(gtk.contains(&named), "GTK: {name}");
            }
            if !entry["windows"].is_null() {
                // The markup's accelerators name these otherwise.
                let held = match name {
                    "reset" => "RESTART",
                    "robot_column" => "SIDEBAR",
                    "analyzer_window" => "ANALYZER",
                    other => &other.to_uppercase(),
                };
                assert!(
                    windows.contains(&format!("Command::{camel}"))
                        || markup.contains(&format!("Key=\"%{held}.key%\"")),
                    "WinUI: {name}"
                );
            }
            if !entry["mac"].is_null() {
                assert!(
                    swift.contains(&format!("AppCommand.{lower}")),
                    "macOS: {name}"
                );
            }
        }
    }

    /// A letter with Alt is also an access key, which would win over the
    /// shortcut.
    #[test]
    fn no_access_key_of_the_windows_markup_takes_a_shortcut() {
        let markup = sources("WinUI3/src", "xaml");
        let taken = data()
            .iter()
            .filter(|entry| entry.windows.as_deref() == Some(&[Modifier::Alt]));
        for entry in taken {
            let access = format!("AccessKey=\"{}\"", entry.key.to_uppercase());
            assert!(!markup.contains(&access), "{access}");
        }
    }

    /// A mark nobody fills would be read by the user, as in a tooltip.
    #[test]
    fn every_mark_of_the_windows_markup_is_filled() {
        let filled = sources("WinUI3/src", "rs");
        let markup = sources("WinUI3/src", "xaml");
        let mark = |text: &&str| {
            text.starts_with(|c: char| c.is_ascii_uppercase())
                && text
                    .chars()
                    .all(|c| c.is_ascii_alphanumeric() || "_.".contains(c))
        };
        for mark in markup.split('%').filter(mark) {
            let name = mark.split('.').next().unwrap();
            assert!(
                filled.contains(&format!("(\"{name}\", Command::"))
                    || filled.contains(&format!("%{mark}%")),
                "WinUI: %{mark}%"
            );
        }
    }

    #[test]
    fn labels_and_accelerators_name_the_keys() {
        assert_eq!(Command::Inspector.label(), "Ctrl+Shift+I");
        assert_eq!(Command::KeyA.label(), "Alt+A");
        assert_eq!(Command::Stop.label(), "Ctrl+.");
        assert_eq!(Command::Step.accelerators(), ["<Control>Right"]);
        assert_eq!(
            Command::ZoomIn.accelerators(),
            ["<Control>plus", "<Control>equal", "<Control>KP_Add"]
        );
    }

    #[test]
    fn a_press_gives_its_command_only_with_its_modifiers() {
        let press = |key, control, shift| Command::of_press(key, control, shift, false);
        assert_eq!(press("plus", true, true), Some(Command::ZoomIn));
        assert_eq!(press("i", true, false), Some(Command::RobotColumn));
        assert_eq!(press("i", true, true), Some(Command::Inspector));
        assert_eq!(press("right", false, false), None);
        // AltGr is Control with Alt, and types characters.
        assert_eq!(Command::of_press("0", true, false, true), None);
    }

    #[test]
    fn a_run_of_keys_is_listed_once() {
        let listed = listed();
        assert!(listed.iter().any(|(keys, _)| keys == "Ctrl+1 / 2 / 3 / 4"));
        assert!(listed.iter().any(|(keys, _)| keys == "Ctrl++ / - / 0"));
    }
}
