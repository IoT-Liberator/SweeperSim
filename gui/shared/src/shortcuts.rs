// SPDX-License-Identifier: Apache-2.0
//! The keyboard shortcuts of the GTK and WinUI apps, one constant for each
//! command, written as GTK writes an accelerator.
use crate::strings as s;

pub const RUN_PAUSE: &str = "space";
pub const STEP: &str = "F8";
pub const STOP: &str = "<Control>period";
pub const RESTART: &str = "<Control>r";
pub const SIMULATION: &str = "<Control>1";
pub const MCU_FOCUS: &str = "<Control>2";
pub const MODEL_3D: &str = "<Control>3";
pub const PHYSICS: &str = "<Control>4";
pub const OPEN_SCENE: &str = "<Control>o";
pub const SESSION_SETTINGS: &str = "<Control>comma";
pub const ROBOT_SIDEBAR: &str = "<Control>i";
pub const INSPECTOR: &str = "<Control><Shift>i";
pub const ANALYZER_WINDOW: &str = "<Control><Shift>l";
pub const PANEL_KEY_A: &str = "<Alt>a";
pub const PANEL_KEY_B: &str = "<Alt>b";
pub const PANEL_KEY_C: &str = "<Alt>c";
pub const MAIN_MENU: &str = "F10";
pub const SHORTCUTS: &str = "<Control>question";
pub const QUIT: &str = "<Control>q";

/// The key without its modifiers, as it is printed on it.
pub fn key(accelerator: &str) -> String {
    match accelerator.rsplit('>').next().unwrap_or_default() {
        "space" => s::shortcut_space(),
        "period" => ".".into(),
        "comma" => ",".into(),
        "question" => "?".into(),
        letter if letter.len() == 1 => letter.to_uppercase(),
        name => name.into(),
    }
}
/// The modifiers held with it, in the order they are named in.
pub fn modifiers(accelerator: &str) -> impl Iterator<Item = &str> {
    accelerator
        .split('>')
        .filter_map(|part| part.strip_prefix('<'))
}
/// What a tooltip or the list of shortcuts shows, such as `Ctrl+Shift+I`.
pub fn label(accelerator: &str) -> String {
    let held = modifiers(accelerator).map(|m| match m {
        "Control" => "Ctrl",
        other => other,
    });
    held.map(str::to_owned)
        .chain([key(accelerator)])
        .collect::<Vec<_>>()
        .join("+")
}

/// The shortcuts an app lists, each with its keys and what it does, in the
/// order of the menu. `without` are the accelerators an app has no command for.
pub fn listed(without: &[&str]) -> Vec<(String, String)> {
    let all: [(&[&str], String); 14] = [
        (&[RUN_PAUSE], s::cmd_run_or_pause()),
        (&[STEP], s::cmd_step()),
        (&[RESTART], s::cmd_reset()),
        (&[STOP], s::cmd_stop()),
        (
            &[SIMULATION, MCU_FOCUS, MODEL_3D, PHYSICS],
            s::shortcut_switch_view(),
        ),
        (&[ROBOT_SIDEBAR], s::shortcut_robot_sidebar()),
        (&[INSPECTOR], s::inspector_short()),
        (&[ANALYZER_WINDOW], s::panel_analyzer()),
        (
            &[PANEL_KEY_A, PANEL_KEY_B, PANEL_KEY_C],
            s::shortcut_physical_keys(),
        ),
        (&[OPEN_SCENE], s::open_panel_title()),
        (&[SESSION_SETTINGS], s::settings_title()),
        (&[MAIN_MENU], s::menu_main()),
        (&[SHORTCUTS], s::menu_shortcuts()),
        (&[QUIT], s::menu_quit()),
    ];
    all.into_iter()
        .filter(|(keys, _)| !without.contains(&keys[0]))
        .map(|(keys, what)| (run(keys), what))
        .collect()
}

/// `Ctrl+1 / 2 / 3`: the modifier once for a run of keys.
fn run(keys: &[&str]) -> String {
    let rest = keys[1..].iter().map(|k| key(k));
    std::iter::once(label(keys[0]))
        .chain(rest)
        .collect::<Vec<_>>()
        .join(" / ")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn labels_name_the_keys() {
        assert_eq!(label(STEP), "F8");
        assert_eq!(label(STOP), "Ctrl+.");
        assert_eq!(label(INSPECTOR), "Ctrl+Shift+I");
        assert_eq!(label(PANEL_KEY_A), "Alt+A");
    }

    #[test]
    fn a_run_of_keys_is_listed_once_and_an_app_drops_what_it_lacks() {
        let listed = listed(&[MAIN_MENU]);
        assert!(listed.iter().any(|(keys, _)| keys == "Ctrl+1 / 2 / 3 / 4"));
        assert!(listed.iter().all(|(keys, _)| keys != "F10"));
    }
}
