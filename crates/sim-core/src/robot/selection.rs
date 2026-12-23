// SPDX-License-Identifier: Apache-2.0
//! Which robot: built-in ids, `--robot` and `SWEEPERSIM_ROBOT`, the model in use.

use super::*;

/// The robot models embedded in the executable: canonical id (the SDF model
/// name) and text, in the order of `robots/registry.tsv`. Selected by id,
/// ignoring case and hyphen/underscore.
pub(super) const BUILT_INS: [(&str, &str); sweepersim_robots::ROBOTS.len()] = built_ins();

const fn built_ins() -> [(&'static str, &'static str); sweepersim_robots::ROBOTS.len()] {
    let mut all = [("", ""); sweepersim_robots::ROBOTS.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = (sweepersim_robots::ROBOTS[i].name, sweepersim_robots::ROBOTS[i].sdf);
        i += 1;
    }
    all
}

pub(super) const fn built_in_ids() -> [&'static str; BUILT_INS.len()] {
    let mut ids = [""; BUILT_INS.len()];
    let mut i = 0;
    while i < BUILT_INS.len() {
        ids[i] = BUILT_INS[i].0;
        i += 1;
    }
    ids
}

pub(super) const BUILT_IN_IDS: [&str; BUILT_INS.len()] = built_in_ids();

/// The ids `--robot ID` accepts, in a stable order; the first one is the
/// default (the Roborock S50, which is what no `--robot` selects).
pub fn builtin_model_ids() -> &'static [&'static str] {
    &BUILT_IN_IDS
}

/// One-line rule of the option, for the help texts.
pub const RULE: &str = concat!(
    "ID is ",
    sweepersim_robots::id_list!(),
    " (case and -/_ ignored); a value with / or ending in .sdf is a file first, any other value an id first, then a file"
);

/// A resolved model: what `--robot` / `SWEEPERSIM_ROBOT` named.
#[derive(Debug)]
pub struct Selected {
    pub robot: Robot,
    /// `builtin:<id>` for an embedded model, else the file as it was named.
    pub source: String,
    pub(super) text: String,
}

impl Selected {
    /// The canonical id: the SDF model name of what was loaded.
    pub fn id(&self) -> &str {
        &self.robot.name
    }

    /// The SDF text this model was read from.
    pub fn text(&self) -> &str {
        &self.text
    }

    /// Same model: same id and the same SDF text (so the file of an
    /// embedded model is that model).
    pub fn same_model(&self, other: &Selected) -> bool {
        self.id() == other.id() && self.text == other.text
    }
}

pub(super) fn key(id: &str) -> String {
    id.to_ascii_lowercase().replace('-', "_")
}

pub(super) fn built_in(value: &str) -> Option<Result<Selected, String>> {
    let (id, text) = BUILT_INS.iter().find(|(id, _)| key(id) == key(value))?;
    Some(Robot::parse(text).map(|robot| Selected { robot, source: format!("builtin:{id}"), text: (*text).into() }))
}

pub(super) fn from_file(value: &str) -> Option<Result<Selected, String>> {
    let path = Path::new(value);
    if !path.is_file() {
        return None;
    }
    Some(
        std::fs::read_to_string(path)
            .map_err(|e| e.to_string())
            .and_then(|text| Robot::parse(&text).map(|robot| Selected { robot, source: value.into(), text }))
            .map_err(|e| format!("robot model {value}: {e}")),
    )
}

/// Resolve one `--robot` value. A value with a path separator or ending in
/// `.sdf` is a file first, then an id; any other value is an id first, then
/// a file. An existing file that fails to parse is an error, not a fallback.
pub fn resolve_value(value: &str) -> Result<Selected, String> {
    let pathlike = value.contains(['/', std::path::MAIN_SEPARATOR]) || value.ends_with(".sdf");
    let found = if pathlike {
        from_file(value).or_else(|| built_in(value))
    } else {
        built_in(value).or_else(|| from_file(value))
    };
    found.unwrap_or_else(|| {
        Err(format!("robot model {value}: not a built-in model ({}) and not an existing file", builtin_model_ids().join(", ")))
    })
}

/// The model a process selects: `--robot VALUE` in `args` (the first one),
/// else `env` (`SWEEPERSIM_ROBOT`, empty counts as unset), else the Roborock S50.
pub fn resolve(args: &[OsString], env: Option<&OsStr>) -> Result<Selected, String> {
    let value = match args.iter().position(|a| a == "--robot") {
        Some(i) => Some(args.get(i + 1).ok_or("--robot needs a value (ID or FILE)")?.as_os_str()),
        None => env.filter(|v| !v.is_empty()),
    };
    match value {
        Some(v) => resolve_value(v.to_str().ok_or("robot model: the value is not valid UTF-8")?),
        None => resolve_value(BUILT_IN_IDS[0]),
    }
}

pub(super) static ACTIVE: OnceLock<Selected> = OnceLock::new();

/// The model chosen for this process, from its arguments and `SWEEPERSIM_ROBOT`,
/// made once. An error ends the process with status 2.
pub fn selected() -> &'static Selected {
    ACTIVE.get_or_init(|| {
        let args: Vec<OsString> = std::env::args_os().collect();
        resolve(&args, std::env::var_os("SWEEPERSIM_ROBOT").as_deref()).unwrap_or_else(|e| {
            eprintln!("error: {e}");
            std::process::exit(2);
        })
    })
}

/// [`selected`] for a host that must report a bad `--robot` or `SWEEPERSIM_ROBOT`
/// to its caller instead of ending the process.
pub fn try_selected() -> Result<&'static Selected, String> {
    if let Some(selected) = ACTIVE.get() {
        return Ok(selected);
    }
    let args: Vec<OsString> = std::env::args_os().collect();
    let choice = resolve(&args, std::env::var_os("SWEEPERSIM_ROBOT").as_deref())?;
    Ok(ACTIVE.get_or_init(|| choice))
}

/// The robot simulated by this process.
pub fn active() -> &'static Robot {
    &selected().robot
}

/// The first robot of the registry: what a C caller that names none gets.
pub(crate) fn first() -> Result<std::sync::Arc<Robot>, String> {
    resolve_value(BUILT_IN_IDS[0]).map(|selected| std::sync::Arc::new(selected.robot))
}

/// The robot of the tests.
#[cfg(test)]
pub(crate) fn s50() -> &'static std::sync::Arc<Robot> {
    static S50: OnceLock<std::sync::Arc<Robot>> = OnceLock::new();
    S50.get_or_init(|| first().expect("the built-in S50"))
}

/// Choose the process model explicitly (a configuration file). If the
/// process already has a model, it must be the same one.
pub fn activate(choice: Selected) -> Result<&'static Selected, String> {
    let active = match ACTIVE.set(choice) {
        Ok(()) => ACTIVE.get().unwrap(),
        Err(choice) => {
            let active = selected();
            if !active.same_model(&choice) {
                return Err(refusal(&choice, active));
            }
            active
        }
    };
    Ok(active)
}

/// The error for a request that differs from the process model.
pub fn refusal(wanted: &Selected, active: &Selected) -> String {
    format!(
        "this process simulates {} ({}); {} ({}) was requested; one robot model per process",
        active.id(),
        active.source,
        wanted.id(),
        wanted.source
    )
}
