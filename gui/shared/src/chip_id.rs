// SPDX-License-Identifier: Apache-2.0
//! The 16-byte ID of an emulated Linux chip as the settings take it: the field
//! and its state, and the file the app keeps it in, one for each robot model.
//! The ID goes into that file and nowhere else: the engine is given the file's
//! path. Nothing here prints what was typed, so none of its types has `Debug`.
use crate::strings as s;
use crate::{catalog::Robot, err, next_session::Settings, Result};
use std::{
    collections::BTreeMap,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

type Id = [u8; 16];

/// A change to the kept ID of one robot model: `None` removes it.
#[derive(Clone)]
pub struct Edit {
    robot: String,
    id: Option<Id>,
}

/// The ID in `text`: 32 hexadecimal digits, in the order of the file's bytes.
/// Spaces, line breaks, colons, dashes and `0x` are dropped; none of it left
/// is no ID. The sentence says what is wrong without repeating the text.
fn parse(text: &str) -> Result<Option<Id>> {
    let digits: String = text
        .split(|c: char| c.is_whitespace() || c == ':' || c == '-')
        .map(|part| {
            let prefixed = part.strip_prefix("0x").or_else(|| part.strip_prefix("0X"));
            prefixed.unwrap_or(part)
        })
        .collect();
    if digits.is_empty() {
        return Ok(None);
    }
    if !digits.bytes().all(|byte| byte.is_ascii_hexdigit()) {
        return Err(s::error_chip_id_characters());
    }
    if digits.len() != 32 {
        return Err(s::error_chip_id_length(digits.len() as u64));
    }
    Ok(Some(std::array::from_fn(|i| {
        u8::from_str_radix(&digits[2 * i..2 * i + 2], 16).expect("hex digits")
    })))
}

/// The file of `robot`'s ID in the app's folder.
fn file(folder: &Path, robot: &str) -> PathBuf {
    let plain = |c: char| {
        if c.is_ascii_alphanumeric() || c == '_' {
            c
        } else {
            '-'
        }
    };
    let name: String = robot.chars().map(plain).collect();
    folder.join(format!("chip_id_{name}.bin"))
}

/// Write the file anew, readable by the user alone, or remove it.
fn store(folder: &Path, edit: &Edit) -> Result<()> {
    let file = file(folder, &edit.robot);
    let Some(id) = edit.id else {
        return match fs::remove_file(file) {
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(err(e)),
            _ => Ok(()),
        };
    };
    fs::create_dir_all(folder).map_err(err)?;
    let new = file.with_extension(format!("new-{}", std::process::id()));
    // One left by a write that was cut off.
    let _ = fs::remove_file(&new);
    let mut options = fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    let written = options
        .open(&new)
        .and_then(|mut to| to.write_all(&id).and_then(|()| to.sync_all()))
        .and_then(|()| fs::rename(&new, &file));
    written.map_err(|e| {
        let _ = fs::remove_file(&new);
        err(e)
    })
}

/// Keep what the settings changed, then the file a run of `config` is given:
/// the kept one of an emulated Linux whose chip has an ID. It writes to the
/// disk: not for the window's thread.
pub(crate) fn for_run(config: &Settings, robot: &Robot) -> Result<Option<PathBuf>> {
    let Some(folder) = &config.chip_id_folder else {
        return Ok(None);
    };
    if let Some(edit) = &config.chip_id {
        store(folder, edit)?;
    }
    let emulated = config.board() && !config.linux_library;
    Ok((emulated && robot.chip_id)
        .then(|| file(folder, &robot.name))
        .filter(|file| file.is_file()))
}

/// What the field needs from the disk.
#[derive(Clone, PartialEq)]
pub struct Ask {
    pub(crate) folder: PathBuf,
    pub(crate) robot: String,
    /// Where an ID file beside the chosen image would be.
    pub(crate) beside: Option<PathBuf>,
}

impl Ask {
    /// Not for the window's thread.
    pub fn look(self) -> Looked {
        let kept = fs::read(file(&self.folder, &self.robot)).ok();
        let kept = kept.and_then(|bytes| Id::try_from(bytes).ok());
        Looked {
            kept: kept.map(|id| id.map(|byte| format!("{byte:02x}")).concat()),
            found: self.beside.as_deref().is_some_and(readable),
            robot: self.robot,
            beside: self.beside,
        }
    }
}

/// Whether a run could read it. An app in a sandbox may be handed an image
/// alone, without what lies beside it.
fn readable(file: &Path) -> bool {
    file.is_file() && fs::File::open(file).is_ok()
}

/// What [`Ask::look`] found.
#[derive(Clone)]
pub struct Looked {
    robot: String,
    kept: Option<String>,
    beside: Option<PathBuf>,
    found: bool,
}

/// The field as it is to be drawn.
pub struct Row {
    /// What the field holds, to be shown hidden.
    pub text: String,
    /// The state, or nothing while the disk has not been read.
    pub note: String,
    pub wrong: bool,
    /// While the disk has not been read for the image chosen now: a word that
    /// differs for each question, for an app that asks when it changes.
    pub unread: Option<String>,
}

#[derive(Clone, Default)]
pub(crate) struct Field {
    /// What the reader changed, by robot model.
    typed: BTreeMap<String, String>,
    looked: BTreeMap<String, Looked>,
}

impl Field {
    pub(crate) fn looked(&mut self, looked: Looked) {
        self.looked.insert(looked.robot.clone(), looked);
    }

    fn text(&self, robot: &str) -> &str {
        let kept = || self.looked.get(robot).and_then(|l| l.kept.as_deref());
        self.typed
            .get(robot)
            .map(String::as_str)
            .or_else(kept)
            .unwrap_or("")
    }

    /// Text that is shown already is no change.
    pub(crate) fn set(&mut self, robot: &str, text: &str) {
        if text != self.text(robot) {
            self.typed.insert(robot.to_owned(), text.to_owned());
        }
    }

    /// `beside`: where the file beside the image chosen now would be.
    pub(crate) fn row(&self, robot: &str, beside: Option<&Path>) -> Row {
        let text = self.text(robot).to_owned();
        let looked = self.looked.get(robot);
        let looked = looked.filter(|l| l.beside.as_deref() == beside);
        let (note, wrong) = match parse(&text) {
            Err(why) => (why, true),
            Ok(Some(_)) => (s::settings_chip_id_given(), false),
            Ok(None) => (
                looked.map_or_else(String::new, |looked| {
                    if looked.found {
                        s::settings_chip_id_beside()
                    } else {
                        s::settings_chip_id_missing()
                    }
                }),
                false,
            ),
        };
        let unread = looked
            .is_none()
            .then(|| format!("{robot} {}", beside.unwrap_or(Path::new("")).display()));
        Row {
            text,
            note,
            wrong,
            unread,
        }
    }

    /// A run has taken what was typed; the file has it from now on.
    pub(crate) fn used(&mut self) {
        *self = Self::default();
    }

    /// An untouched field changes nothing: what is kept may not be read yet.
    pub(crate) fn edit(&self, robot: &str) -> Result<Option<Edit>> {
        let Some(text) = self.typed.get(robot) else {
            return Ok(None);
        };
        let id = parse(text)?;
        Ok(Some(Edit {
            robot: robot.to_owned(),
            id,
        }))
    }
}

#[cfg(test)]
mod tests;
