// SPDX-License-Identifier: Apache-2.0
//! A scene file (JSON) as the `lidar ...` command the engine takes.

use std::{
    fs::File,
    io::Read,
    path::{Path, PathBuf},
};
use sweepersim_error::{Context, Error};

/// The most bytes a scene file or its command may hold.
const MAX_SCENE: usize = 16 * 1024 * 1024;

/// `value` as one `lidar ...` command.
fn scene_command(value: &str) -> Result<String, Error> {
    if value.len() > MAX_SCENE {
        return Err(Error::damaged(format!(
            "scene command exceeds {MAX_SCENE} bytes"
        )));
    }
    let line = value.trim_end_matches(['\r', '\n']);
    if line.contains(['\r', '\n', '\0']) || line.split_ascii_whitespace().next() != Some("lidar") {
        return Err(Error::damaged(
            "scene command must be a single line that starts with lidar",
        ));
    }
    Ok(line.to_owned())
}

pub(crate) fn read_bounded(path: &PathBuf) -> Result<String, Error> {
    let file = File::open(path).context(path.display())?;
    let mut text = String::new();
    file.take(MAX_SCENE as u64 + 1)
        .read_to_string(&mut text)
        .context(path.display())?;
    if text.len() > MAX_SCENE {
        return Err(Error::damaged(format!(
            "{}: a scene file may hold {MAX_SCENE} bytes",
            path.display()
        )));
    }
    Ok(text)
}

/// Raw text of each member of a JSON object, without interpreting values.
pub(crate) fn json_members(text: &str) -> Result<Vec<(&str, &str)>, Error> {
    let bytes = text.as_bytes();
    let invalid = || Error::damaged("invalid scene JSON");
    let skip = |mut i: usize| {
        while bytes.get(i).is_some_and(u8::is_ascii_whitespace) {
            i += 1;
        }
        i
    };
    // Index just past the closing quote of the string that starts at `i`.
    let string_end = |mut i: usize| -> Result<usize, Error> {
        i += 1;
        loop {
            match bytes.get(i).ok_or_else(invalid)? {
                b'"' => return Ok(i + 1),
                b'\\' => i += 2,
                _ => i += 1,
            }
        }
    };
    let mut i = skip(0);
    if bytes.get(i) != Some(&b'{') {
        return Err(invalid());
    }
    let mut members = Vec::new();
    i = skip(i + 1);
    if bytes.get(i) == Some(&b'}') {
        return Ok(members);
    }
    loop {
        if bytes.get(i) != Some(&b'"') {
            return Err(invalid());
        }
        let key_end = string_end(i)?;
        let key = &text[i + 1..key_end - 1];
        i = skip(key_end);
        if bytes.get(i) != Some(&b':') {
            return Err(invalid());
        }
        let start = skip(i + 1);
        let mut depth = 0usize;
        i = start;
        loop {
            match bytes.get(i).ok_or_else(invalid)? {
                b'"' => {
                    i = string_end(i)?;
                    continue;
                }
                b'[' | b'{' => depth += 1,
                b']' | b'}' if depth > 0 => depth -= 1,
                b',' | b'}' if depth == 0 => break,
                b']' => return Err(invalid()),
                _ => {}
            }
            i += 1;
        }
        members.push((key, text[start..i].trim_end()));
        if bytes[i] == b'}' {
            return Ok(members);
        }
        i = skip(i + 1);
    }
}

/// The decoded text of a JSON string value, quotes included in `raw`.
pub(crate) fn json_string(raw: &str) -> Option<String> {
    let inner = raw.strip_prefix('"')?.strip_suffix('"')?;
    let mut out = String::with_capacity(inner.len());
    let mut chars = inner.chars();
    let hex = |chars: &mut std::str::Chars| -> Option<u32> {
        let digits: String = chars.by_ref().take(4).collect();
        (digits.len() == 4)
            .then(|| u32::from_str_radix(&digits, 16).ok())
            .flatten()
    };
    while let Some(c) = chars.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        out.push(match chars.next()? {
            '"' => '"',
            '\\' => '\\',
            '/' => '/',
            'b' => '\u{8}',
            'f' => '\u{c}',
            'n' => '\n',
            'r' => '\r',
            't' => '\t',
            'u' => {
                let high = hex(&mut chars)?;
                let code = if (0xD800..0xDC00).contains(&high) {
                    if chars.next()? != '\\' || chars.next()? != 'u' {
                        return None;
                    }
                    let low = hex(&mut chars)?;
                    if !(0xDC00..0xE000).contains(&low) {
                        return None;
                    }
                    0x10000 + ((high - 0xD800) << 10) + (low - 0xDC00)
                } else {
                    high
                };
                char::from_u32(code)?
            }
            _ => return None,
        });
    }
    Some(out)
}

/// [`scene_from_json_in`] with geometry paths left as the file has them.
#[cfg(test)]
pub(crate) fn scene_from_json(text: &str) -> Result<String, Error> {
    scene_from_json_in(text, Path::new(""))
}

/// The `lidar …` command for a grid scene file:
/// grid size and resolution, the dock approach pose and the step edge, and
/// the optional mesh, surface, soft body and dock geometry (see
/// `scene::geometry_files`), relative paths taken from `base`, the scene
/// file's directory.
pub(crate) fn scene_from_json_in(text: &str, base: &Path) -> Result<String, Error> {
    let members = json_members(text)?;
    crate::scene::format::check_version(&members)?;
    let raw = |key: &str| members.iter().find(|(k, _)| *k == key).map(|(_, v)| *v);
    let number = |key: &str| -> Result<&str, Error> {
        let value = raw(key).ok_or_else(|| Error::damaged(format!("scene has no {key}")))?;
        value
            .parse::<f64>()
            .map(|_| value)
            .map_err(|_| Error::damaged(format!("scene {key} is not a number")))
    };
    let list = |key: &str| -> Result<Option<Vec<&str>>, Error> {
        let Some(value) = raw(key) else {
            return Ok(None);
        };
        let inner = value
            .strip_prefix('[')
            .and_then(|v| v.strip_suffix(']'))
            .ok_or_else(|| Error::damaged(format!("scene {key} is not a list")))?;
        let items: Vec<&str> = inner.split(',').map(str::trim).collect();
        if items.iter().any(|item| item.parse::<f64>().is_err()) {
            return Err(Error::damaged(format!(
                "scene {key} is not a list of numbers"
            )));
        }
        Ok(Some(items))
    };
    let grid = raw("grid")
        .and_then(|v| v.strip_prefix('"'))
        .and_then(|v| v.strip_suffix('"'))
        .filter(|v| !v.contains(['\\', ' ']))
        .ok_or_else(|| Error::damaged("scene has no grid"))?;
    let dock = list("dockApproach")?.unwrap_or_else(|| vec!["0"; 3]);
    let drop = list("drop")?.unwrap_or_else(|| vec!["0"; 4]);
    if dock.len() != 3 || !matches!(drop.len(), 2 | 4) {
        return Err(Error::damaged(
            "scene dock approach or step edge has the wrong length",
        ));
    }
    let (bx, by) = if drop.len() == 4 {
        (drop[2], drop[3])
    } else {
        (drop[0], drop[1])
    };
    let path = |key: &str| -> Result<Option<PathBuf>, Error> {
        let Some(value) = raw(key) else {
            return Ok(None);
        };
        let text = json_string(value)
            .filter(|t| !t.is_empty())
            .ok_or_else(|| Error::damaged(format!("scene {key} is not a path")))?;
        Ok(Some(PathBuf::from(text)))
    };
    // A `dock` pose alone is only a marker: a `dockFile` makes it a station.
    let station = if let Some(file) = path("dockFile")? {
        let coords =
            list("dock")?.ok_or_else(|| Error::damaged("dockFile requires a dock pose"))?;
        let [x, y, yaw] = coords.as_slice() else {
            return Err(Error::damaged("expected dock [x,y,yaw]"));
        };
        let at = [x, y, yaw].map(|v| v.parse::<f64>().expect("validated by list"));
        if !at.into_iter().all(f64::is_finite) {
            return Err(Error::damaged("invalid dock pose"));
        }
        Some(crate::dock::Placement { file, at })
    } else {
        None
    };
    if members
        .iter()
        .filter(|(k, _)| *k == "magneticFieldUt")
        .count()
        > 1
    {
        return Err(Error::damaged("the scene names its magneticFieldUt twice"));
    }
    let extras = crate::scene::geometry_files::SceneExtras {
        ground: crate::scene::geometry_files::GroundSpec {
            mesh: path("mesh")?,
            surface: path("surface")?,
            soft: path("soft")?,
            dock: station,
        },
        magnetic_field_ut: list("magneticFieldUt")?
            .map(|items| items.join(",").parse())
            .transpose()?,
    };
    scene_command(&format!(
        "lidar {} {} {} {} {} {} {grid} {} {} {bx} {by}{}",
        number("width")?,
        number("height")?,
        number("cell")?,
        dock[0],
        dock[1],
        dock[2],
        drop[0],
        drop[1],
        extras.words_in(base)?,
    ))
}

/// The `lidar …` command for a scene file: the JSON scene format, or a file
/// that already holds the command. Relative geometry paths are taken from
/// the file's directory.
pub(crate) fn scene_file(path: &Path) -> Result<String, Error> {
    let text = read_bounded(&path.to_path_buf())?;
    let base = path.parent().unwrap_or(Path::new(""));
    let at = path.display();
    if text.trim_start().starts_with("lidar ") {
        let line = scene_command(text.trim()).context(&at)?;
        let (line, extras) =
            crate::scene::geometry_files::SceneExtras::split(&line).context(&at)?;
        Ok(format!("{line}{}", extras.words_in(base).context(&at)?))
    } else {
        scene_from_json_in(&text, base).context(at)
    }
}

#[cfg(test)]
mod tests;
