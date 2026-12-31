// SPDX-License-Identifier: Apache-2.0
//! The one table of UI strings (`gui/strings/<language>.toml`) and its native forms.
//! `en.toml` defines the keys, their placeholders and their types; every other
//! file translates all of them.
mod apple;
mod rust;

use std::collections::{BTreeMap, BTreeSet};
use toml::Value;

/// A language the table can be written in.
struct Language {
    name: &'static str,
    /// Its plural forms, in gettext's order.
    forms: &'static [&'static str],
    /// Which form a number `n` takes, as Rust and as gettext write it.
    rust_rule: &'static str,
    gettext_rule: &'static str,
}

const LANGUAGES: [Language; 2] = [
    Language {
        name: "en",
        forms: &["one", "other"],
        rust_rule: "usize::from(n != 1)",
        gettext_rule: "(n != 1)",
    },
    Language {
        name: "ro",
        forms: &["one", "few", "other"],
        rust_rule:
            "if n == 1 { 0 } else if n == 0 || (1..20).contains(&(n % 100)) { 1 } else { 2 }",
        gettext_rule: "(n==1 ? 0 : (n==0 || (n%100>0 && n%100<20)) ? 1 : 2)",
    },
];
const FIELDS: [&str; 11] = [
    "args", "comment", "linux", "macos", "plural", "text", "title", "windows", "one", "few",
    "other",
];

#[derive(Clone, Copy, PartialEq)]
enum Platform {
    Mac,
    Windows,
    Linux,
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Str,
    Int,
    /// The key of a `term.*` entry, sent by the engine.
    Term,
}

struct Text {
    /// One text, or one for each plural form of the language.
    forms: Vec<String>,
    /// `title`, `macos`, `windows`, `linux`.
    variants: BTreeMap<String, String>,
}

struct Entry {
    /// Name and type, in the order the English text uses them.
    args: Vec<(String, Kind)>,
    plural: Option<String>,
    comment: String,
    /// One for each language of the table, English first.
    texts: Vec<Text>,
}

impl Entry {
    /// What `language` shows on `platform`, one string for each form.
    fn on(&self, language: usize, platform: Platform) -> Vec<&str> {
        let text = &self.texts[language];
        let own = match platform {
            Platform::Mac => "macos",
            Platform::Windows => "windows",
            Platform::Linux => "linux",
        };
        let variant = text.variants.get(own).or_else(|| {
            text.variants
                .get("title")
                .filter(|_| platform != Platform::Windows)
        });
        match variant {
            Some(one) => vec![one],
            None => text.forms.iter().map(String::as_str).collect(),
        }
    }
}

pub struct Table {
    /// English first.
    languages: Vec<&'static Language>,
    entries: BTreeMap<String, Entry>,
}

/// The names between braces, or `None` if a brace is left over.
fn placeholders(text: &str) -> Option<Vec<&str>> {
    let mut names = Vec::new();
    let mut rest = text;
    while let Some(at) = rest.find(['{', '}']) {
        let tail = rest[at..].strip_prefix('{')?;
        let end = tail.find('}')?;
        let name = &tail[..end];
        if name.is_empty() || !name.bytes().all(|b| b.is_ascii_lowercase() || b == b'_') {
            return None;
        }
        names.push(name);
        rest = &tail[end + 1..];
    }
    Some(names)
}

/// Every entry of a file under its dotted key: a string, or a table with a text.
fn flatten<'a>(prefix: &str, table: &'a toml::Table, out: &mut BTreeMap<String, &'a Value>) {
    for (name, value) in table {
        let key = if prefix.is_empty() {
            name.clone()
        } else {
            format!("{prefix}.{name}")
        };
        match value {
            Value::Table(inner)
                if !["text", "plural", "other", "args"]
                    .iter()
                    .any(|f| inner.contains_key(*f)) =>
            {
                flatten(&key, inner, out)
            }
            _ => {
                out.insert(key, value);
            }
        }
    }
}

/// Reads the text of one entry and checks its shape and placeholders.
fn text(
    file: &str,
    key: &str,
    value: &Value,
    forms: &[&str],
    entry: &mut Entry,
    english: bool,
    errors: &mut Vec<String>,
) -> Text {
    let mut out = Text {
        forms: Vec::new(),
        variants: BTreeMap::new(),
    };
    let mut given: Vec<(&str, &str)> = Vec::new();
    match value {
        Value::String(s) => given.push(("text", s)),
        Value::Table(fields) => {
            for (name, value) in fields {
                let name = name.as_str();
                let allowed = match name {
                    "args" | "plural" | "comment" => english,
                    _ => FIELDS.contains(&name),
                };
                match value {
                    _ if !allowed => {
                        errors.push(format!("{file}: `{key}` has the unknown field `{name}`."))
                    }
                    Value::String(s) if !["args", "plural", "comment"].contains(&name) => {
                        given.push((name, s))
                    }
                    _ => {}
                }
            }
        }
        _ => errors.push(format!("{file}: `{key}` is neither a string nor a table.")),
    }
    let wanted: &[&str] = if entry.plural.is_some() {
        forms
    } else {
        &["text"]
    };
    for form in wanted {
        match given.iter().find(|(name, _)| name == form) {
            Some((_, s)) => out.forms.push(s.to_string()),
            None if entry.plural.is_some() => {
                errors.push(format!("{file}: `{key}` lacks the plural form `{form}`."))
            }
            None => errors.push(format!("{file}: `{key}` has no `text`.")),
        }
    }
    for (name, s) in &given {
        if ["title", "macos", "windows", "linux"].contains(name) && entry.plural.is_none() {
            out.variants.insert(name.to_string(), s.to_string());
        } else if !wanted.contains(name) {
            errors.push(format!("{file}: `{key}` cannot have `{name}`."));
        }
    }
    if let (Some(title), Some(plain)) = (out.variants.get("title"), out.forms.first()) {
        if title.to_lowercase() != plain.to_lowercase() {
            errors.push(format!(
                "{file}: `{key}`: `title` differs from `text` in more than case."
            ));
        }
    }
    // The English `other` form fixes the order of the arguments.
    if english {
        if let Some(names) = out.forms.last().and_then(|s| placeholders(s)) {
            let place = |name: &str| names.iter().position(|n| *n == name).unwrap_or(usize::MAX);
            entry.args.sort_by_key(|(name, _)| place(name));
        }
    }
    let variants = out.variants.values();
    for (index, s) in out.forms.iter().chain(variants).enumerate() {
        let Some(used) = placeholders(s) else {
            errors.push(format!(
                "{file}: `{key}` has a brace that is not a placeholder."
            ));
            continue;
        };
        for name in &used {
            if !entry.args.iter().any(|(arg, _)| arg == name) {
                errors.push(format!("{file}: `{key}` uses the placeholder `{{{name}}}`, which en.toml does not declare."));
            }
        }
        for (arg, _) in &entry.args {
            // "one line" may leave the counted number out; the last form may not.
            let optional = entry.plural.as_ref() == Some(arg) && index + 1 < out.forms.len();
            if !optional && !used.contains(&arg.as_str()) {
                errors.push(format!(
                    "{file}: `{key}` does not use the placeholder `{{{arg}}}`."
                ));
            }
        }
    }
    out
}

/// What the English file says about a key, besides its text.
fn declaration(key: &str, value: &Value, errors: &mut Vec<String>) -> Entry {
    let mut entry = Entry {
        args: Vec::new(),
        plural: None,
        comment: String::new(),
        texts: Vec::new(),
    };
    let field = |name| value.get(name).and_then(Value::as_str);
    entry.comment = field("comment").unwrap_or_default().into();
    if let Some(args) = value.get("args").and_then(Value::as_table) {
        for (name, kind) in args {
            let kind = match kind.as_str() {
                Some("str") => Kind::Str,
                Some("int") => Kind::Int,
                Some("term") => Kind::Term,
                _ => {
                    errors.push(format!(
                        "en.toml: `{key}`: `{name}` must be \"str\", \"int\" or \"term\"."
                    ));
                    Kind::Str
                }
            };
            entry.args.push((name.clone(), kind));
        }
    }
    if let Some(name) = field("plural") {
        if !entry.args.iter().any(|(n, k)| n == name && *k == Kind::Int) {
            errors.push(format!(
                "en.toml: `{key}`: the plural argument `{name}` is not an \"int\" argument."
            ));
        }
        entry.plural = Some(name.into());
    }
    entry
}

impl Table {
    /// `sources` are `(language, TOML)`; one of them is `en`.
    pub fn parse(sources: &[(&str, &str)]) -> Result<Table, String> {
        let mut errors = Vec::new();
        let mut table = Table {
            languages: Vec::new(),
            entries: BTreeMap::new(),
        };
        let mut ordered: Vec<_> = sources.to_vec();
        ordered.sort_by_key(|(language, _)| (*language != "en", *language));
        if ordered.first().map(|s| s.0) != Some("en") {
            return Err("en.toml is missing.".into());
        }
        for (language, source) in ordered {
            let file = format!("{language}.toml");
            let Some(known) = LANGUAGES.iter().find(|l| l.name == language) else {
                return Err(format!(
                    "{file}: add the plural rule of `{language}` to the generator first."
                ));
            };
            let parsed: toml::Table = source.parse().map_err(|e| format!("{file}: {e}"))?;
            let mut values = BTreeMap::new();
            flatten("", &parsed, &mut values);
            let english = table.languages.is_empty();
            if english {
                for (key, value) in &values {
                    let entry = declaration(key, value, &mut errors);
                    table.entries.insert(key.clone(), entry);
                }
            }
            for (key, entry) in &mut table.entries {
                match values.remove(key) {
                    Some(value) => {
                        let read =
                            text(&file, key, value, known.forms, entry, english, &mut errors);
                        entry.texts.push(read);
                    }
                    None => errors.push(format!("{file}: `{key}` has no translation.")),
                }
            }
            for key in values.keys() {
                errors.push(format!("{file}: `{key}` is not a key of en.toml."));
            }
            table.languages.push(known);
        }
        let mut names = BTreeSet::new();
        for key in table.entries.keys() {
            if !names.insert(key.replace('.', "_")) {
                errors.push(format!(
                    "en.toml: `{key}` gets the same function name as another key."
                ));
            }
        }
        if errors.is_empty() {
            Ok(table)
        } else {
            Err(errors.join("\n"))
        }
    }

    /// Every `*.toml` of `directory`.
    pub fn load(directory: &std::path::Path) -> Result<Table, String> {
        let mut files = Vec::new();
        let fail = |e: std::io::Error| format!("{}: {e}", directory.display());
        for item in std::fs::read_dir(directory).map_err(fail)? {
            let path = item.map_err(fail)?.path();
            if path.extension().is_some_and(|e| e == "toml") {
                let language = path
                    .file_stem()
                    .unwrap_or_default()
                    .to_string_lossy()
                    .into_owned();
                files.push((language, std::fs::read_to_string(&path).map_err(fail)?));
            }
        }
        let sources: Vec<_> = files
            .iter()
            .map(|(l, s)| (l.as_str(), s.as_str()))
            .collect();
        Table::parse(&sources)
    }

    /// The languages other than English.
    pub fn translations(&self) -> impl Iterator<Item = &str> {
        self.languages.iter().skip(1).map(|l| l.name)
    }

    /// Fails on a `$(key)` in markup that the table cannot fill.
    pub fn check_references(&self, file: &str, markup: &str) -> Result<(), String> {
        let mut errors = Vec::new();
        for (line, text) in markup.lines().enumerate() {
            for reference in text.split("$(").skip(1) {
                let key = reference.split(')').next().unwrap_or_default();
                let at = format!("{file}:{}: `{key}`", line + 1);
                match self.entries.get(key) {
                    None => errors.push(format!("{at} is not a key of en.toml.")),
                    Some(e) if !e.args.is_empty() => {
                        errors.push(format!("{at} needs values, so markup cannot use it."))
                    }
                    _ => {}
                }
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join("\n"))
        }
    }
}
