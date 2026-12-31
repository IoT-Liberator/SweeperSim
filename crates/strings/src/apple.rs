// SPDX-License-Identifier: Apache-2.0
//! macOS: a String Catalog and typed accessors over it.
use crate::{placeholders, Entry, Kind, Platform, Table};
use serde_json::{json, Map, Value};

/// `settings.boards.save` as `settingsBoardsSave`.
fn name(key: &str) -> String {
    let mut upper = false;
    key.chars()
        .filter_map(|c| {
            if c == '.' || c == '_' {
                upper = true;
                return None;
            }
            Some(if std::mem::take(&mut upper) {
                c.to_ascii_uppercase()
            } else {
                c
            })
        })
        .collect()
}

/// `{name}` as `%2$@`; in a substitution the counted number is `%arg`.
fn format(entry: &Entry, text: &str, counted: Option<&str>) -> String {
    if entry.args.is_empty() {
        return text.into();
    }
    let mut out = text.replace('%', "%%");
    for used in placeholders(text).unwrap_or_default() {
        let Some(at) = entry.args.iter().position(|a| a.0 == used) else {
            continue;
        };
        let spec = match entry.args[at].1 {
            _ if counted == Some(used) => "%arg".into(),
            Kind::Int => format!("%{}$lld", at + 1),
            _ => format!("%{}$@", at + 1),
        };
        out = out.replace(&format!("{{{used}}}"), &spec);
    }
    out
}

fn unit(value: String) -> Value {
    json!({"stringUnit": {"state": "translated", "value": value}})
}

impl Table {
    pub fn xcstrings(&self) -> String {
        let mut strings = Map::new();
        for (key, entry) in &self.entries {
            let mut localizations = Map::new();
            for (index, language) in self.languages.iter().enumerate() {
                let texts = entry.on(index, Platform::Mac);
                let localization = match &entry.plural {
                    None => unit(format(entry, texts[0], None)),
                    // A substitution names the argument that picks the form, wherever
                    // it stands among the others.
                    Some(counted) => {
                        let variations: Map<String, Value> = language
                            .forms
                            .iter()
                            .zip(texts)
                            .map(|(form, text)| {
                                (form.to_string(), unit(format(entry, text, Some(counted))))
                            })
                            .collect();
                        let at = entry.args.iter().position(|a| &a.0 == counted).unwrap_or(0);
                        let mut value = unit(format!("%#@{counted}@"));
                        value["substitutions"][counted] = json!({"argNum": at + 1, "formatSpecifier": "lld", "variations": {"plural": variations}});
                        value
                    }
                };
                localizations.insert(language.name.into(), localization);
            }
            let mut string = json!({"extractionState": "manual", "localizations": localizations});
            if !entry.comment.is_empty() {
                string["comment"] = entry.comment.clone().into();
            }
            strings.insert(key.clone(), string);
        }
        format!(
            "{:#}\n",
            json!({"sourceLanguage": "en", "strings": strings, "version": "1.0"})
        )
    }

    pub fn swift(&self) -> String {
        // A Swift literal takes JSON's escapes for every character the table holds.
        let quote = |s: &str| Value::from(s).to_string();
        let mut out = String::from(
            "// Generated from gui/strings. Do not edit.\nimport Foundation\n\nenum L {\n\
             \x20 private static func text(_ key: String, _ english: String) -> String {\n\
             \x20   Bundle.main.localizedString(forKey: key, value: english, table: nil)\n\
             \x20 }\n",
        );
        let mut cases = String::new();
        for (key, entry) in &self.entries {
            let english = format(entry, entry.on(0, Platform::Mac).last().unwrap(), None);
            let function = name(key);
            let lookup = format!("text({}, {})", quote(key), quote(&english));
            if entry.args.is_empty() {
                out += &format!("  static var `{function}`: String {{ {lookup} }}\n");
            } else {
                let parameters: Vec<_> = entry
                    .args
                    .iter()
                    .map(|(a, k)| {
                        format!("{a}: {}", if *k == Kind::Int { "Int" } else { "String" })
                    })
                    .collect();
                let values: Vec<_> = entry.args.iter().map(|a| format!("`{}`", a.0)).collect();
                out += &format!(
                    "  static func `{function}`({}) -> String {{\n    String(format: {lookup}, locale: .current, {})\n  }}\n",
                    parameters.join(", "),
                    values.join(", ")
                );
            }
            if let Some(code) = key.strip_prefix("engine.") {
                let values: Vec<_> = entry
                    .args
                    .iter()
                    .map(|(a, k)| match k {
                        Kind::Str => format!("{a}: args[\"{a}\"]!"),
                        Kind::Int => format!("{a}: Int(args[\"{a}\"]!)!"),
                        Kind::Term => format!("{a}: term(args[\"{a}\"]!)!"),
                    })
                    .collect();
                let has: Vec<_> = entry
                    .args
                    .iter()
                    .map(|(a, k)| match k {
                        Kind::Str => format!("args[\"{a}\"] != nil"),
                        Kind::Int => format!("args[\"{a}\"].flatMap({{ Int($0) }}) != nil"),
                        Kind::Term => format!("args[\"{a}\"].flatMap(term) != nil"),
                    })
                    .collect();
                let guard = if has.is_empty() {
                    String::new()
                } else {
                    format!(" where {}", has.join(" && "))
                };
                let call = if values.is_empty() {
                    function
                } else {
                    format!("{function}({})", values.join(", "))
                };
                cases += &format!("    case {}{guard}: return {call}\n", quote(code));
            }
        }
        out += "\n  /// A term the engine names, or nil if this build does not know it.\n\
                \x20 static func term(_ key: String) -> String? {\n    switch key {\n";
        for key in self.entries.keys().filter(|k| k.starts_with("term.")) {
            out += &format!("    case {}: return {}\n", quote(key), name(key));
        }
        out += "    default: return nil\n    }\n  }\n\n\
                \x20 /// The engine's message in the user's language; nil: show the engine's own text.\n\
                \x20 static func engine(_ code: String, _ args: [String: String]) -> String? {\n    switch code {\n";
        out + &cases + "    default: return nil\n    }\n  }\n}\n"
    }
}
