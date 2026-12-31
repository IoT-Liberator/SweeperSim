// SPDX-License-Identifier: Apache-2.0
//! Rust accessors: over gettext on Linux, over built-in tables on Windows and
//! macOS, and the typed messages of the engine.
use crate::{Entry, Kind, Platform, Table};

fn name(key: &str) -> String {
    key.replace('.', "_")
}

fn camel(text: &str) -> String {
    text.split(['.', '_'])
        .map(|word| word[..1].to_ascii_uppercase() + &word[1..])
        .collect()
}

fn parameters(entry: &Entry) -> String {
    let typed: Vec<_> = entry
        .args
        .iter()
        .map(|(a, k)| format!("{a}: {}", if *k == Kind::Int { "u64" } else { "&str" }))
        .collect();
    typed.join(", ")
}

/// The expression that puts the values into `text`, a `&str` expression.
fn filled(entry: &Entry, text: &str) -> String {
    if entry.args.is_empty() {
        return format!("({text}).into()");
    }
    let values: Vec<_> = entry
        .args
        .iter()
        .map(|(a, k)| match k {
            Kind::Int => format!("(\"{a}\", &{a}.to_string())"),
            _ => format!("(\"{a}\", {a})"),
        })
        .collect();
    format!("fill({text}, &[{}])", values.join(", "))
}

const FILL: &str = r#"
fn fill(text: &str, values: &[(&str, &str)]) -> String {
    let mut out = String::new();
    let mut rest = text;
    while let Some((before, after)) = rest.split_once('{') {
        let (name, tail) = after.split_once('}').unwrap_or((after, ""));
        out += before;
        out += values.iter().find(|v| v.0 == name).map_or("", |v| v.1);
        rest = tail;
    }
    out + rest
}
"#;

const GETTEXT: &str = r#"
use std::ffi::{c_char, c_ulong, CStr};

extern "C" {
    fn bindtextdomain(domain: *const c_char, directory: *const c_char) -> *mut c_char;
    fn bind_textdomain_codeset(domain: *const c_char, codeset: *const c_char) -> *mut c_char;
    fn dgettext(domain: *const c_char, id: *const c_char) -> *const c_char;
    fn dngettext(domain: *const c_char, one: *const c_char, other: *const c_char, n: c_ulong) -> *const c_char;
}

const DOMAIN: &CStr = c"sweepersim";

/// Call once, after the program has set its locale.
pub fn init(directory: &CStr) {
    // SAFETY: three NUL-terminated strings, which gettext copies.
    unsafe {
        bindtextdomain(DOMAIN.as_ptr(), directory.as_ptr());
        bind_textdomain_codeset(DOMAIN.as_ptr(), c"UTF-8".as_ptr());
    }
}

fn owned(text: *const c_char) -> String {
    // SAFETY: only given what gettext returned: a NUL-terminated string, copied at once.
    unsafe { CStr::from_ptr(text) }.to_string_lossy().into_owned()
}

/// `id` is the key and the English text; without a translation only the latter is shown.
fn tr(id: &CStr, english: &str) -> String {
    // SAFETY: both are NUL-terminated; the answer is `id` or a string of the catalog.
    let found = unsafe { dgettext(DOMAIN.as_ptr(), id.as_ptr()) };
    if found == id.as_ptr() { english.into() } else { owned(found) }
}

fn trn(one: &CStr, other: &CStr, english: [&str; 2], n: u64) -> String {
    // SAFETY: all are NUL-terminated; the answer is one of them or a string of the catalog.
    let found = unsafe { dngettext(DOMAIN.as_ptr(), one.as_ptr(), other.as_ptr(), n as c_ulong) };
    if found == one.as_ptr() {
        english[0].into()
    } else if found == other.as_ptr() {
        english[1].into()
    } else {
        owned(found)
    }
}
"#;

impl Table {
    /// The head of a lookup by engine code, shared by both apps.
    fn engine_lookup(&self) -> String {
        let mut out = String::from("\n/// A term the engine names, or `None` if this build does not know it.\npub fn term(key: &str) -> Option<String> {\n    Some(match key {\n");
        for key in self.entries.keys().filter(|k| k.starts_with("term.")) {
            out += &format!("        {key:?} => {}(),\n", name(key));
        }
        out += "        _ => return None,\n    })\n}\n\n/// The engine's message in the user's language; `None`: show the engine's own text.\npub fn engine(code: &str, args: &[(&str, &str)]) -> Option<String> {\n    let _value = |name: &str| args.iter().find(|a| a.0 == name).map(|a| a.1);\n    Some(match code {\n";
        for (key, entry) in &self.entries {
            let Some(code) = key.strip_prefix("engine.") else {
                continue;
            };
            let values: Vec<_> = entry
                .args
                .iter()
                .map(|(a, k)| match k {
                    Kind::Str => format!("_value({a:?})?"),
                    Kind::Int => format!("_value({a:?})?.parse().ok()?"),
                    Kind::Term => format!("&term(_value({a:?})?)?"),
                })
                .collect();
            out += &format!(
                "        {code:?} => {}({}),\n",
                name(key),
                values.join(", ")
            );
        }
        out + "        _ => return None,\n    })\n}\n"
    }

    pub fn gtk_rs(&self) -> String {
        let mut out = format!("// Generated from gui/strings. Do not edit.\n{GETTEXT}{FILL}");
        for (key, entry) in &self.entries {
            let texts = entry.on(0, Platform::Linux);
            let id = |text: &str| format!("c{:?}", format!("{key}\u{4}{text}"));
            let lookup = match &entry.plural {
                None => format!("&tr({}, {:?})", id(texts[0]), texts[0]),
                Some(n) => format!(
                    "&trn({}, {}, [{:?}, {:?}], {n})",
                    id(texts[0]),
                    id(texts[1]),
                    texts[0],
                    texts[1]
                ),
            };
            let body = if entry.args.is_empty() {
                format!("tr({}, {:?})", id(texts[0]), texts[0])
            } else {
                filled(entry, &lookup)
            };
            out += &format!(
                "pub fn {}({}) -> String {{\n    {body}\n}}\n",
                name(key),
                parameters(entry)
            );
        }
        out + &self.engine_lookup()
    }

    /// The translation file of one language, for `msgfmt`.
    pub fn po(&self, language: &str) -> String {
        let Some(index) = self.languages.iter().position(|l| l.name == language) else {
            return String::new();
        };
        let mut out = format!(
            "# Generated from gui/strings. Do not edit.\nmsgid \"\"\nmsgstr \"\"\n\"Language: {language}\\n\"\n\
             \"Content-Type: text/plain; charset=UTF-8\\n\"\n\"Plural-Forms: nplurals={}; plural={};\\n\"\n",
            self.languages[index].forms.len(),
            self.languages[index].gettext_rule
        );
        // A PO string takes the same escapes as a Rust one for what the table holds.
        for (key, entry) in &self.entries {
            let english = entry.on(0, Platform::Linux);
            let translated = entry.on(index, Platform::Linux);
            out += &format!("\nmsgctxt {key:?}\nmsgid {:?}\n", english[0]);
            if entry.plural.is_some() {
                out += &format!("msgid_plural {:?}\n", english[1]);
                for (form, text) in translated.iter().enumerate() {
                    out += &format!("msgstr[{form}] {text:?}\n");
                }
            } else {
                out += &format!("msgstr {:?}\n", translated[0]);
            }
        }
        out
    }

    /// The accessors over built-in tables, with the Windows words.
    pub fn windows_rs(&self) -> String {
        self.tables_rs(Platform::Windows)
    }

    /// The same for the library of the macOS app, with the Mac's words and no
    /// markup to fill.
    pub fn mac_rs(&self) -> String {
        self.tables_rs(Platform::Mac)
    }

    fn tables_rs(&self, platform: Platform) -> String {
        let mut out = String::from(
            "// Generated from gui/strings. Do not edit.\nuse std::sync::atomic::{AtomicUsize, Ordering::Relaxed};\n\n\
             static LANGUAGE: AtomicUsize = AtomicUsize::new(0);\n\n\
             /// Takes a locale name such as `ro-RO`; an unknown one keeps English.\n\
             pub fn set_language(locale: &str) {\n    let code = locale.split(['-', '_']).next().unwrap_or_default();\n    let index = match code {\n",
        );
        for (index, language) in self.languages.iter().enumerate() {
            out += &format!("        {:?} => {index},\n", language.name);
        }
        out += "        _ => 0,\n    };\n    LANGUAGE.store(index, Relaxed);\n}\n";
        out += FILL;
        for (key, entry) in &self.entries {
            let mut arms = String::new();
            for (index, language) in self.languages.iter().enumerate() {
                let texts = entry.on(index, platform);
                let text = match &entry.plural {
                    None => format!("{:?}", texts[0]),
                    Some(n) => format!(
                        "{{ let n = {n}; [{}][{}] }}",
                        texts
                            .iter()
                            .map(|t| format!("{t:?}"))
                            .collect::<Vec<_>>()
                            .join(", "),
                        language.rust_rule
                    ),
                };
                let arm = if index + 1 == self.languages.len() {
                    "_".into()
                } else {
                    index.to_string()
                };
                arms += &format!("        {arm} => {text},\n");
            }
            let text = if self.languages.len() == 1 && entry.plural.is_none() {
                format!("{:?}", entry.on(0, platform)[0])
            } else {
                format!("match LANGUAGE.load(Relaxed) {{\n{arms}    }}")
            };
            out += &format!(
                "pub fn {}({}) -> String {{\n    {}\n}}\n",
                name(key),
                parameters(entry),
                filled(entry, &text)
            );
        }
        if platform == Platform::Windows {
            out += r##"
/// Fills every `$(key)` of XAML markup.
pub fn xaml(markup: &str) -> String {
    let mut parts = markup.split("$(");
    let mut out = parts.next().unwrap_or_default().to_string();
    for part in parts {
        let (key, rest) = part.split_once(')').unwrap_or((part, ""));
        let text = match key {
"##;
            for (key, _) in self.entries.iter().filter(|(_, e)| e.args.is_empty()) {
                out += &format!("            {key:?} => {}(),\n", name(key));
            }
            out += r##"            _ => format!("$({key})"),
        };
        for c in text.chars() {
            match c {
                '&' => out += "&amp;",
                '<' => out += "&lt;",
                '"' => out += "&quot;",
                _ => out.push(c),
            }
        }
        out += rest;
    }
    out
}
"##;
        }
        out + &self.engine_lookup()
    }

    /// The `engine.*` entries as one type, with the English text for command line and MCP.
    pub fn engine_rs(&self) -> String {
        let terms: Vec<_> = self
            .entries
            .iter()
            .filter(|(k, _)| k.starts_with("term."))
            .collect();
        let mut out = format!("// Generated from gui/strings. Do not edit.\n{FILL}\n#[derive(Clone, Copy, Debug, Eq, PartialEq)]\npub enum Term {{\n");
        for (key, _) in &terms {
            out += &format!("    {},\n", camel(&key[5..]));
        }
        out += "}\n\nimpl Term {\n    pub fn key(self) -> &'static str {\n        match self {\n";
        for (key, _) in &terms {
            out += &format!("            Term::{} => {key:?},\n", camel(&key[5..]));
        }
        out += "        }\n    }\n    pub fn text(self) -> &'static str {\n        match self {\n";
        for (key, entry) in &terms {
            out += &format!(
                "            Term::{} => {:?},\n",
                camel(&key[5..]),
                entry.texts[0].forms[0]
            );
        }
        out += "        }\n    }\n}\n\n#[derive(Clone, Debug, Eq, PartialEq)]\npub enum Message<'a> {\n";
        let (mut codes, mut arguments, mut texts) = (String::new(), String::new(), String::new());
        for (key, entry) in &self.entries {
            let Some(code) = key.strip_prefix("engine.") else {
                continue;
            };
            let variant = camel(code);
            let fields: Vec<_> = entry
                .args
                .iter()
                .map(|(a, k)| {
                    format!(
                        "{a}: {}",
                        match k {
                            Kind::Str => "&'a str",
                            Kind::Int => "u64",
                            Kind::Term => "Term",
                        }
                    )
                })
                .collect();
            let names: Vec<_> = entry.args.iter().map(|a| a.0.clone()).collect();
            let (declared, matched) = if fields.is_empty() {
                (String::new(), String::new())
            } else {
                (
                    format!(" {{ {} }}", fields.join(", ")),
                    format!(" {{ {} }}", names.join(", ")),
                )
            };
            out += &format!("    {variant}{declared},\n");
            codes += &format!("            Message::{variant} {{ .. }} => {code:?},\n");
            let sent: Vec<_> = entry
                .args
                .iter()
                .map(|(a, k)| match k {
                    Kind::Term => format!("({a:?}, {a}.key().to_string())"),
                    _ => format!("({a:?}, {a}.to_string())"),
                })
                .collect();
            arguments += &format!(
                "            Message::{variant}{matched} => vec![{}],\n",
                sent.join(", ")
            );
            let values: Vec<_> = entry
                .args
                .iter()
                .map(|(a, k)| match k {
                    Kind::Str => format!("({a:?}, {a})"),
                    Kind::Int => format!("({a:?}, &{a}.to_string())"),
                    Kind::Term => format!("({a:?}, {a}.text())"),
                })
                .collect();
            let english = entry.on(0, Platform::Windows);
            let english = match &entry.plural {
                None => format!("{:?}", english[0]),
                Some(n) => format!(
                    "if *{n} == 1 {{ {:?} }} else {{ {:?} }}",
                    english[0], english[1]
                ),
            };
            texts += &format!(
                "            Message::{variant}{matched} => fill({english}, &[{}]),\n",
                values.join(", ")
            );
        }
        out += &format!(
            "}}\n\nimpl Message<'_> {{\n    pub fn code(&self) -> &'static str {{\n        match self {{\n{codes}        }}\n    }}\n\
             \x20   /// Values by name, as an app looks them up.\n\
             \x20   pub fn args(&self) -> Vec<(&'static str, String)> {{\n        match self {{\n{arguments}        }}\n    }}\n\
             \x20   /// The English sentence.\n\
             \x20   pub fn text(&self) -> String {{\n        match self {{\n{texts}        }}\n    }}\n}}\n"
        );
        out
    }
}
