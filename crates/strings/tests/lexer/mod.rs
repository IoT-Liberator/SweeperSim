// SPDX-License-Identifier: Apache-2.0
//! The string literals of Swift, Rust and XAML sources, without comments.

pub struct Literal {
    pub line: usize,
    /// The literal without its interpolations and placeholders.
    pub text: String,
    /// The code before it on its line.
    pub before: String,
    /// An attribute of markup that is shown.
    pub markup: bool,
}

/// Literals of Swift or Rust source; a Rust file's test module is left out.
pub fn code(source: &str, swift: bool) -> Vec<Literal> {
    // Tests stand at the end of a file; other modules may use what they read.
    let tests = [
        "#[cfg(test)]\nmod tests {",
        "#[cfg(test)]\npub(crate) mod tests {",
    ];
    let source = match tests.iter().find_map(|start| source.find(start)) {
        Some(at) if !swift => &source[..at],
        _ => source,
    };
    let chars: Vec<char> = source.chars().collect();
    let mut out = Vec::new();
    scan(&chars, &mut 0, swift, &mut out, false);
    out
}

fn line_of(chars: &[char], at: usize) -> (usize, String) {
    let start = chars[..at]
        .iter()
        .rposition(|&c| c == '\n')
        .map_or(0, |i| i + 1);
    let line = chars[..start].iter().filter(|&&c| c == '\n').count() + 1;
    (line, chars[start..at].iter().collect())
}

/// Reads code from `at`; inside an interpolation, up to its closing parenthesis.
fn scan(chars: &[char], at: &mut usize, swift: bool, out: &mut Vec<Literal>, inside: bool) {
    let next = |i: usize| chars.get(i).copied().unwrap_or('\0');
    let mut depth = 0;
    while *at < chars.len() {
        let c = chars[*at];
        match c {
            '/' if next(*at + 1) == '/' => {
                while *at < chars.len() && chars[*at] != '\n' {
                    *at += 1;
                }
                continue;
            }
            '/' if next(*at + 1) == '*' => {
                while *at < chars.len() && !(chars[*at] == '*' && next(*at + 1) == '/') {
                    *at += 1;
                }
                *at += 1;
            }
            '(' => depth += 1,
            ')' if inside && depth == 0 => return,
            ')' => depth -= 1,
            // A Rust character, not a lifetime.
            '\'' if !swift && next(*at + 1) == '\\' => {
                *at += 2;
                while *at < chars.len() && chars[*at] != '\'' {
                    *at += 1;
                }
            }
            '\'' if !swift && next(*at + 2) == '\'' => *at += 2,
            '"' => string(chars, at, swift, out),
            _ => {}
        }
        *at += 1;
    }
}

/// Reads the string that starts at `at` and leaves `at` on its last quote.
fn string(chars: &[char], at: &mut usize, swift: bool, out: &mut Vec<Literal>) {
    let next = |i: usize| chars.get(i).copied().unwrap_or('\0');
    let start = *at;
    let (line, before) = line_of(chars, start);
    let mut hashes = 0;
    while start > hashes && chars[start - 1 - hashes] == '#' {
        hashes += 1;
    }
    let raw = !swift && start > hashes && chars[start - 1 - hashes] == 'r';
    let triple = swift && next(start + 1) == '"' && next(start + 2) == '"';
    let quotes = if triple { 3 } else { 1 };
    *at += quotes;
    let mut text = String::new();
    while *at < chars.len() {
        let c = chars[*at];
        if c == '"'
            && (0..quotes).all(|i| next(*at + i) == '"')
            && (0..hashes).all(|i| next(*at + quotes + i) == '#')
        {
            *at += quotes - 1 + hashes;
            break;
        }
        if c == '\\' && !raw {
            if swift && next(*at + 1) == '(' {
                *at += 2;
                scan(chars, at, swift, out, true);
                text.push(' ');
            } else {
                *at += 1;
                text.push(if next(*at) == '"' { '"' } else { ' ' });
            }
        } else if c == '{' && !swift && next(*at + 1) != '{' {
            while *at < chars.len() && chars[*at] != '}' && chars[*at] != '"' {
                *at += 1;
            }
            text.push(' ');
            if chars.get(*at) == Some(&'}') {
                *at += 1;
            }
            continue;
        } else {
            text.push(c);
        }
        *at += 1;
    }
    out.push(Literal {
        line,
        text,
        before,
        markup: false,
    });
}

/// The shown attributes of XAML that are not `$(key)`.
pub fn markup(source: &str) -> Vec<Literal> {
    const SHOWN: [&str; 7] = [
        "Text",
        "Content",
        "Header",
        "ToolTipService.ToolTip",
        "AutomationProperties.Name",
        "PlaceholderText",
        "Title",
    ];
    let mut out = Vec::new();
    for (index, line) in source.lines().enumerate() {
        for name in SHOWN {
            let attribute = format!(" {name}=\"");
            for value in line.split(&attribute).skip(1) {
                let text = value.split('"').next().unwrap_or_default();
                let mut rest = text.to_string();
                while let Some(at) = rest.find("$(") {
                    let end = rest[at..].find(')').map_or(rest.len(), |e| at + e + 1);
                    rest.replace_range(at..end, "");
                }
                // Key names, shortcuts to be filled in and file types in parentheses are not translated.
                for start in ["(Ctrl+", "(Alt+", "(F", "(Space)", "(Esc)", "(.dll)", "(%"] {
                    if let Some(at) = rest.find(start) {
                        let end = rest[at..].find(')').map_or(rest.len(), |e| at + e + 1);
                        rest.replace_range(at..end, "");
                    }
                }
                // Markup extensions, glyphs and units are not text.
                if !rest.starts_with('{')
                    && !rest.starts_with("&#")
                    && rest.chars().filter(|c| c.is_alphabetic()).count() > 2
                {
                    out.push(Literal {
                        line: index + 1,
                        text: text.into(),
                        before: String::new(),
                        markup: true,
                    });
                }
            }
        }
    }
    out
}
