// SPDX-License-Identifier: Apache-2.0
//! How the texts of the MCU's wiring diagram fit where they stand, the same in
//! every app. A text that does not fit gives up, in this order: its longer
//! wording for a shorter one, one line for two, its size down to a readable
//! limit, and at last its end for an ellipsis. Before that, a box too narrow
//! for any wording takes one that says less.
use crate::mcu_diagram::Node;

/// What a text of the diagram is, for the font an app writes it in.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    Title,
    Subtitle,
    Link,
    Value,
    Chip,
    ChipLine,
    ChipValue,
    Phase,
}

/// The sizes an app writes the diagram in, by role, and the smallest it may.
#[derive(Clone, Copy)]
pub struct Sizes {
    pub title: f64,
    pub subtitle: f64,
    pub link: f64,
    pub value: f64,
    pub chip: f64,
    pub chip_line: f64,
    pub chip_value: f64,
    pub phase: f64,
    pub least: f64,
}

/// Those of the drawing the Linux and Windows apps share.
pub const DRAWN: Sizes = Sizes {
    title: 12.,
    subtitle: 12.,
    link: 12.,
    value: 12.,
    chip: 16.,
    chip_line: 12.,
    chip_value: 12.,
    phase: 12.,
    least: 9.,
};

/// Those of the Mac app, whose captions are smaller.
pub const MAC: Sizes = Sizes {
    title: 12.,
    subtitle: 10.,
    link: 10.,
    value: 10.,
    chip: 15.,
    chip_line: 10.,
    chip_value: 11.,
    phase: 10.,
    least: 9.,
};

impl Sizes {
    fn of(&self, role: Role) -> f64 {
        match role {
            Role::Title => self.title,
            Role::Subtitle => self.subtitle,
            Role::Link => self.link,
            Role::Value => self.value,
            Role::Chip => self.chip,
            Role::ChipLine => self.chip_line,
            Role::ChipValue => self.chip_value,
            Role::Phase => self.phase,
        }
    }
}

/// The advance width of a line of text of one role at one size.
pub type Measure<'a> = dyn FnMut(&str, f64, Role) -> f64 + 'a;

/// A text as it is written: its lines and their size.
#[derive(Clone, PartialEq, Debug)]
pub struct Fitted {
    pub lines: Vec<String>,
    pub size: f64,
}

impl Fitted {
    pub fn line_height(&self) -> f64 {
        self.size + 3.
    }
    pub fn height(&self) -> f64 {
        self.line_height() * self.lines.len() as f64
    }
}

/// The widths of the diagram's columns.
pub struct Columns {
    /// An outer box.
    pub side: f64,
    pub chip: f64,
    /// A wire, between a box and the chip.
    pub gap: f64,
}

/// What a wire needs for its values.
const WIRE: f64 = 72.;
/// The narrowest the outer boxes and the chip become for it.
const LEAST_SIDE: f64 = 78.;
const LEAST_CHIP: f64 = 96.;

/// The columns of a diagram `width` wide whose boxes stand `margin` from its
/// edges. The boxes and the chip give up width before the wires lose theirs.
pub fn columns(width: f64, margin: f64) -> Columns {
    let mut chip = (width * 0.29).clamp(106., 204.);
    let mut side = (width * 0.22).clamp(86., 155.);
    let gap = |side: f64, chip: f64| (width - chip) * 0.5 - side - margin;
    side -= (WIRE - gap(side, chip)).clamp(0., side - LEAST_SIDE);
    chip -= (2. * (WIRE - gap(side, chip))).clamp(0., chip - LEAST_CHIP);
    Columns {
        side,
        chip,
        gap: gap(side, chip),
    }
}

/// The height of a box where `rows` of them share `height`.
pub fn box_height(height: f64, rows: usize) -> f64 {
    ((height - 24.) / rows as f64 * 0.77).min(76.)
}

/// `words` on at most `lines` lines no wider than `room`; none where they do
/// not fit. Two lines break after a separator where one serves.
fn wrapped(
    words: &str,
    room: f64,
    lines: usize,
    width: &mut dyn FnMut(&str) -> f64,
) -> Option<Vec<String>> {
    if width(words) <= room {
        return Some(vec![words.to_owned()]);
    }
    if lines < 2 {
        return None;
    }
    let tokens: Vec<_> = words.split_whitespace().collect();
    let mut best: Option<((u8, i64), Vec<String>)> = None;
    for at in 1..tokens.len() {
        let (mut first, mut then) = (&tokens[..at], &tokens[at..]);
        let rank = match (first.last(), then.first()) {
            (Some(&"·"), _) | (_, Some(&"·")) | (Some(&"↓"), _) => 2,
            (Some(&"/"), _) | (_, Some(&"/")) => 1,
            _ => 0,
        };
        // Not between the letters of a list, nor between a number and its sign
        // or unit.
        let unit = matches!(then.first(), Some(&"B" | &"%" | &"mm" | &"MHz" | &"Hz"));
        if first.last() == Some(&"≥") || unit || in_letters(&tokens, at) {
            continue;
        }
        // The dot between two things is not needed between two lines, nor the
        // slash between two counts.
        first = first.strip_suffix(&["·"]).unwrap_or(first);
        then = then.strip_prefix(&["·"]).unwrap_or(then);
        if words.starts_with("L ") {
            first = first.strip_suffix(&["/"]).unwrap_or(first);
            then = then.strip_prefix(&["/"]).unwrap_or(then);
        }
        // An arrow or a slash stays with what stands before it.
        if matches!(then.first(), Some(&"↓" | &"↑" | &"/")) || first.is_empty() || then.is_empty()
        {
            continue;
        }
        let pair = [first.join(" "), then.join(" ")];
        let wider = width(&pair[0]).max(width(&pair[1]));
        let score = (rank, -(wider as i64));
        if wider <= room && best.as_ref().is_none_or(|(had, _)| score > *had) {
            best = Some((score, pair.into()));
        }
    }
    best.map(|(_, lines)| lines)
}

/// Whether a break before `tokens[at]` parts a list such as "A · B · C".
fn in_letters(tokens: &[&str], at: usize) -> bool {
    let letter = |i: Option<usize>| {
        let token = i.and_then(|i| tokens.get(i));
        token.is_some_and(|t| t.chars().count() == 1 && t.chars().all(char::is_alphabetic))
    };
    let dot = |i: usize| tokens.get(i) == Some(&"·");
    dot(at) && letter(at.checked_sub(1)) && letter(Some(at + 1))
        || at > 0 && dot(at - 1) && letter(at.checked_sub(2)) && letter(Some(at))
}

/// `words` cut to `room`, with an ellipsis where something is gone.
fn cut(words: &str, room: f64, width: &mut dyn FnMut(&str) -> f64) -> String {
    if width(words) <= room {
        return words.to_owned();
    }
    let mut kept: Vec<char> = words.chars().collect();
    loop {
        kept.pop();
        let text = format!("{}…", kept.iter().collect::<String>().trim_end());
        if kept.is_empty() || width(&text) <= room {
            return text;
        }
    }
}

/// `words` for good: as many whole words as the first of two lines holds and
/// the rest cut, or all cut to one line.
fn elided(words: &str, room: f64, lines: usize, width: &mut dyn FnMut(&str) -> f64) -> Vec<String> {
    let tokens: Vec<_> = words.split_whitespace().collect();
    let held = (1..tokens.len())
        .rev()
        .find(|&at| width(&tokens[..at].join(" ")) <= room);
    match held.filter(|_| lines > 1) {
        Some(at) => vec![
            tokens[..at].join(" "),
            cut(&tokens[at..].join(" "), room, width),
        ],
        None => vec![cut(words, room, width)],
    }
}

/// The text `wordings` say, the longest first, in `room` and at most `lines`
/// lines; `less` says less and serves where none of them can be read.
pub fn fit(
    wordings: &[&str],
    less: Option<&str>,
    room: f64,
    lines: usize,
    role: Role,
    sizes: &Sizes,
    measure: &mut Measure,
) -> Fitted {
    let base = sizes.of(role);
    let least = sizes.least.min(base);
    for words in [Some(wordings), less.as_ref().map(std::slice::from_ref)]
        .into_iter()
        .flatten()
    {
        let mut size = base;
        loop {
            let width = &mut |text: &str| measure(text, size, role);
            for lines in 1..=lines {
                let found = words.iter().find_map(|w| wrapped(w, room, lines, width));
                if let Some(lines) = found {
                    return Fitted { lines, size };
                }
            }
            if size <= least {
                break;
            }
            size = (size - 1.).max(least);
        }
    }
    let shortest = less.or(wordings.last().copied()).unwrap_or_default();
    let width = &mut |text: &str| measure(text, least, role);
    Fitted {
        lines: elided(shortest, room, lines, width),
        size: least,
    }
}

/// The texts of a part's box, `side` wide and `height` high.
pub fn card(
    node: &Node,
    side: f64,
    height: f64,
    sizes: &Sizes,
    measure: &mut Measure,
) -> (Fitted, Option<Fitted>) {
    let room = side - 16.;
    let all = |first: &str, short: &[String]| {
        let mut all = vec![first.to_owned()];
        all.extend_from_slice(short);
        all
    };
    let mut say = |words: Vec<String>, less: &Option<String>, lines, role| {
        let words: Vec<_> = words.iter().map(String::as_str).collect();
        fit(&words, less.as_deref(), room, lines, role, sizes, measure)
    };
    let two = height >= 2. * (sizes.title + 3.) + sizes.subtitle + 3.;
    let title = say(
        all(&node.title, &node.title_short),
        &node.title_least,
        1 + usize::from(two),
        Role::Title,
    );
    let left = (height - 4. - title.height()) / (sizes.subtitle + 3.);
    let lines = (left.max(0.) as usize).min(2);
    let subtitle = (lines > 0 && !node.subtitle.is_empty()).then(|| {
        let words = all(&node.subtitle, &node.subtitle_short);
        say(words, &node.subtitle_least, lines, Role::Subtitle)
    });
    (title, subtitle)
}

/// The texts above a wire `gap` wide: the line's kind and its value, which is
/// "none told" where the node has none. A value that needs two lines takes the
/// kind's place.
pub fn wire(
    node: &Node,
    none: &str,
    gap: f64,
    sizes: &Sizes,
    measure: &mut Measure,
) -> (Option<Fitted>, Fitted) {
    let room = gap - 4.;
    let link = node.link.as_str();
    let mut words = vec![node.value.as_deref().unwrap_or(none)];
    words.extend(node.value_short.iter().map(String::as_str));
    let value = fit(&words, None, room, 2, Role::Value, sizes, measure);
    let link = (value.lines.len() == 1 && !link.is_empty())
        .then(|| fit(&[link], None, room, 1, Role::Link, sizes, measure));
    (link, value)
}

/// A text on the chip, `chip` wide.
pub fn on_chip(text: &str, chip: f64, role: Role, sizes: &Sizes, measure: &mut Measure) -> Fitted {
    let lines = if role == Role::Chip { 1 } else { 2 };
    fit(&[text], None, chip - 12., lines, role, sizes, measure)
}

#[cfg(test)]
mod tests;
