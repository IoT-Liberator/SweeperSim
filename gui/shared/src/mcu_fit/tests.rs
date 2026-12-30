// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::{
    board::Board,
    channels::SOURCES,
    mcu_diagram::{nodes, Hardware},
    mcu_readouts::Mcu,
    strings as s,
};
use sweepersim_engine::host::LiveRow;

/// Wider than the apps' fonts write on the average.
fn measure(text: &str, size: f64, _: Role) -> f64 {
    text.chars().count() as f64 * size * 0.58
}

/// The width of the drawing in the smallest window that shows it, for each app,
/// and the margin its boxes stand at: GTK hides it below a window 1090 wide,
/// WinUI is narrowest beside both columns at 1110, the Mac window stops at 1100.
const SMALLEST: [(&str, f64, f64, f64, Sizes); 3] = [
    ("GTK", 415., 455., 10., DRAWN),
    ("WinUI", 414., 430., 10., DRAWN),
    ("Mac", 434., 480., 0., MAC),
];

fn board() -> Board {
    let robot = crate::catalog::robot("roborock_s50").unwrap();
    robot.board.clone()
}

/// The longest texts and values: six-digit counts, both bumpers, every key.
fn longest(board: &Board, library: bool, gaps: bool) -> Vec<Node> {
    let live = LiveRow {
        sequence: 1,
        pulses: [999_999, 999_999],
        duty: [-1., -1.],
        bumper: 3,
        ..LiveRow::default()
    };
    let view = Mcu {
        board,
        core: None,
        lidar: true,
        bench: false,
        emulated: !library,
        motor: true,
        mcu_run: !library,
        linux_run: !library,
        file: None,
        live,
        row: None,
        registers: Vec::new(),
        counts: [999_999; SOURCES],
        traced: true,
        gaps,
        key_event: Some((0, 7)),
        lamp: Some(100.),
        line: None,
    };
    let hardware = Hardware {
        mcu_chip: Some("STM32F103".to_owned()),
        linux_chip: Some("Allwinner R16".to_owned()),
        ticks_per_turn: Some(262.),
        sample_hz: Some(50.),
        bumper_trigger: Some(0.0045),
    };
    nodes(&view, &hardware)
}

fn whole(text: &Fitted, room: f64, role: Role, at: &str) {
    assert!(text.size >= MAC.least.min(DRAWN.least), "{at}: {text:?}");
    for line in &text.lines {
        assert!(!line.contains('…'), "{at}: cut {text:?}");
        let wide = measure(line, text.size, role);
        assert!(wide <= room, "{at}: {wide} > {room} {text:?}");
    }
}

#[test]
fn nothing_leaves_its_place_in_the_smallest_window_of_each_app() {
    let board = board();
    for (app, width, height, margin, sizes) in SMALLEST {
        let columns = columns(width, margin);
        // At 414 the boxes and the chip are at their narrowest, a pixel short.
        assert!(columns.gap >= WIRE - 1., "{app}: {}", columns.gap);
        for (library, gaps) in [(true, false), (false, true)] {
            for node in longest(&board, library, gaps) {
                let at = format!("{app} {:?} library {library}", node.part);
                let high = box_height(height, 5);
                let room = columns.side - 16.;
                let (title, subtitle) = card(&node, columns.side, high, &sizes, &mut measure);
                whole(&title, room, Role::Title, &at);
                let subtitle = subtitle.unwrap_or_else(|| panic!("{at}: no second text"));
                whole(&subtitle, room, Role::Subtitle, &at);
                assert!(title.height() + subtitle.height() <= high, "{at}: too high");
                assert!(node.value.is_some(), "{at}");
                let (link, fitted) = wire(&node, "", columns.gap, &sizes, &mut measure);
                whole(&fitted, columns.gap, Role::Value, &at);
                if let Some(link) = link {
                    whole(&link, columns.gap, Role::Link, &at);
                }
            }
        }
        for (text, role) in [
            ("STM32F103".to_owned(), Role::Chip),
            (
                format!("{} · 72 MHz", s::settings_native_library()),
                Role::ChipLine,
            ),
            (format!("{} 18446744073", s::mcu_tick()), Role::ChipValue),
        ] {
            let fitted = on_chip(&text, columns.chip, role, &sizes, &mut measure);
            whole(&fitted, columns.chip - 12., role, app);
        }
    }
}

#[test]
fn a_text_gives_up_its_wording_then_one_line_then_size_then_its_end() {
    let words = ["262 pulses per turn · 50 Hz", "262/turn · 50 Hz"];
    let at = |room| fit(&words, None, room, 2, Role::Subtitle, &DRAWN, &mut measure);
    let said = |lines: &[&str], size| Fitted {
        lines: lines.iter().map(|&l| l.to_owned()).collect(),
        size,
    };
    assert_eq!(at(200.), said(&[words[0]], 12.));
    assert_eq!(at(120.), said(&[words[1]], 12.));
    assert_eq!(at(60.), said(&["262/turn", "50 Hz"], 12.));
    assert_eq!(at(45.), said(&["262/turn", "50 Hz"], 9.));
    assert!(at(30.).lines.iter().any(|l| l.ends_with('…')));
    let keys = fit(
        &["Start / Clean · Dock / Home · Spot"],
        Some("A · B · C"),
        66.,
        2,
        Role::Subtitle,
        &DRAWN,
        &mut measure,
    );
    assert_eq!(keys, said(&["A · B · C"], 12.));
}

#[test]
fn two_lines_part_what_belongs_apart() {
    let at = |words: &str, room| {
        let fitted = fit(&[words], None, room, 2, Role::Value, &DRAWN, &mut measure);
        fitted.lines
    };
    assert_eq!(at("Buttons A · B · C", 70.), ["Buttons", "A · B · C"]);
    assert_eq!(at("L 999999 / R 999999", 68.), ["L 999999", "R 999999"]);
    assert_eq!(at("≥ 999999 B", 68.), ["≥ 999999 B"]);
}
