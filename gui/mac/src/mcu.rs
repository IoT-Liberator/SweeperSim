// SPDX-License-Identifier: Apache-2.0
//! The MCU's screens: the card, the chosen peripheral, the newest transfers,
//! the wiring diagram and the two lists of registers.
use crate::{column::live_row, taken::Taken};
use serde::Deserialize;
use serde_json::{json, Map, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void, CString},
};
use sweepersim_gui_shared::{
    board::Board,
    channels::{data, Row},
    mcu_diagram::{self, Hardware, Node},
    mcu_fit::{self, Fitted, Role, MAC},
    mcu_readouts::{Line, Mcu},
    strings as s,
};

/// The app's measure of a text.
pub type Width = unsafe extern "C" fn(*mut c_void, *const c_char, f64, u32) -> f64;

/// What the window knows of the run and the robot beside what the run told.
#[derive(Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
pub struct Ask {
    /// The run the window shows, 0 for none.
    pub run: u64,
    /// The chosen row: a channel's or peripheral's id.
    pub selection: String,
    /// The window says the run goes on, which it does from its start on.
    pub running: bool,
    pub lidar: bool,
    /// The MCU alone is chosen.
    pub bench: bool,
    /// The MCU is emulated from a flash image.
    pub emulated: bool,
    /// The robot has a motor controller of its own.
    pub motor: bool,
    /// A board runs, with an MCU.
    pub has_board: bool,
    /// The names of the robot's board.
    pub board: BTreeMap<String, String>,
    pub core: Option<String>,
    pub chip: Option<String>,
    pub linux_chip: Option<String>,
    /// The name of the MCU firmware's file.
    pub file: Option<String>,
    /// The last line of the MCU's console.
    pub line: Option<String>,
    pub ticks_per_turn: Option<f64>,
    pub sample_hz: Option<f64>,
    pub bumper_trigger: Option<f64>,
    /// The diagram's size.
    pub width: f64,
    pub height: f64,
}

/// A part of the MCU's screens.
#[derive(Clone, Copy, PartialEq)]
pub enum Part {
    Card,
    Detail,
    Latest,
    Diagram,
    /// The details window's registers.
    Dump,
    /// All of them.
    Registers,
}

impl Ask {
    /// The row asked about.
    pub fn row(&self) -> Option<Row> {
        Row::all().into_iter().find(|row| match *row {
            Row::Peripheral(i) => data().peripherals[i].id == self.selection,
            Row::Channel(i) => data().channels[i].id == self.selection,
        })
    }
}

pub struct Frame<'a> {
    width: f64,
    height: f64,
    measure: Box<mcu_fit::Measure<'a>>,
}

impl<'a> Frame<'a> {
    /// The frame of `ask`, with the app's measure.
    ///
    /// # Safety
    /// `width` takes `user`, a NUL-terminated text, a size and a role, and does
    /// not unwind, for as long as the frame is.
    pub unsafe fn of(ask: &Ask, width: Width, user: *mut c_void) -> Self {
        let measure = move |words: &str, size: f64, role: Role| {
            let words = CString::new(words).unwrap_or_default();
            // SAFETY: the app's measure, as this function's caller promised.
            unsafe { width(user, words.as_ptr(), size, role as u32) }
        };
        Self {
            width: ask.width,
            height: ask.height,
            measure: Box::new(measure),
        }
    }
}

fn fitted(text: &Fitted) -> Value {
    json!({"lines": text.lines, "size": text.size})
}

fn lines(rows: Vec<Line>) -> Value {
    json!(rows)
}

/// The diagram's texts fitted to `frame`: what each node's box and wire and
/// the chip say.
fn laid_out(
    view: &Mcu,
    chip_name: &str,
    nodes: &[Node],
    phase: &str,
    frame: &mut Frame,
) -> (Value, Vec<Value>) {
    let measure = &mut *frame.measure;
    let columns = mcu_fit::columns(frame.width, 0.);
    let rows = |left| {
        nodes
            .iter()
            .filter(|n| n.part.left() == left)
            .count()
            .max(1)
    };
    let each = nodes
        .iter()
        .map(|node| {
            let rows = rows(node.part.left());
            let high = mcu_fit::box_height(frame.height, rows);
            let (title, subtitle) = mcu_fit::card(node, columns.side, high, &MAC, measure);
            let none = s::sensor_value_no_signal();
            let (link, value) = mcu_fit::wire(node, &none, columns.gap, &MAC, measure);
            json!({"height": high, "title": fitted(&title),
                "subtitle": subtitle.as_ref().map(fitted),
                "link": link.as_ref().map(fitted), "value": fitted(&value)})
        })
        .collect();
    let mut on_chip =
        |text: &str, role| fitted(&mcu_fit::on_chip(text, columns.chip, role, &MAC, measure));
    let values: Vec<_> = view
        .chip_values()
        .into_iter()
        .map(|(name, value)| {
            let value = value.unwrap_or_else(s::sensor_value_no_signal);
            on_chip(&format!("{name} {value}"), Role::ChipValue)
        })
        .collect();
    let chip = json!({"side": columns.side, "chip": columns.chip,
        "name": on_chip(chip_name, Role::Chip),
        "line": on_chip(&view.chip_line(), Role::ChipLine),
        "values": values, "phase": on_chip(phase, Role::Phase)});
    (chip, each)
}

pub fn worded(part: Part, ask: &Ask, taken: &Taken, frame: Option<Frame>) -> Result<Value, String> {
    let board: Board = ask.board.clone().into_iter().collect();
    // The parts that show the run's values as it goes: not the transfers or the
    // registers, and the MCU alone has its own row.
    let sensed = matches!(part, Part::Card | Part::Detail | Part::Diagram);
    let live = taken.live.as_ref();
    let live = live.filter(|_| sensed && taken.running && !taken.bench);
    let mcu = taken.mcu.as_ref().filter(|_| ask.bench);
    let counted = matches!(part, Part::Card | Part::Detail | Part::Diagram);
    let registers = taken.registers.iter().filter(|_| ask.bench);
    let view = Mcu {
        board: &board,
        core: ask.core.as_deref(),
        lidar: ask.lidar,
        bench: ask.bench,
        emulated: ask.emulated,
        motor: ask.motor,
        mcu_run: ask.has_board,
        linux_run: ask.has_board && !ask.bench,
        file: ask.file.clone().filter(|_| part == Part::Card),
        live: live_row(live, mcu),
        row: mcu.copied(),
        registers: registers.map(|(name, &x)| (name.as_str(), x)).collect(),
        counts: if counted {
            taken.counts
        } else {
            Default::default()
        },
        traced: part != Part::Latest && (ask.running || taken.counts.iter().any(|&n| n > 0)),
        gaps: taken.gaps,
        key_event: taken.key_event.filter(|_| counted),
        lamp: taken.lamp.filter(|_| counted),
        line: ask.line.clone().filter(|_| part == Part::Detail),
    };
    let chosen = || ask.row().ok_or_else(|| format!("no row {}", ask.selection));
    Ok(match part {
        Part::Card => {
            let rows = view.processor().into_iter();
            let counts: Map<String, Value> = Row::all()
                .into_iter()
                .filter_map(|row| {
                    let value = view.listed_value(row);
                    match row {
                        Row::Channel(i) => Some((data().channels[i].id.clone(), json!(value))),
                        // A peripheral's line has a value only where it says one.
                        Row::Peripheral(i) => value
                            .filter(|value| !value.is_empty())
                            .map(|value| (data().peripherals[i].id.clone(), json!(value))),
                    }
                })
                .collect();
            json!({
                "title": view.processor_title(),
                "rows": rows.map(|(id, (name, value))| json!([id, name, value])).collect::<Vec<_>>(),
                "registers": view.cpu_registers().map(lines),
                "counts": counts,
            })
        }
        Part::Detail => lines(view.peripheral_detail(chosen()?)),
        Part::Latest => {
            let sources = chosen()?.sources();
            json!(view.latest(&sources, taken.events.clone()))
        }
        Part::Diagram => {
            let hardware = Hardware {
                mcu_chip: ask.chip.clone(),
                linux_chip: ask.linux_chip.clone(),
                ticks_per_turn: ask.ticks_per_turn,
                sample_hz: ask.sample_hz,
                bumper_trigger: ask.bumper_trigger,
            };
            let drawn = mcu_diagram::nodes(&view, &hardware);
            let name = ask.chip.clone().unwrap_or_else(s::term_mcu);
            let phase = if ask.bench {
                s::mcu_alone()
            } else {
                s::mcu_in_step()
            };
            let fit = frame.map(|mut frame| laid_out(&view, &name, &drawn, &phase, &mut frame));
            let (chip, each) = fit.map_or((None, Vec::new()), |(chip, each)| (Some(chip), each));
            let nodes = drawn.iter().enumerate().map(|(i, n)| {
                json!({"id": n.part.id(), "left": n.part.left(), "peripheral": n.part.peripheral(),
                    "title": n.title, "subtitle": n.subtitle, "link": n.link, "value": n.value,
                    "spoken": n.spoken, "fit": each.get(i)})
            });
            json!({"line": view.chip_line(), "values": lines(view.chip_values()), "fit": chip,
                "nodes": nodes.collect::<Vec<_>>()})
        }
        Part::Dump => json!(view.register_dump()),
        Part::Registers => json!(view.all_registers()),
    })
}
