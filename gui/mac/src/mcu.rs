// SPDX-License-Identifier: Apache-2.0
//! The MCU's screens: the card, the chosen peripheral, the newest transfers,
//! the wiring diagram and the two lists of registers.
use crate::{
    abi::{answer, text, Write},
    column,
};
use serde::Deserialize;
use serde_json::{json, Map, Value};
use std::{
    collections::BTreeMap,
    ffi::{c_char, c_void, CString},
};
use sweepersim_engine::host::{LiveRow, McuRow};
use sweepersim_gui_shared::{
    channels::{data, Row, Source},
    mcu_diagram::{self, Hardware, Node},
    mcu_fit::{self, Fitted, Role, MAC},
    mcu_readouts::{Line, Mcu},
    strings as s,
    transfers::Event,
};

pub const BENCH: u32 = 8;
pub const EMULATED: u32 = 16;
pub const MOTOR: u32 = 32;
pub const MCU_RUN: u32 = 64;
pub const LINUX_RUN: u32 = 128;
pub const TRACED: u32 = 512;
pub const GAPS: u32 = 1024;
const CHANNELS: usize = Source::ALL.len() + 1;

/// `sweepersim_words_mcu` of words.h.
#[repr(C)]
pub struct Input {
    part: *const c_char,
    selection: *const c_char,
    live: *const LiveRow,
    mcu: *const McuRow,
    facts_json: *const c_char,
    counts: *const u64,
    events: *const [u64; 4],
    events_len: u64,
    lamp_pct: f64,
    flags: u32,
    reserved: u32,
    width: f64,
    height: f64,
    measure: Option<Width>,
    measure_user: *mut c_void,
}

/// The app's measure of a text.
pub type Width = unsafe extern "C" fn(*mut c_void, *const c_char, f64, u32) -> f64;

/// What the app says of the run beside its rows.
#[derive(Deserialize, Default)]
#[serde(default)]
struct Facts {
    board: BTreeMap<String, String>,
    registers: BTreeMap<String, u64>,
    core: Option<String>,
    chip: Option<String>,
    linux_chip: Option<String>,
    file: Option<String>,
    line: Option<String>,
    /// What the diagram's chip says last.
    phase: String,
    ticks_per_turn: Option<f64>,
    sample_hz: Option<f64>,
    bumper_trigger: Option<f64>,
    /// The newest change of the panel keys: its tick and the keys held.
    key_event: Option<(u64, u64)>,
}

/// The run as the app tells it.
struct Run<'a> {
    facts: Facts,
    live: Option<&'a LiveRow>,
    mcu: Option<&'a McuRow>,
    counts: [u64; CHANNELS],
    lamp: Option<f64>,
    flags: u32,
    /// The diagram's size and the app's measure of its texts.
    frame: Option<Frame<'a>>,
}

struct Frame<'a> {
    width: f64,
    height: f64,
    measure: Box<mcu_fit::Measure<'a>>,
}

fn fitted(text: &Fitted) -> Value {
    json!({"lines": text.lines, "size": text.size})
}

fn row_of(selection: &str) -> Option<Row> {
    Row::all().into_iter().find(|row| match *row {
        Row::Peripheral(i) => data().peripherals[i].id == selection,
        Row::Channel(i) => data().channels[i].id == selection,
    })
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

fn worded(part: &str, selection: &str, run: Run, events: &[[u64; 4]]) -> Result<Value, String> {
    let has = |flag| run.flags & flag != 0;
    let board = run.facts.board.clone().into_iter().collect();
    let registers = run.facts.registers.iter();
    let view = Mcu {
        board: &board,
        core: run.facts.core.as_deref(),
        lidar: has(column::LIDAR),
        bench: has(BENCH),
        emulated: has(EMULATED),
        motor: has(MOTOR),
        mcu_run: has(MCU_RUN),
        linux_run: has(LINUX_RUN),
        file: run.facts.file.clone(),
        live: column::live_row(run.live, run.mcu),
        row: run.mcu.copied(),
        registers: registers.map(|(name, &x)| (name.as_str(), x)).collect(),
        counts: run.counts,
        traced: has(TRACED),
        gaps: has(GAPS),
        key_event: run.facts.key_event,
        lamp: run.lamp,
        line: run.facts.line.clone(),
    };
    let chosen = || row_of(selection).ok_or_else(|| format!("no row {selection}"));
    Ok(match part {
        "card" => {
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
        "detail" => lines(view.peripheral_detail(chosen()?)),
        "latest" => {
            let sources = chosen()?.sources();
            let events = events.iter().filter_map(|&[tick, channel, a, b]| {
                let source = Source::try_from(channel as usize).ok()?;
                if !sources.contains(&source) {
                    return None;
                }
                Some(Event(tick, source, a, b))
            });
            json!(view.latest(&sources, events.collect()))
        }
        "diagram" => {
            let hardware = Hardware {
                mcu_chip: run.facts.chip.clone(),
                linux_chip: run.facts.linux_chip.clone(),
                ticks_per_turn: run.facts.ticks_per_turn,
                sample_hz: run.facts.sample_hz,
                bumper_trigger: run.facts.bumper_trigger,
            };
            let drawn = mcu_diagram::nodes(&view, &hardware);
            let name = run.facts.chip.clone().unwrap_or_else(s::term_mcu);
            let fit = run
                .frame
                .map(|mut frame| laid_out(&view, &name, &drawn, &run.facts.phase, &mut frame));
            let (chip, each) = fit.map_or((None, Vec::new()), |(chip, each)| (Some(chip), each));
            let nodes = drawn.iter().enumerate().map(|(i, n)| {
                json!({"id": n.part.id(), "left": n.part.left(), "peripheral": n.part.peripheral(),
                    "title": n.title, "subtitle": n.subtitle, "link": n.link, "value": n.value,
                    "spoken": n.spoken, "fit": each.get(i)})
            });
            json!({"line": view.chip_line(), "values": lines(view.chip_values()), "fit": chip,
                "nodes": nodes.collect::<Vec<_>>()})
        }
        "dump" => json!(view.register_dump()),
        "registers" => json!(view.all_registers()),
        other => return Err(format!("no part {other}")),
    })
}

/// # Safety
/// The arguments are as words.h says.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_words_mcu_v1(
    input: *const Input,
    out: Option<Write>,
    user: *mut c_void,
) -> i32 {
    // SAFETY: NULL or as words.h says: `counts` holds 13 numbers, `events` `events_len` rows.
    unsafe {
        answer(out, user, || {
            let input = input.as_ref().ok_or("no input")?;
            let facts = text(input.facts_json);
            let mut counts = [0; CHANNELS];
            if !input.counts.is_null() {
                counts.copy_from_slice(std::slice::from_raw_parts(input.counts, CHANNELS));
            }
            let events = if input.events.is_null() {
                &[]
            } else {
                std::slice::from_raw_parts(input.events, input.events_len as usize)
            };
            let run = Run {
                facts: if facts.is_empty() {
                    Facts::default()
                } else {
                    serde_json::from_str(facts).map_err(|e| e.to_string())?
                },
                live: input.live.as_ref(),
                mcu: input.mcu.as_ref(),
                counts,
                lamp: (input.lamp_pct >= 0.).then_some(input.lamp_pct),
                flags: input.flags,
                frame: input.measure.map(|width| {
                    let user = input.measure_user;
                    let measure = move |words: &str, size: f64, role: Role| {
                        let words = CString::new(words).unwrap_or_default();
                        // SAFETY: the app's measure, as words.h says; the caller
                        // of this function vouches for it.
                        width(user, words.as_ptr(), size, role as u32)
                    };
                    Frame {
                        width: input.width,
                        height: input.height,
                        measure: Box::new(measure),
                    }
                }),
            };
            worded(text(input.part), text(input.selection), run, events)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The S50 alone, as its board names it, a sample told and a wheel count.
    fn run<'a>(live: &'a LiveRow, mcu: &'a McuRow) -> Run<'a> {
        let robot = sweepersim_gui_shared::catalog::robot("roborock_s50").unwrap();
        let board = [
            "mcu_core",
            "mcu_flash_kib",
            "mcu_ram_kib",
            "clock",
            "imu",
            "link",
            "link_dma",
        ];
        let mut counts = [0; CHANNELS];
        counts[Source::LinkRx as usize] = 12;
        counts[Source::LinkTx as usize] = 3;
        Run {
            facts: Facts {
                board: board
                    .iter()
                    .filter_map(|&k| Some((k.to_owned(), robot.board.get(k)?.to_owned())))
                    .collect(),
                registers: [("pc".to_owned(), 0x800_0000)].into(),
                ..Facts::default()
            },
            live: Some(live),
            mcu: Some(mcu),
            counts,
            lamp: None,
            flags: BENCH | EMULATED | MOTOR | MCU_RUN | TRACED,
            frame: None,
        }
    }

    #[test]
    fn an_mcu_alone_is_worded_from_its_rows() {
        let sensed = LiveRow {
            sequence: 1,
            ..LiveRow::default()
        };
        let (live, mcu) = (sensed, McuRow::default());
        let card = worded("card", "", run(&live, &mcu), &[]).unwrap();
        let rows = card["rows"].as_array().unwrap();
        let value = |id: &str| rows.iter().find(|row| row[0] == id).unwrap()[2].clone();
        assert_eq!(value("flash"), "256 KiB");
        assert_eq!(value("clock"), "72 MHz");
        assert_eq!(card["registers"][0], json!(["PC", "0x08000000"]));
        assert_eq!(card["counts"]["usart2_rx"], "12 B");
        let detail = worded("detail", "usart2", run(&live, &mcu), &[]).unwrap();
        assert_eq!(detail[0][1], "12 B");
        let spi = [[72_000, Source::Imu as u64, 0x75, 0xD1]];
        let latest = worded("latest", "spi2", run(&live, &mcu), &spi).unwrap();
        assert!(
            latest[0]
                .as_str()
                .unwrap()
                .ends_with("1.000 ms  SPI2       75 D1"),
            "{latest}"
        );
        let scan = [[72_000, Source::Scanner as u64, 0xAA, 22]];
        let latest = worded("latest", "scanner", run(&live, &mcu), &scan).unwrap();
        assert!(
            latest[0].as_str().unwrap().ends_with("ms  AA 22 B"),
            "{latest}"
        );
        let diagram = worded("diagram", "", run(&live, &mcu), &[]).unwrap();
        assert_eq!(diagram["nodes"][0]["value"], "12 B ↓ 3 B ↑");
        assert_eq!(diagram["line"], "Cortex-M3 · 72 MHz");
        assert!(diagram["nodes"][6]["value"].is_string(), "the wheel counts");
        assert!(diagram["nodes"][7]["value"].is_null(), "no body, no bumper");
        assert!(diagram["fit"].is_null(), "nothing to fit without a measure");
        let mut sized = run(&live, &mcu);
        sized.frame = Some(Frame {
            width: 434.,
            height: 480.,
            measure: Box::new(|text: &str, size: f64, _| text.len() as f64 * size * 0.5),
        });
        let diagram = worded("diagram", "", sized, &[]).unwrap();
        assert!(diagram["fit"]["chip"].as_f64().unwrap() >= 96.);
        assert_eq!(diagram["nodes"][0]["fit"]["value"]["lines"][0], "12 B ↓");
        let dump = worded("dump", "", run(&live, &mcu), &[]).unwrap();
        assert!(
            dump.as_str().unwrap().contains("PC            0x08000000"),
            "{dump}"
        );
    }
}
