// SPDX-License-Identifier: Apache-2.0
//! What the words take from the run the window shows: nothing before the first
//! one, and only what a request asks for of the rows that are many.
use std::collections::BTreeMap;
use sweepersim_engine::{
    host::{LiveRow, McuRow, PhysicsRow, TruthRow},
    view::Electrical,
};
use sweepersim_gui_shared::{
    channels::{Row, Source},
    mcu_readouts::LATEST,
    transfers::Event,
    Session,
};

/// The channel numbers, 0 for none included.
pub const CHANNELS: usize = Source::ALL.len() + 1;

#[derive(Default)]
pub struct Taken<'a> {
    pub running: bool,
    /// The run is the MCU alone.
    pub bench: bool,
    /// The newest row, once one is told.
    pub live: Option<LiveRow>,
    /// The row of the MCU alone, once it has told one.
    pub mcu: Option<McuRow>,
    pub truth: TruthRow,
    /// The registers of the MCU alone by the engine's names.
    pub registers: BTreeMap<String, u64>,
    /// Transfers of each channel since the start, by its number.
    pub counts: [u64; CHANNELS],
    /// Some of the run was not recorded.
    pub gaps: bool,
    pub lamp: Option<f64>,
    /// The newest change of the panel keys: its tick and the keys held.
    pub key_event: Option<(u64, u64)>,
    /// The newest transfers of the channels of the row asked about.
    pub events: Vec<Event>,
    /// The physics steps held, those lost and the other rows lost.
    pub samples: u64,
    pub lost: u64,
    pub events_lost: u64,
    /// The newest physics step at or before the tick asked for.
    pub physics: Option<PhysicsRow>,
    pub electrical: Option<&'a Electrical>,
}

/// The text of a row's name, which a zero byte ends.
fn name(field: &[u8]) -> String {
    let text = field.split(|&b| b == 0).next().unwrap_or_default();
    String::from_utf8_lossy(text).into_owned()
}

impl<'a> Taken<'a> {
    /// `row`: whose newest transfers are read; `tick`: where the physics
    /// stands.
    pub fn of(run: Option<&'a Session>, row: Option<Row>, tick: Option<u64>) -> Self {
        let Some(run) = run else {
            return Self::default();
        };
        let bench = run.config.bench();
        let mut counts = [0; CHANNELS];
        for source in Source::ALL {
            counts[source as usize] = run.transferred(source);
        }
        let registers = run.registers().iter();
        // In the order of the channels' numbers, as transfers of one tick
        // are listed.
        let mut sources = row.map(Row::sources).unwrap_or_default();
        sources.sort_by_key(|&source| source as usize);
        let events = sources
            .into_iter()
            .flat_map(|source| run.transfers_upto(source, u64::MAX, LATEST).1)
            .collect();
        let key = run.transfers_upto(Source::Keys, u64::MAX, 1).1.last();
        let stats = run.motion.stats();
        let (lost, events_lost) = run.lost();
        Self {
            running: run.running(),
            bench,
            live: Some(run.live).filter(|live| live.sequence > 0),
            mcu: Some(*run.mcu()).filter(|mcu| bench && mcu.tick_hz != 0),
            truth: *run.truth(),
            registers: registers.map(|r| (name(&r.name), r.value)).collect(),
            counts,
            gaps: !run.gaps().0.is_empty(),
            lamp: run.lamp(),
            key_event: key.map(|event| (event.0, event.2)),
            events,
            samples: stats.count.into(),
            lost: lost.saturating_add(stats.dropped),
            events_lost,
            physics: tick
                .filter(|_| stats.count > 0)
                .map(|tick| run.motion.cursor(tick)),
            electrical: run.electrical_record(),
        }
    }
}
