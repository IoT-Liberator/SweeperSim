// SPDX-License-Identifier: Apache-2.0
//! What a run holds, as it holds it, for an app that copies rows out of it and
//! words nothing from it here.
use super::Session;
use crate::{
    channels::Source,
    consoles::{Console, Since},
    transfers::Event,
};
use std::path::Path;
use sweepersim_engine::{
    host::{McuRow, ProgressRow, TruthRow, ValueRow},
    view::Electrical,
};

impl Session {
    /// The newest true place; its `sequence` is 0 before one is told.
    pub fn truth(&self) -> &TruthRow {
        &self.truth
    }

    /// The MCU alone; its `tick_hz` is 0 in any other run.
    pub fn mcu(&self) -> &McuRow {
        &self.mcu
    }

    /// The registers of the MCU alone.
    pub fn registers(&self) -> &[ValueRow] {
        &self.registers
    }

    /// What the engine and the chips count.
    pub fn counters(&self) -> &[ValueRow] {
        &self.counters
    }

    pub fn progress(&self) -> ProgressRow {
        self.progress
    }

    /// A step has been asked and is not over.
    pub fn step_under_way(&self) -> bool {
        self.stepping || self.under_way > 0
    }

    /// The spans of the MCU's ticks that hold no transfers, the last open while
    /// it goes on, and how often they have changed.
    pub fn gaps(&self) -> (&[(u64, Option<u64>)], u64) {
        (&self.transfers.gaps, self.transfers.gap_revision)
    }

    /// The newest `most` transfers of `source` up to `tick`, oldest first, and
    /// how many are kept up to it.
    pub fn transfers_upto(
        &self,
        source: Source,
        tick: u64,
        most: usize,
    ) -> (u64, impl Iterator<Item = Event> + '_) {
        let upto = self.transfers.upto(source, tick);
        let newest = upto - upto.min(most)..upto;
        (
            upto as u64,
            newest.map(move |i| self.transfers.of(source, i)),
        )
    }

    /// The electrical channels, where the run records them; they come as
    /// [`electrical`](Self::electrical) follows the recording.
    pub fn electrical_record(&self) -> Option<&Electrical> {
        self.capture.power.then_some(&self.power.latest)
    }

    /// The run's telemetry file, where it has one.
    pub fn recording_file(&self) -> Option<&Path> {
        Some(self.capture.path.as_path()).filter(|path| !path.as_os_str().is_empty())
    }

    /// Physics samples, and rows of everything else told, that were lost.
    pub fn lost(&self) -> (u64, u64) {
        (self.samples_lost, self.events_lost)
    }

    /// Read the point cloud or leave it, as the window shows it or not.
    pub fn show_cloud(&self, on: bool) {
        self.cloud.show(on);
    }

    /// Changes exactly when [`console_since`](Self::console_since) would.
    pub fn console_mark(&self, linux: bool) -> (u64, usize) {
        self.console_of(linux).mark()
    }

    /// What the console has beyond its first `after` lines.
    pub fn console_since(&self, linux: bool, after: u64) -> Since {
        self.console_of(linux).since(after)
    }

    fn console_of(&self, linux: bool) -> &Console {
        if linux {
            &self.consoles.linux
        } else {
            &self.consoles.stm
        }
    }
}
