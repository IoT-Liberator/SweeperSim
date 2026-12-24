// SPDX-License-Identifier: Apache-2.0
//! The robots: one class for each model. A class puts the model's body in a
//! room, starts the engines that run its firmware and carries values between
//! the two. A session opens one by the board its description names and drives
//! it through [`Robot`].

mod custom;
mod library;
mod mijia_g1;
mod roborock_s50;
mod roborock_s6_pure;
mod switchbot_k10_plus;
#[cfg(test)]
mod tests;

pub(crate) use library::{clock as library_clock, Setup};

use crate::{
    s50_board::{Inspected, Query},
    session::{Clock, Event, FaultSpec, Observation, VirtualTime},
};

/// What happened, each event with its moment.
pub(crate) type Events = Vec<(VirtualTime, Event)>;

/// A robot that runs. It is made on the thread that drives it and stays there.
/// All times but those of events are the simulator's ticks.
pub(crate) trait Robot {
    fn now(&self) -> u64;
    /// The step in which this robot is driven: inputs land and runs end on it.
    fn step(&self) -> u64;
    /// Go on by one step of its own.
    fn advance(&mut self, events: &mut Events) -> Result<(), String>;
    /// Hold `button` from now for `ticks`; when it is let go.
    fn press(&mut self, button: &str, ticks: u64) -> Result<u64, String>;
    /// A fault or a hand, or with `ending` the end of one that had a duration.
    fn fault(&mut self, spec: &FaultSpec, ending: bool) -> Result<(), String>;
    /// Whether observers are due a look at this moment.
    fn observable(&self) -> bool;
    /// The values of the board and of the processors' link that changed since
    /// the last call.
    fn changed_signals(&mut self) -> Vec<(String, f64)>;
    fn observation(&self) -> Observation;
    fn clock(&self) -> Clock;
    fn counters(&self) -> Vec<(String, u64)>;
    fn trace(&mut self, on: bool);
    /// Read an emulated processor without changing it.
    fn inspect(&mut self, query: Query) -> Result<Inspected, String>;
    /// The run is over: what was still under way.
    fn close(&mut self, events: &mut Events);
}

/// The class of the board that `setup`'s description names, opened. A board
/// that no class knows gets the plain class of firmware libraries.
pub(crate) fn open(setup: Setup) -> Result<Box<dyn Robot>, String> {
    match setup.graph.robot.board.as_deref() {
        Some(roborock_s50::BOARD) => roborock_s50::open(setup),
        Some(roborock_s6_pure::BOARD) => roborock_s6_pure::open(setup),
        Some(mijia_g1::BOARD) => mijia_g1::open(setup),
        _ => custom::open(setup),
    }
}
