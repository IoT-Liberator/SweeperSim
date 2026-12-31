// SPDX-License-Identifier: Apache-2.0
//! The robot's side while docked: supply, pilot, pack and receivers.

use super::*;
use crate::observe::latest_io;
use crate::sensors::battery::{Battery, ChargeLimits};
use crate::tick;

/// Belongs to the powered robot. Only the optics and the external supply
/// depend on which scene is attached.
pub(crate) struct Charging {
    pub ir: Infrared,
    pub battery: Battery,
    pub(super) supply: [f64; 2],
    pub(super) pilot: Option<Pilot>,
    pub(super) contact_since: Option<u64>,
    pub(super) last: u64,
    pub seated: bool,
    pub(crate) pilot_active: bool,
}

impl Charging {
    pub fn new(cfg: battery::Config) -> Self {
        Self {
            ir: Infrared::new(),
            battery: Battery::new(cfg),
            supply: [0.; 2],
            pilot: None,
            contact_since: None,
            last: 0,
            seated: false,
            pilot_active: false,
        }
    }

    /// Stand in a scene with `station`, or none. True when the receivers
    /// went to rest, which their outputs must show.
    pub fn place(&mut self, station: Option<&Dock>) -> bool {
        self.seated = false;
        self.pilot_active = false;
        self.contact_since = None;
        self.pilot = station
            .and_then(|s| s.pilot)
            .filter(|_| self.battery.cfg.pilot_divider.is_some());
        if let Some(station) = station {
            self.supply = station.supply;
            self.ir.configure(station);
            false
        } else {
            self.supply = [0.; 2];
            self.ir = Infrared::new();
            true
        }
    }

    /// A station stands in the scene.
    pub fn stationed(&self) -> bool {
        self.supply[1] > 0.
    }

    /// What a viewer's row says of this side: the receivers and the contacts,
    /// or that the scene has no station for them. `rated` is the board's
    /// contact input.
    pub(crate) fn live_flags(&self, rated: bool) -> u32 {
        if !self.stationed() {
            return latest_io::NO_STATION;
        }
        latest_io::dock_flags(self.ir.masks)
            | latest_io::dock_power_flags(
                self.seated,
                self.pilot_active,
                rated,
                self.battery.cell_a,
            )
    }

    pub fn next_sample(&self) -> u64 {
        self.last + crate::physics::SPAN
    }

    /// Integrate to `now`. `supply_on` is the board's supply switch. True
    /// while rated voltage stands at the contacts.
    pub fn sample(
        &mut self,
        now: u64,
        motors_ma: f64,
        limits: ChargeLimits,
        supply_on: bool,
    ) -> bool {
        let dt = now.saturating_sub(self.last) as f64 / tick::PER_SECOND as f64;
        self.last = self.last.max(now);
        // The dock starts its output only while both springs are loaded.
        // The contact input indicates rated voltage. The supply detector can
        // already see the pilot.
        if !self.seated {
            self.contact_since = None;
        }
        let mut ready = self.seated;
        let mut powering = self.seated;
        self.battery.detector_v = None;
        if let Some(pilot) = self.pilot.filter(|_| self.seated) {
            let start = *self.contact_since.get_or_insert(now);
            ready = now.saturating_sub(start) >= pilot.ticks;
            powering = ready && supply_on;
            if !powering {
                self.battery.detector_v = Some(if ready { self.supply[0] } else { pilot.volts });
            }
        }
        self.pilot_active = self.seated && !ready;
        self.battery
            .sample(dt, powering.then_some(self.supply), motors_ma, limits);
        ready
    }
}
