// SPDX-License-Identifier: Apache-2.0
//! The charger board: supply, pilot and pack while docked.

use super::*;
use crate::tick;

/// Belongs to the powered robot. Only the optics and the external supply
/// depend on which scene is attached. The MCU may also set the clock.
pub(crate) struct Board {
    pub ir: Infrared,
    pub(super) charger: Rc<RefCell<Charger>>,
    pub battery: battery::Battery,
    pub(super) supply: [f64; 2],
    pub(super) pilot: Option<Pilot>,
    pub(super) contact_since: Option<u64>,
    pub(super) last: u64,
    pub(super) backup: BackupDomain,
    pub seated: bool,
    pub(crate) pilot_active: bool,
}

impl Board {
    #[cfg(test)]
    pub fn new(cfg: battery::Config) -> Self {
        Self::with_pins(cfg, robot::s50().charging.as_ref().unwrap().receivers.pins)
    }

    pub fn with_pins(cfg: battery::Config, pins: [[u32; 2]; 3]) -> Self {
        Self {
            ir: Infrared::with_pins(pins),
            charger: Rc::new(RefCell::new(Charger::new(tick::PER_SECOND))),
            backup: BackupDomain::powered(cfg.rtc_epoch, cfg.rtc_marker, cfg.rtc_hz),
            battery: battery::Battery::new(cfg),
            supply: [0.; 2],
            pilot: None,
            contact_since: None,
            last: 0,
            seated: false,
            pilot_active: false,
        }
    }

    pub fn place(&mut self, mcu: &Mcu, station: Option<&Dock>) {
        self.seated = false;
        self.pilot_active = false;
        self.contact_since = None;
        self.pilot = station.and_then(|s| s.pilot)
            .filter(|_| self.battery.cfg.pilot_divider.is_some());
        if let Some(station) = station {
            self.supply = station.supply;
            self.ir.configure(station);
        } else {
            self.supply = [0.; 2];
            self.ir = Infrared::with_pins(self.ir.pins);
            self.ir.idle(mcu);
        }
    }

    /// The bench rebuilds the MCU peripheral map on reset. Retain the
    /// *guest's* backup values, including changes since the last span.
    pub fn retain(&mut self, mcu: &Mcu) {
        self.backup = mcu.sys().p.backup_snapshot();
    }

    /// Only for a fresh peripheral map. Scene changes never enter here.
    pub fn connect(&mut self, mcu: &Mcu, now: u64) {
        self.ir.idle(mcu);
        battery::init_adc(mcu);
        let c = &self.battery.cfg;
        mcu.sys().p.board_clock(tick::PER_SECOND as u32);
        mcu.sys().p.restore_backup(mcu.sys(), self.backup.clone());
        self.charger.borrow_mut().rebase(now, mcu.sys().instruction_count());
        mcu.sys().p.i2c_device(
            c.bus,
            c.address,
            Some(I2cDeviceEntry {
                address: c.address,
                device: self.charger.clone(),
                name: "bq24773".into(),
            }),
        );
        self.sample(mcu, now, 0.);
    }

    /// Program the charger's set points through its register interface, as
    /// the microcontroller does over I²C. 0 A inhibits charging. Writing
    /// refreshes the charger's watchdog.
    pub(crate) fn program(&mut self, mcu: &Mcu, now: u64, charge_a: f64) {
        use s50_stm32::ext_devices::ExtDevice;
        let current = ((charge_a.clamp(0., 8.128) * 1000.) as u16) & 0x1fc0;
        let voltage = ((self.battery.cfg.charged_v * 1000.) as u16) & 0x7ff0;
        let mut charger = self.charger.borrow_mut();
        charger.rebase(now, mcu.sys().instruction_count());
        charger.write(mcu.sys(), (), 10);
        for byte in current.to_le_bytes().into_iter().chain(voltage.to_le_bytes()) {
            charger.write(mcu.sys(), (), byte);
        }
    }

    pub fn next_sample(&self) -> u64 {
        self.last + crate::physics::SPAN
    }

    pub fn sample(&mut self, mcu: &Mcu, now: u64, motors_ma: f64) {
        let dt = now.saturating_sub(self.last) as f64 / tick::PER_SECOND as f64;
        self.last = self.last.max(now);
        let limits = self.charger.borrow().limits(now);
        let [port, pin] = self.battery.cfg.contact;
        // The dock starts its output only while both springs are loaded.
        // PE3 indicates rated voltage. PA0 can already see the pilot.
        if !self.seated {
            self.contact_since = None;
        }
        let mut ready = self.seated;
        let mut powering = self.seated;
        self.battery.detector_v = None;
        if let Some(pilot) = self.pilot.filter(|_| self.seated) {
            let start = *self.contact_since.get_or_insert(now);
            ready = now.saturating_sub(start) >= pilot.ticks;
            let [g, p] = self.battery.cfg.gate;
            powering = ready && mcu.gpio_read_output(g, p);
            if !powering {
                self.battery.detector_v = Some(if ready { self.supply[0] } else { pilot.volts });
            }
        }
        self.pilot_active = self.seated && !ready;
        mcu.gpio_set_input(port, pin, ready);
        self.battery.sample(mcu, dt, powering.then_some(self.supply), motors_ma, limits);
    }
}
