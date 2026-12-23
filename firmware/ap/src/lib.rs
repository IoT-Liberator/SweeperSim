// SPDX-License-Identifier: Apache-2.0
//! The S50 application processor's side of the demo, independent of how its
//! bytes travel. The same code runs as a native node in process
//! (`firmware/s50-ap`) and as PID 1 of a Linux system on the emulated R16
//! (`examples/linux-allwinner-r16/init`).
//!
//! It parses the laser scanner's packets, speaks to the demo MCU over the
//! S50 frame format and drives through the same navigation policy as the
//! software-in-the-loop demo (`sweepersim-fw-kernel`).
#![forbid(unsafe_code)]

pub mod lds;
pub mod link;

use sweepersim_fw_kernel::{
    abi::{Actuation, Sensors, ABI, NAVIGATION, TICKS_PER_MS},
    Board, Controller,
};

/// What `Driver` learned from a byte.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    /// The MCU answered the version request.
    McuPresent,
    /// The panel keys or bumper switches changed (`link::PANEL`).
    Panel { keys: u8, bumpers: u8 },
}

/// The navigation loop of the AP: feed it the bytes of both serial ports and
/// call [`Driver::cycle`]; send what it returns to the MCU.
pub struct Driver {
    controller: Controller,
    mcu: sweepersim_s50_serial_link::Decoder,
    scanner: lds::Parser,
    sensors: Sensors,
    command: (f64, f64),
    sent: Option<(f64, f64)>,
    last_ms: u64,
    pub packets: u64,
    pub frames: u64,
    /// Nearest return within 26 degrees of straight ahead since the caller
    /// last took it, in metres.
    pub nearest_ahead: Option<f64>,
}

impl Default for Driver {
    fn default() -> Self {
        Self {
            controller: Controller::new(Board::S50, NAVIGATION).expect("S50 navigates on its AP"),
            mcu: Default::default(),
            scanner: Default::default(),
            sensors: Sensors {
                abi: ABI,
                size: core::mem::size_of::<Sensors>() as u32,
                ..Default::default()
            },
            command: (0.0, 0.0),
            sent: None,
            last_ms: 0,
            packets: 0,
            frames: 0,
            nearest_ahead: None,
        }
    }
}

impl Driver {
    /// The wheels' requested speed: forward in m/s and turn rate in rad/s.
    pub fn command(&self) -> (f64, f64) {
        self.command
    }

    /// A byte from the scanner's UART. A complete packet runs one control
    /// cycle on its four rays.
    pub fn scanner_byte(&mut self, byte: u8, now_ms: u64) -> Option<Vec<u8>> {
        let packet = self.scanner.push(byte)?;
        self.packets += 1;
        for (i, ray) in packet.rays().into_iter().enumerate() {
            if ray.metres > 0.0
                && ahead(ray.angle)
                && self.nearest_ahead.is_none_or(|n| ray.metres < n)
            {
                self.nearest_ahead = Some(ray.metres);
            }
            self.sensors.rays[i] = ray;
        }
        self.sensors.ray_count = 4;
        self.cycle(now_ms)
    }

    /// A byte from the MCU's UART.
    pub fn mcu_byte(&mut self, byte: u8) -> Option<Event> {
        let frame = self.mcu.push(byte)?;
        self.frames += 1;
        if let Some((keys, bumpers)) = link::panel(&frame) {
            self.sensors.keys = keys.into();
            self.sensors.bumper = (bumpers != 0).into();
            return Some(Event::Panel { keys, bumpers });
        }
        link::acknowledges(&frame).then_some(Event::McuPresent)
    }

    /// One control cycle at `now_ms` of the caller's monotonic clock. Returns
    /// the frame to send when the requested velocity changes. Call it after a
    /// panel report and at least every 20 ms, so that timed manoeuvres end.
    pub fn cycle(&mut self, now_ms: u64) -> Option<Vec<u8>> {
        self.sensors.tick = now_ms.saturating_mul(TICKS_PER_MS);
        self.sensors.dt = now_ms.saturating_sub(self.last_ms).max(1) as f64 / 1000.0;
        self.last_ms = now_ms;
        let out = self.controller.step(&self.sensors, &Actuation::default());
        self.sensors.ray_count = 0;
        // A refused measurement stops the robot.
        self.command = out.map_or((0.0, 0.0), |out| (out.linear, out.angular));
        if self.sent == Some(self.command) {
            return None;
        }
        self.sent = Some(self.command);
        Some(link::velocity(self.command.0 as f32, self.command.1 as f32))
    }
}

fn ahead(angle: f64) -> bool {
    let bearing = angle.rem_euclid(core::f64::consts::TAU);
    bearing.min(core::f64::consts::TAU - bearing) < 0.45
}

#[cfg(test)]
mod tests {
    use super::*;
    use sweepersim_s50_serial_link::encode;

    fn panel(driver: &mut Driver, keys: u8, bumpers: u8) -> Option<Event> {
        encode(&[link::PANEL, 2, keys, bumpers])
            .into_iter()
            .filter_map(|b| driver.mcu_byte(b))
            .last()
    }

    /// The packet for `slot` with all four returns at `mm`.
    fn packet(slot: u8, mm: u16) -> [u8; 22] {
        let mut p = [0u8; 22];
        p[..4].copy_from_slice(&[0xfa, 0xa0 + slot, 0, 0x4b]);
        for i in 0..4 {
            p[4 + 4 * i..6 + 4 * i].copy_from_slice(&mm.to_le_bytes());
            p[6 + 4 * i] = 120;
        }
        let check = lds::checksum(&p[..20]);
        p[20..].copy_from_slice(&check.to_le_bytes());
        p
    }

    #[test]
    fn start_drives_and_a_wall_ahead_turns_until_start_stops() {
        let mut driver = Driver::default();
        assert!(driver.cycle(0).is_some(), "the first cycle commands a stop");
        assert_eq!(
            panel(&mut driver, 1, 0),
            Some(Event::Panel {
                keys: 1,
                bumpers: 0
            })
        );
        assert_eq!(driver.cycle(20), Some(link::velocity(0.18, 0.0)));
        assert_eq!(
            panel(&mut driver, 0, 0),
            Some(Event::Panel {
                keys: 0,
                bumpers: 0
            })
        );
        assert_eq!(driver.cycle(40), None);
        // Bearing 0 is -98.4 degrees minus the bin's angle: bin 261 is ahead.
        let mut sent = Vec::new();
        for byte in packet(65, 200) {
            sent.extend(driver.scanner_byte(byte, 60));
        }
        assert_eq!(driver.packets, 1);
        assert_eq!(driver.nearest_ahead, Some(0.2));
        assert_eq!(sent.len(), 1);
        assert_eq!(driver.command().0, 0.0);
        assert_ne!(driver.command().1, 0.0);
        panel(&mut driver, 1, 0);
        driver.cycle(80);
        assert_eq!(driver.command(), (0.0, 0.0));
    }

    #[test]
    fn a_bumper_makes_it_back_off_and_a_version_answer_is_presence() {
        let mut driver = Driver::default();
        let present = encode(&[0xed, 1, 1])
            .into_iter()
            .filter_map(|b| driver.mcu_byte(b))
            .last();
        assert_eq!(present, Some(Event::McuPresent));
        panel(&mut driver, 1, 0);
        driver.cycle(0);
        panel(&mut driver, 0, 1);
        driver.cycle(20);
        assert_eq!(driver.command(), (-0.09, 0.0));
    }
}
