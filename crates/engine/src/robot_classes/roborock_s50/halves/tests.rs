// SPDX-License-Identifier: Apache-2.0
//! The halves with no motion chip: a program in the R16's place and a script
//! where the MCU would answer.

use super::super::linux::BootSource;
use super::*;
use crate::library_runner::register_library::PeripheralBus;
use crate::physics::disturbances::Disturbance;
use crate::processor::allwinner_r16::ApSpeed;
use crate::processor::allwinner_r16::{Port, Program};
use crate::processor::Inspect;
use crate::sensors::lidar::Table;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use sweepersim_error::Error;

const UART2: u32 = 0x01c2_8800;

/// Send back on UART2 what arrives there.
struct Echo;

impl Program for Echo {
    fn step(&mut self, bus: &mut Port, ticks: u64, _budget: u32) -> Result<(), Error> {
        let failed = |e| Error::fault(format!("peripheral error {e}"));
        if ticks == 0 {
            bus.write(UART2 + 4, 4, 1).map_err(failed)?;
        }
        while bus.read(UART2 + 0x14, 4).map_err(failed)? & 1 != 0 {
            let byte = bus.read(UART2, 4).map_err(failed)?;
            bus.write(UART2, 4, byte).map_err(failed)?;
        }
        Ok(())
    }

    fn reset(&mut self) -> Result<(), Error> {
        Ok(())
    }
}

/// What the script has been asked.
#[derive(Default)]
struct Asked {
    intervals: Vec<u64>,
    bytes: usize,
}

/// Says one console line while it boots, sends one byte once the link is open
/// and stands at one pose.
struct Scripted {
    asked: Arc<Mutex<Asked>>,
    ticks: u64,
    begun: Option<FromMcu>,
}

impl Scripted {
    fn run(&mut self, ticks: u64, rx: ApInputs) -> FromMcu {
        let mut asked = self.asked.lock().unwrap();
        asked.intervals.push(ticks);
        asked.bytes += rx.uart;
        self.ticks += ticks;
        let events = match asked.intervals.len() {
            1 => b"ok\n"
                .iter()
                .map(|&byte| [self.ticks, 1, byte.into(), 0])
                .collect(),
            2 => vec![[self.ticks, 2, 0x5a, 0]],
            _ => Vec::new(),
        };
        FromMcu {
            ticks: self.ticks,
            events,
            ready: true,
            pose: Some([1.0, 2.0, 0.5]),
            ..FromMcu::default()
        }
    }
}

impl Mcu for Scripted {
    fn step(&mut self, ticks: u64, rx: ApInputs, _: Table) -> Result<FromMcu, Error> {
        Ok(self.run(ticks, rx))
    }

    fn begin(&mut self, ticks: u64, rx: ApInputs, _: Table) -> Result<(), Error> {
        self.begun = Some(self.run(ticks, rx));
        Ok(())
    }

    fn finish(&mut self) -> Result<FromMcu, Error> {
        self.begun
            .take()
            .ok_or_else(|| Error::fault("nothing was begun"))
    }

    fn button(&mut self, _: char, _: u32) -> Result<FromMcu, Error> {
        Err(Error::fault("no key in this script"))
    }

    fn compass(&mut self, _: u64, _: u8, _: u8, _: Vec<u8>) -> Result<(), Error> {
        Ok(())
    }

    fn disturb(&mut self, _: Disturbance) -> Result<(), Error> {
        Err(Error::fault("no world in this script"))
    }

    fn configure(&mut self, _: Option<f64>, _: bool) -> Result<(), Error> {
        Ok(())
    }

    fn inspect(&mut self, _: Inspect) -> Result<FromMcu, Error> {
        Err(Error::fault("no processor in this script"))
    }
}

#[test]
fn the_halves_run_without_a_motion_chip() {
    for parallel in [false, true] {
        let config = Config {
            robot: crate::description::s50().clone(),
            library: Some("unused".into()),
            paced_link: true,
            boot: BootSource::Directory(PathBuf::new()),
            kernel: None,
            scene: String::new(),
            magnetic_field_ut: None,
            unicorn_lib: PathBuf::new(),
            shim_dir: PathBuf::new(),
            worker: None,
            end: None,
            press_at: None,
            realtime: false,
            parallel,
            trace: false,
            ap_speed: ApSpeed::default(),
            map_saving: false,
            chip_id_file: None,
        };
        let asked = Arc::new(Mutex::new(Asked::default()));
        let mcu = Scripted {
            asked: asked.clone(),
            ticks: 0,
            begun: None,
        };
        let half = LinuxHalf::scripted(&config, Box::new(Echo)).unwrap();
        let mut halves = Halves::of(half, Box::new(mcu), parallel);

        let (mut lines, mut poses) = (Vec::new(), Vec::new());
        let mut listener = |_, report| {
            match report {
                Report::McuConsole { text, .. } => lines.push(text),
                Report::Pose { pose, .. } => poses.push(pose),
                _ => {}
            }
            Ok(())
        };
        // Past the first pose the Linux half reports, 0.2 s in.
        for _ in 0..500 {
            assert!(halves.turn(&mut listener).unwrap());
        }
        halves.land(&mut listener).unwrap();

        assert_eq!(lines, ["ok"]);
        assert_eq!(poses.first(), Some(&[1.0, 2.0, 0.5]));
        let asked = asked.lock().unwrap();
        assert_eq!(
            asked.bytes, 1,
            "the byte comes back once, parallel {parallel}"
        );
        assert_eq!(asked.intervals[0], MCU_BOOT);
        // Beside the AP the script is asked for an interval before the AP runs it.
        let linked: u64 = asked.intervals[1..].iter().sum();
        let now = halves.linux.now();
        assert!(
            linked.abs_diff(now) <= AP_CLOCK.tick(PEER_QUANTUM),
            "{linked} against {now}"
        );
    }
}
