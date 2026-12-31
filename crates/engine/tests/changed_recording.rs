// SPDX-License-Identifier: Apache-2.0
//! Changed input recordings are refused or replayed. It is here and not in the
//! firmware crate, which has no test crate to depend on: a copy of it builds by
//! itself.
#[path = "../../firmware/tests/robot/mod.rs"]
mod robot;

use robot::{Has, Running};
use sweepersim_firmware::recording::{Recording, Writer};
use sweepersim_firmware::{table, Firmware, Input, Output, Port, Refusal, Robot, Step};
use sweepersim_mutated_input::Fuzz;

const HAS: Has = Has {
    processor: "mcu",
    inputs: &["bumper.left"],
    outputs: &["fan.duty"],
    ports: &["console"],
};

/// Drives the fan from the bumper and prints it.
struct Echo {
    bumper: Input,
    fan: Output,
    console: Port,
}

impl Firmware for Echo {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            bumper: robot.input("bumper.left")?,
            fan: robot.output("fan.duty")?,
            console: robot.port("console")?,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let duty = step.raw(self.bumper) / 2.0;
        step.set(self.fan, duty);
        let console = self.console;
        step.send(console, format!("{duty}\n").as_bytes());
        Ok(())
    }
}

#[test]
fn a_changed_recording_is_refused_or_replayed() {
    let echo = table::<Echo>(c"echo", None, c"mcu");
    let mut running = Running::start(&echo, HAS).unwrap();
    let mut file = Vec::new();
    // SAFETY: the test robot stays for the rest of the process.
    let mut writer =
        unsafe { Writer::new(&mut file, &[("seed", "7".into())], &[running.robot]) }.unwrap();
    writer.storage(0, running.storage).unwrap();
    for ms in 0..4u64 {
        running.values[0] = f64::from(u8::from(ms >= 2));
        running.record(&mut writer, ms);
    }
    writer.finish(false).unwrap();
    drop(running);
    Fuzz::new("recording").run(&[&file], |bytes| {
        if let Ok(recording) = Recording::read(bytes) {
            let _ = recording.replay_into::<Echo>("mcu");
        }
    });
}
