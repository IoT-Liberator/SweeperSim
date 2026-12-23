// SPDX-License-Identifier: Apache-2.0
//! A recording replays into later firmware, and says where it differs.

mod robot;

use robot::{Has, Running};
use sweepersim_firmware::recording::{Recording, Writer};
use sweepersim_firmware::{table, Firmware, Input, Output, Port, Refusal, Robot, Step};

const HAS: Has = Has {
    processor: "mcu",
    inputs: &["bumper.left"],
    outputs: &["fan.duty"],
    ports: &["console"],
};

/// Drives the fan from the bumper and prints each step. `LATER` also asks for a
/// name that a newer simulator might list; `GAIN` changes what it drives.
struct Echo<const LATER: bool, const GAIN: u8> {
    bumper: Input,
    fan: Output,
    new: Option<Input>,
    console: Port,
}

impl<const LATER: bool, const GAIN: u8> Firmware for Echo<LATER, GAIN> {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            bumper: robot.input("bumper.left")?,
            fan: robot.output("fan.duty")?,
            new: robot.find_input("sonar.left").filter(|_| LATER),
            console: robot.port("console")?,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        assert!(self.new.is_none(), "the recording has no such input");
        let duty = step.raw(self.bumper) * f64::from(GAIN) / 10.0;
        step.set(self.fan, duty);
        let console = self.console;
        step.send(console, format!("{duty}\n").as_bytes());
        Ok(())
    }
}

#[test]
fn a_recording_survives_a_new_input_and_finds_the_first_difference() {
    let echo = table::<Echo<false, 5>>(c"echo", None, c"mcu");
    let mut running = Running::start(&echo, HAS).unwrap();
    let mut file = Vec::new();
    // SAFETY: the test robot stays for the rest of the process.
    let mut writer =
        unsafe { Writer::new(&mut file, &[("seed", "7".into())], &[running.robot]) }.unwrap();
    writer.storage(0, running.storage).unwrap();
    for ms in 0..20u64 {
        running.values[0] = f64::from(u8::from(ms >= 10));
        running.record(&mut writer, ms);
    }
    writer.finish(false).unwrap();
    drop(running);

    let recording = Recording::read(file.as_slice()).unwrap();
    assert_eq!(
        (recording.get("seed"), recording.processors()),
        (Some("7"), vec!["mcu"])
    );
    let replay = recording.replay_into::<Echo<true, 5>>("mcu").unwrap();
    assert_eq!(
        (
            replay.steps,
            replay.compared,
            replay.difference,
            replay.truncated
        ),
        (20, 20, None, Some(false))
    );

    let changed = Recording::read(file.as_slice())
        .unwrap()
        .replay_into::<Echo<false, 6>>("mcu")
        .unwrap();
    let difference = changed.difference.unwrap();
    assert_eq!(
        (
            difference.step,
            difference.what.as_str(),
            difference.recorded.as_str(),
            difference.replayed.as_str()
        ),
        (10, "fan.duty", "0.5", "0.6")
    );
    // A file cut off in the middle of a block is an error, not a match.
    let cut = Recording::read(&file[..file.len() - 9])
        .unwrap()
        .replay_into::<Echo<false, 5>>("mcu");
    assert!(cut.map_or(true, |replay| replay.truncated.is_none()));
}
