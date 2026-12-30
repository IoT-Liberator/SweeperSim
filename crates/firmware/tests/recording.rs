// SPDX-License-Identifier: Apache-2.0
//! A recording replays into later firmware, and says where it differs.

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
        (20, 20, None, false)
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
    // Cut anywhere, or with a step's record lost, it is an error, not a match.
    let replayed = |file: &[u8]| {
        Recording::read(file)?
            .replay_into::<Echo<false, 5>>("mcu")
            .map_err(std::io::Error::other)
    };
    let header = 16 + u32::from_le_bytes(file[12..16].try_into().unwrap()) as usize;
    for length in header..file.len() {
        assert!(replayed(&file[..length]).is_err(), "cut at {length}");
    }
    let mut ended_early = file[..header].to_vec();
    ended_early.extend([0, 20, 0]);
    let error = replayed(&ended_early).unwrap_err().to_string();
    assert!(error.contains("20 steps"), "{error}");
}

#[test]
fn a_changed_recording_is_refused_or_replayed() {
    let echo = table::<Echo<false, 5>>(c"echo", None, c"mcu");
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
            let _ = recording.replay_into::<Echo<false, 5>>("mcu");
        }
    });
}

/// The header says what its columns are and where the format is written down,
/// and a difference in a recording that starts mid-run says so.
#[test]
fn a_recording_describes_itself() {
    let echo = table::<Echo<false, 5>>(c"echo", None, c"mcu");
    let mut running = Running::start(&echo, HAS).unwrap();
    let mut file = Vec::new();
    // SAFETY: the test robot stays for the rest of the process.
    let mut writer =
        unsafe { Writer::new(&mut file, &[("from_step", "500".into())], &[running.robot]) }
            .unwrap();
    running.values[0] = 1.0;
    running.record(&mut writer, 500);
    writer.finish(false).unwrap();
    let recording = Recording::read(file.as_slice()).unwrap();
    assert_eq!(
        recording.get("columns.input"),
        Some("name\tunit\tflags\tmin\tmax\tscale\toffset\tx\ty\tz\troll\tpitch\tyaw")
    );
    assert!(recording.get("format").unwrap().ends_with("recording.rs"));
    let difference = recording
        .replay_into::<Echo<false, 6>>("mcu")
        .unwrap()
        .difference
        .unwrap();
    assert_eq!(difference.from_step, 500);
}

/// A recording by hand: the header's text, then the records.
fn by_hand(header: &str, records: &[u8]) -> Vec<u8> {
    let mut file = b"SWEEPREC".to_vec();
    file.extend(1u32.to_le_bytes());
    file.extend((header.len() as u32).to_le_bytes());
    file.extend(header.as_bytes());
    file.extend(records);
    file
}

fn processor(number: usize, ports: usize) -> String {
    let mut lines = String::new();
    for line in [
        "processor=mcu",
        "robot=r",
        "board=b",
        "step_ns=1",
        "seed=0",
        "storage_bytes=0",
    ] {
        lines += &format!("{number}.{line}\n");
    }
    for port in 0..ports {
        lines += &format!("{number}.port=p{port}\n");
    }
    lines
}

struct Idle;

impl Firmware for Idle {
    fn start(_: &Robot) -> Result<Self, Refusal> {
        Ok(Self)
    }

    fn step(&mut self, _: &mut Step) -> Result<(), Refusal> {
        Ok(())
    }
}

fn refusal(file: &[u8]) -> String {
    let replayed = Recording::read(file)
        .map_err(|e| e.to_string())
        .and_then(|recording| recording.replay_into::<Idle>("mcu"));
    replayed.unwrap_err()
}

/// What a file says about its sizes is not believed beyond what it holds or
/// what the format can name.
#[test]
fn sizes_that_the_file_does_not_bear_out_are_refused() {
    let mut header_only = by_hand("", &[]);
    header_only[12..16].copy_from_slice(&(4u32 << 20).to_le_bytes());
    assert_eq!(refusal(&header_only), "the header is cut off");
    // A block that says it packs 8 MiB.
    let block = by_hand(&processor(0, 0), &[1, 0, 2, 0, 2, 4, 0x80, 0x80, 0x80, 4]);
    assert_eq!(refusal(&block), "the recording: a block is cut off");
    // A block's processor is one byte.
    let crowd: String = (0..257).map(|n| processor(n, 0)).collect();
    assert_eq!(refusal(&by_hand(&crowd, &[])), "a damaged header");
    // Two ports with room for 3 MiB each, in an input block of 32 bytes.
    let mut input = vec![0; 16];
    for _ in 0..2 {
        input.extend(0u32.to_le_bytes());
        input.extend((3u32 << 20).to_le_bytes());
    }
    let mut records = vec![1, 0, 2, 0, 2, 32, 34, 0, 32];
    records.extend(&input);
    assert_eq!(
        refusal(&by_hand(&processor(0, 2), &records)),
        "the recording: a damaged step 0"
    );
}
