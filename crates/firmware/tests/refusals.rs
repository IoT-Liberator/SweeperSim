// SPDX-License-Identifier: Apache-2.0
//! Missing names and panics become sentences, and two processors running one
//! library stay apart.

mod robot;

use robot::{Has, Running};
use sweepersim_firmware::{table, Firmware, Output, Refusal, Robot, Step};

const HAS: Has = Has {
    processor: "mcu",
    inputs: &["bumper.left"],
    outputs: &["fan.duty"],
    ports: &["console"],
};

/// Does nothing but refuse or panic where its number says.
struct Faulty<const WHERE: u8>;

const NO_INPUT: u8 = 0;
const NO_OUTPUT: u8 = 1;
const NO_PORT: u8 = 2;
const NO_FIGURE: u8 = 3;
const START_PANICS: u8 = 4;
const STEP_PANICS: u8 = 5;
const STOP_PANICS: u8 = 6;
const LONG_SENTENCE: u8 = 7;

impl<const WHERE: u8> Firmware for Faulty<WHERE> {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        match WHERE {
            NO_INPUT => drop(robot.input("imu.gyro.zz")?),
            NO_OUTPUT => drop(robot.output("pump.duty")?),
            NO_PORT => drop(robot.port("lidar")?),
            NO_FIGURE => drop(robot.figure("wheel.trak")?),
            START_PANICS => panic!("no calibration"),
            // 254 bytes, then a letter of two: the sentence ends before it.
            LONG_SENTENCE => return Err(format!("{}é and more", "x".repeat(254)).into()),
            _ => {}
        }
        Ok(Self)
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        if WHERE == STEP_PANICS {
            let table = [0.0; 2];
            step.time_ns();
            return Err(format!("{}", table[std::hint::black_box(2)]).into());
        }
        Ok(())
    }
}

impl<const WHERE: u8> Drop for Faulty<WHERE> {
    fn drop(&mut self) {
        if WHERE == STOP_PANICS {
            panic!("while stopping");
        }
    }
}

fn refusal<const WHERE: u8>() -> String {
    let table = table::<Faulty<WHERE>>(c"faulty", None, c"mcu");
    Running::start(&table, HAS).err().expect("a refusal")
}

#[test]
fn a_missing_name_refuses_the_start() {
    let has_no = "processor mcu of this robot has no";
    assert_eq!(refusal::<NO_INPUT>(), format!("{has_no} input imu.gyro.zz"));
    assert_eq!(refusal::<NO_OUTPUT>(), format!("{has_no} output pump.duty"));
    assert_eq!(refusal::<NO_PORT>(), format!("{has_no} port lidar"));
    assert_eq!(
        refusal::<NO_FIGURE>(),
        format!("{has_no} figure wheel.trak")
    );
}

#[test]
fn a_long_sentence_is_cut_between_letters() {
    assert_eq!(refusal::<LONG_SENTENCE>(), "x".repeat(254));
}

#[test]
fn a_panic_becomes_a_sentence_and_stays_inside() {
    assert_eq!(
        refusal::<START_PANICS>(),
        "the firmware panicked: no calibration"
    );

    let steps = table::<Faulty<STEP_PANICS>>(c"faulty", None, c"mcu");
    let mut running = Running::start(&steps, HAS).unwrap();
    assert_eq!(
        running.step(0).unwrap_err(),
        "the firmware panicked: index out of bounds: the len is 2 but the index is 2"
    );
    drop(running);

    // Stop has nowhere to say anything; it must only return.
    let stops = table::<Faulty<STOP_PANICS>>(c"faulty", None, c"mcu");
    drop(Running::start(&stops, HAS).unwrap());
}

/// Counts its own steps and says which processor it is.
struct Counter {
    fan: Output,
    name: String,
    steps: u8,
}

impl Firmware for Counter {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        Ok(Self {
            fan: robot.output("fan.duty")?,
            name: robot.processor().into(),
            steps: 0,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        self.steps += 1;
        step.set(self.fan, self.steps.into());
        step.storage()[usize::from(self.steps)] = self.name.as_bytes()[0];
        Ok(())
    }
}

/// They share the library's table and code, and nothing else.
#[test]
fn two_instances_share_nothing() {
    let table = table::<Counter>(c"counter", None, c"ap mcu");
    let mut ap = Running::start(
        &table,
        Has {
            processor: "ap",
            ..HAS
        },
    )
    .unwrap();
    let mut mcu = Running::start(&table, HAS).unwrap();
    for time_ns in [0, 1, 2] {
        ap.step(time_ns).unwrap();
    }
    mcu.step(0).unwrap();
    assert_eq!(
        (&ap.outputs[..], &mcu.outputs[..]),
        (&[3.0][..], &[1.0][..])
    );
    assert_eq!(
        (&ap.storage[1..4], &mcu.storage[1..4]),
        (&b"aaa"[..], &b"m\0\0"[..])
    );
}
