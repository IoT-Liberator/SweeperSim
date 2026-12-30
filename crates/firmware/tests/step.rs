// SPDX-License-Identifier: Apache-2.0
//! What a firmware written in Rust is given at start and in each step.

mod robot;

use robot::{Has, Running};
use sweepersim_firmware::{c, firmware, Firmware, Input, Output, Port, Refusal, Robot, Step};

const HAS: Has = Has {
    processor: "mcu",
    inputs: &["bumper.left", "battery.voltage"],
    outputs: &["fan.duty", "wheel.left.duty"],
    ports: &["console", "ap"],
};

/// Looks at everything once and reports it on the console and in its storage.
struct Probe {
    bumper: Input,
    battery: Input,
    fan: Output,
    console: Port,
    ap: Port,
}

impl Firmware for Probe {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        assert_eq!(
            (robot.name(), robot.board(), robot.processor()),
            ("Test robot", "test_board", "mcu")
        );
        assert_eq!((robot.step_ns(), robot.seed()), (1_000_000, 7));
        assert_eq!(
            (
                robot.figure("wheel.track")?,
                robot.find_figure("wheel.radius")
            ),
            (0.239, None)
        );
        assert!(
            robot.find_input("imu.gyro.z").is_none() && robot.find_output("lidar.duty").is_none()
        );
        assert!(robot.find_port("lidar").is_none() && robot.find_input("bumper.left").is_some());
        let battery = robot.input("battery.voltage")?;
        let bumper = robot.input("bumper.left")?;
        assert_eq!(
            (robot.pose(bumper), robot.pose(battery)),
            (Some([1.0; 6]), None)
        );
        assert_eq!(
            robot.inputs().map(|input| input.0).collect::<Vec<_>>(),
            HAS.inputs
        );
        assert_eq!(robot.limits(robot.output("fan.duty")?), -1.0..=1.0);
        assert_eq!(robot.storage(), [0; 16]);
        Ok(Self {
            bumper,
            battery,
            fan: robot.output("fan.duty")?,
            console: robot.port("console")?,
            ap: robot.port("ap")?,
        })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        if step.time_ns() != 0 {
            return Err("enough".into());
        }
        step.storage()[0] = 42;
        assert!(step.is_on(self.bumper));
        assert_eq!(
            (step.raw(self.battery), step.read(self.battery)),
            (30.0, 16.0)
        );
        let changes = step.changes(self.bumper).map(|change| change.time_ns);
        assert_eq!(changes.collect::<Vec<_>>(), [11]);
        // What a step lends can be used while the step is written to.
        for ray in step.rays() {
            step.set(self.fan, ray.metres / 3.0);
        }
        assert_eq!(step.send(self.console, step.received(self.ap)), 2);
        // A port takes what still fits.
        assert_eq!(step.room(self.ap), 8);
        assert_eq!(step.send(self.ap, b"hello "), 6);
        assert_eq!(step.send(self.ap, b"world"), 2);
        assert_eq!(step.room(self.ap), 0);
        Ok(())
    }
}

firmware!(Probe, name: "probe 1.0", boards: "test_board", processors: "ap mcu");

#[test]
fn a_step_gives_what_the_robot_has() {
    // SAFETY: the table is a static of this program.
    let table = unsafe { &*sweepersim_firmware() };
    let mut running = Running::start(table, HAS).unwrap();
    running.values = vec![1.0, 30.0];
    running.rays = vec![c::Ray {
        time_ns: 0,
        bin: 3,
        scanner: 0,
        metres: 1.5,
        angle: 0.0,
    }];
    running.changes = vec![
        c::Change {
            time_ns: 11,
            input: 0,
            reserved: 0,
            value: 1.0,
        },
        c::Change {
            time_ns: 12,
            input: 1,
            reserved: 0,
            value: 2.0,
        },
    ];
    running.received[1] = vec![9, 8];

    running.step(0).unwrap();

    assert_eq!(running.sent, [vec![9, 8], b"hello wo".to_vec()]);
    assert_eq!(running.storage[0], 42);
    // Outputs keep their value until the firmware sets them again.
    assert_eq!(running.step(1_000_000).unwrap_err(), "enough");
    assert_eq!(running.outputs, [0.5, 0.0]);
}

#[test]
fn the_table_says_what_the_library_is() {
    // SAFETY: as above, and its strings end in a zero byte.
    let table = unsafe { &*sweepersim_firmware() };
    let text =
        // SAFETY: the table's strings are static and end in a zero byte.
        |p: *const std::ffi::c_char| unsafe { std::ffi::CStr::from_ptr(p) }.to_str().unwrap();
    assert_eq!(
        (table.size as usize, table.version),
        (size_of::<c::Firmware>(), c::VERSION)
    );
    assert_eq!(
        (text(table.name), text(table.boards), text(table.processors)),
        ("probe 1.0", "test_board", "ap mcu")
    );
    assert!(sweepersim_firmware::table::<Probe>(c"probe", None, c"all")
        .boards
        .is_null());
}
