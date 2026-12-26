// SPDX-License-Identifier: Apache-2.0
// Firmware for MCP tests, selected with `--cfg kind="..."`. The motor
// controller commands forward motion, and the navigation processor reports
// a phase and map. Failure variants refuse at startup or fail at 500 ms.
use sweepersim_firmware::{firmware, Firmware, Input, Output, Port, Refusal, Robot, Step};

struct Bench {
    /// The drives and their encoders, on the processor that has them.
    wheels: Option<([Output; 2], [Input; 2], f64)>,
    console: Port,
}

impl Firmware for Bench {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        if cfg!(kind = "nocreate") {
            return Err("this firmware does not start".into());
        }
        let wheels = match robot.find_output("wheel.left.duty") {
            Some(left) => Some((
                [left, robot.output("wheel.right.duty")?],
                [robot.input("wheel.left.pulses")?, robot.input("wheel.right.pulses")?],
                std::f64::consts::TAU * robot.figure("wheel.radius")? / robot.figure("wheel.pulses_per_turn")?,
            )),
            None => None,
        };
        Ok(Self { wheels, console: robot.port("console")? })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let ms = step.time_ns() / 1_000_000;
        let say = |step: &mut Step, line: String| step.send(self.console, format!("{line}\n").as_bytes());
        let Some((wheels, encoders, pulse_m)) = self.wheels else {
            // The navigating processor reports the phase and the map.
            if ms == 0 {
                say(step, "@phase forward".into());
                // A 4 x 2 map: one occupied cell, three free.
                say(step, "@map 4 2 0.1 0 -0.1 ...#????".into());
                if cfg!(kind = "mapper") {
                    // The walls of a 3 x 1 m room seen from (0.5, 0.5), as a
                    // map 0.1 m right and 0.05 m up of where they are.
                    let cells: String = (0..20)
                        .flat_map(|y| (0..60).map(move |x| if x == 0 || y == 0 || x == 59 || y == 19 { '#' } else { '.' }))
                        .collect();
                    say(step, format!("@map 60 20 0.05 -0.4 -0.45 {cells}"));
                    say(step, "@phase mapped".into());
                }
            }
            return Ok(());
        };
        if ms % 100 == 0 {
            // It drives straight ahead, so the encoders give the way.
            let x = 0.5 * (step.raw(encoders[0]) + step.raw(encoders[1])) * pulse_m;
            say(step, format!("@pose {x:.4} 0 0"));
        }
        // "strong" has the torque to pass floor strips.
        let duty = if cfg!(kind = "strong") { 0.7 } else { 0.4 };
        step.set(wheels[0], duty);
        step.set(wheels[1], duty);
        if ms >= 500 {
            if cfg!(kind = "crash") {
                eprintln!("about to trigger the planned firmware crash");
                unsafe { std::ptr::write_volatile(std::hint::black_box(8 as *mut u32), 1) };
            }
            if cfg!(kind = "panic") {
                panic!("planned panic in the firmware");
            }
            if cfg!(kind = "hang") {
                println!("stdout must not break the protocol");
                loop {
                    std::hint::spin_loop();
                }
            }
            if cfg!(kind = "garbage") {
                step.set(wheels[1], 7.0);
            }
            if cfg!(kind = "status") {
                return Err("status 9".into());
            }
        }
        Ok(())
    }
}

firmware!(Bench, name: "bench", processors: "ap mcu");
