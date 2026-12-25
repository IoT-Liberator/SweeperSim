// SPDX-License-Identifier: Apache-2.0
//! A test library for every processor. After Start the navigating one asks
//! for a slow forward drive over the wire, nine bytes with a checksum of its
//! own, and the motion one drives what it last heard and answers with its step
//! count; one processor alone drives itself. Built with `--cfg changed` it is
//! "a new build" whose left duty differs from step 1500 on.
use sweepersim_firmware::{firmware, Firmware, Input, Output, Port, Refusal, Robot, Step};

struct Test {
    name: String,
    console: Port,
    peer: Option<Port>,
    lidar: Option<Output>,
    drive: Option<([Output; 2], [Input; 2], Input)>,
    pulses: Option<Input>,
    driving: bool,
    command: f64,
    received: Vec<u8>,
    heard: bool,
}

impl Firmware for Test {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        let name = robot.processor().to_string();
        let peer = ["ap", "mcu", "linux", "motors"].into_iter().filter(|p| *p != name).find_map(|p| robot.find_port(p));
        let wheels = robot.find_output("wheel.left.duty").zip(robot.find_output("wheel.right.duty"));
        let drive = match wheels {
            Some((left, right)) => Some((
                [left, right],
                [robot.input("bumper.left")?, robot.input("bumper.right")?],
                robot.input("key.start")?,
            )),
            None => None,
        };
        let cliffs = robot.inputs().filter(|(name, _)| name.ends_with(".drop")).count();
        let codes = robot.inputs().filter(|(name, _)| name.ends_with(".code")).count();
        let mut test = Self {
            console: robot.port("console")?,
            peer,
            lidar: robot.find_output("lidar.duty"),
            drive,
            pulses: robot.find_input("wheel.left.pulses"),
            driving: false,
            command: 0.0,
            received: Vec::new(),
            heard: false,
            name,
        };
        // Told once, on the console of the first step.
        test.received.extend(format!("{cliffs} floor switches, {codes} converter codes\n").bytes());
        Ok(test)
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        let ms = step.time_ns() / 1_000_000;
        if ms == 0 {
            let text = std::mem::take(&mut self.received);
            step.send(self.console, &text);
            let storage = step.storage();
            storage[0] = storage[0].wrapping_add(1);
            let line = format!("boot {} of {}\n", storage[0], self.name);
            step.send(self.console, line.as_bytes());
        }
        if let Some(lidar) = self.lidar {
            step.set(lidar, 0.7);
        }
        if let Some(peer) = self.peer {
            self.received.extend_from_slice(step.received(peer));
        }
        if ms == 1000 {
            let pulses = self.pulses.map_or(0.0, |p| step.raw(p));
            let line = format!("{} sees pulses={pulses} rays={}\n", self.name, step.rays().len());
            step.send(self.console, line.as_bytes());
        }
        let Some((wheels, bumper, start)) = self.drive else {
            // The navigating processor: a command every 20 ms. It starts by
            // itself, having no keys.
            while self.received.len() >= 8 {
                self.received.drain(..8);
            }
            if let (Some(peer), 0) = (self.peer, ms % 20) {
                let value: f64 = 0.1;
                let mut payload = value.to_le_bytes().to_vec();
                payload.push(payload.iter().fold(0u8, |a, b| a.wrapping_add(*b)));
                step.send(peer, &payload);
            }
            return Ok(());
        };
        self.driving |= step.is_on(start);
        if let Some(peer) = self.peer {
            while self.received.len() >= 9 {
                let frame: Vec<u8> = self.received.drain(..9).collect();
                if frame[..8].iter().fold(0u8, |a, b| a.wrapping_add(*b)) == frame[8] {
                    self.command = f64::from_le_bytes(frame[..8].try_into().unwrap());
                } else {
                    step.send(self.console, b"bad checksum\n");
                }
                if !self.heard {
                    self.heard = true;
                    let line = format!("first command at {ms} ms\n");
                    step.send(self.console, line.as_bytes());
                }
            }
            if ms % 100 == 0 {
                step.send(peer, &ms.to_le_bytes());
            }
        }
        let wanted = match self.peer {
            Some(_) if self.driving => self.command,
            None if self.driving => 0.1,
            _ => 0.0,
        };
        let mut duty = [wanted * 3.0; 2];
        if self.peer.is_none() && bumper.iter().any(|b| step.is_on(*b)) {
            duty = [-0.3, -0.1];
        }
        if cfg!(changed) && ms >= 1500 {
            duty[0] += 0.01;
        }
        for (wheel, duty) in wheels.into_iter().zip(duty) {
            step.set(wheel, duty);
        }
        Ok(())
    }
}

firmware!(Test, name: "test", processors: "ap mcu linux motors all");
