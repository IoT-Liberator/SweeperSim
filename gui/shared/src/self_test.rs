// SPDX-License-Identifier: Apache-2.0
//! The scripts of the tests the GTK and WinUI apps run on themselves: what to
//! wait for in the session and what to do next. Each app does it through its
//! own widgets, so that those are tested too.
use crate::{channels::Source, reference::Reference, strings as s, Result, Session, Settings, HZ};

/// The robots the native session's test picks in the preview's list, in order.
pub const MODEL_PICKS: [usize; 10] = [4, 2, 4, 1, 1, 0, 2, 4, 2, 1];

/// What the app is to do before the script goes on.
pub enum Act {
    /// Step the bench by the size at this place in `choices::STEPS`.
    Step(usize),
    /// Place the bench's robot at `[x, y, yaw]`.
    Place([f64; 3]),
    /// Drive the bench forward at this many mm/s.
    Drive(f64),
    Brake,
    /// Send a line to the Linux console.
    Type(&'static str),
    /// Press the run and pause button.
    Play,
    /// Press the robot's Clean key.
    Clean,
    /// Choose this map for the scene view.
    Map(u32),
    ShowModel,
    Stop,
    /// Everything held: report it and close.
    Pass(&'static str),
}

/// Which test runs.
#[derive(Clone, Copy, PartialEq)]
pub enum Test {
    /// The MCU bench: steps, placing and driving.
    Bench,
    /// An emulated board with a test kernel that echoes its console.
    Echo,
    /// A prepared board with the robot's own images, for some minutes.
    Board,
}

pub struct Script {
    pub test: Test,
    pub step: u32,
    /// The tick the session paused at.
    held: u64,
    /// The next virtual second of a long run to report.
    milestone: u64,
    origin: Option<(f64, f64, f64)>,
    moved: bool,
    turned: bool,
}

impl Script {
    pub fn new(test: Test) -> Self {
        Self {
            test,
            step: 0,
            held: 0,
            milestone: 0,
            origin: None,
            moved: false,
            turned: false,
        }
    }
    /// What to do now, if what the step waits for is there. `model_shown` says
    /// that the 3D Model page has drawn the robot. Panics when what the run
    /// left is wrong.
    pub fn next(&mut self, s: &mut Session, model_shown: bool) -> Option<Act> {
        let act = match self.test {
            Test::Bench => self.bench(s),
            Test::Echo => self.echo(s),
            Test::Board => self.board(s, model_shown),
        }?;
        self.step += 1;
        Some(act)
    }
    fn bench(&mut self, s: &Session) -> Option<Act> {
        let ticks = s.ticks();
        Some(match self.step {
            0 if s.has_registers() => Act::Step(3),
            1 if ticks == 72_000 => Act::Step(1),
            2 if ticks == 72_072 => Act::Place([1., 1.2, 0.]),
            3 if s.paused && (s.live.pose[0] - 1.).abs() < 0.001 => Act::Drive(150.),
            4 if ticks > 72_072 && s.drive_confirmed(150., 0.) => Act::Brake,
            5 if s.drive_confirmed(0., 0.) => Act::Stop,
            6 if !s.running() => Act::Pass("STM32 bench 1 ms and 1 µs steps, pose, drive, brake"),
            _ => return None,
        })
    }
    fn echo(&mut self, s: &mut Session) -> Option<Act> {
        let ticks = s.ticks();
        Some(match self.step {
            0 if !s.consoles.mcu.is_empty() && s.live.sequence != 0 => Act::Type("SweeperSim"),
            1 if s
                .consoles
                .linux
                .lines()
                .any(|line| line.contains("SweeperSim"))
                && s.transferred(Source::LinuxTx) >= 8
                && s.transferred(Source::LinuxRx) >= 8 =>
            {
                Act::Play
            }
            2 if s.paused => return self.note_pause(ticks),
            3 if s.paused && ticks == self.held => Act::Play,
            3 => return self.still(ticks),
            4 if !s.paused && ticks > self.held => Act::Stop,
            5 if !s.running() => {
                s.verify_recording(false).expect("recording");
                Act::Pass("external worker, UART0 echo, USART1, pause, resume, TLM2 and shutdown")
            }
            _ => return None,
        })
    }
    /// A pause shows at the click, ahead of the run: wait until its tick
    /// stands.
    fn still(&mut self, ticks: u64) -> Option<Act> {
        self.held = ticks;
        None
    }
    /// Keeps the tick of a pause, which the next step sees standing still.
    fn note_pause(&mut self, ticks: u64) -> Option<Act> {
        self.held = ticks;
        self.step += 1;
        None
    }
    fn board(&mut self, s: &mut Session, model_shown: bool) -> Option<Act> {
        let r = s.live;
        let seconds = s.ticks() as f64 / HZ;
        if seconds >= self.milestone as f64 {
            println!("Board T+{} s", self.milestone);
            self.milestone += 30;
        }
        if let Some((x, y, yaw)) = self.origin {
            self.moved |= (r.pose[0] - x).hypot(r.pose[1] - y) > 0.05;
            self.turned |= (r.pose[2] - yaw).abs() > 0.05;
        }
        Some(match self.step {
            0 if seconds >= 30. => Act::Map(3),
            1 => match &s.reference {
                // A scene that is only a grid has no reference to wait for.
                _ if s.scene.mesh.is_none() => Act::Map(0),
                Reference::Ready(slice) => {
                    assert!(slice.cells.contains(&1) && slice.cells.contains(&2));
                    Act::Map(0)
                }
                _ => return None,
            },
            2 if seconds >= 120. => {
                self.origin = Some((r.pose[0], r.pose[1], r.pose[2]));
                Act::Clean
            }
            3 if seconds >= 155.
                && self.moved
                && self.turned
                && r.pulses[0] > 0
                && r.pulses[1] > 0
                && r.imu_hz > 0
                && s.has_scanned()
                && !s.map.grid.is_empty()
                && !s.consoles.linux.is_empty()
                && !s.consoles.mcu.is_empty() =>
            {
                Act::ShowModel
            }
            4 if model_shown => Act::Play,
            5 if s.paused => return self.note_pause(s.ticks()),
            6 if s.paused && s.ticks() == self.held => Act::Play,
            6 => return self.still(s.ticks()),
            7 if !s.paused && s.ticks() > self.held => Act::Stop,
            8 if !s.running() => {
                if !s.config.record.as_os_str().is_empty() {
                    s.verify_recording(s.config.power).expect("recording");
                }
                Act::Pass(
                    "board, scene mesh, movement, encoders, SLAM, IMU, UART, control and stop",
                )
            }
            _ => return None,
        })
    }
}

/// The settings of the self-test `name`: inputs written here, never the saved
/// board paths.
pub fn fixture(name: &str) -> Result<Settings> {
    use std::fs;
    if !matches!(name, "native" | "bench" | "echo") {
        return Err(s::fault_unknown_synthetic_probe());
    }
    let mut cfg = Settings::example();
    let temp = crate::check_output().join("desktop-checks").join(format!(
        "{name}-{}-{}",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    fs::create_dir_all(&temp).map_err(|e| e.to_string())?;
    if name == "native" {
        cfg.record = temp.join("native.tlm");
        return Ok(cfg);
    }
    cfg.flash = temp.join("flash.bin");
    let mut code = Vec::new();
    for x in [0x2000ff00u32, 0x08000009] {
        code.extend_from_slice(&x.to_le_bytes());
    }
    if name == "echo" {
        // Thumb: turn on USART1 (the console) and USART2 (the link to the Linux
        // processor, 115200 baud at the 8 MHz after a reset), then write a line
        // to the console.
        for x in [
            0x4806u16, 0x4907, 0x6181, 0x4907, 0x61c1, 0x4808, 0x2145, 0x6081, 0x4905, 0x60c1,
            0x4806, 0x60c1, 0xe00c, 0xbf00,
        ] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        // RCC, its two clock bits, UE with TE and RE, USART2, USART1.
        for x in [
            0x40021000u32,
            0x4000,
            0x20000,
            0x200c,
            0x40004400,
            0x40013800,
        ] {
            code.extend_from_slice(&x.to_le_bytes());
        }
        for &v in b"The test firmware has started\n" {
            code.extend_from_slice(&[v, 0x21, 0x41, 0x60]);
        }
        cfg.kernel = temp.join("echo.bin");
        cfg.boot = temp.clone();
        let image: Vec<u8> = [
            0xE3081000u32,
            0xE34011C2,
            0xE5912014,
            0xE3120001,
            0x0AFFFFFC,
            0xE5910000,
            0xE350000D,
            0x03A0000A,
            0xE5810000,
            0xEAFFFFF7,
        ]
        .into_iter()
        .flat_map(u32::to_le_bytes)
        .collect();
        fs::write(&cfg.kernel, image).map_err(|e| e.to_string())?;
        fs::create_dir(temp.join("app")).map_err(|e| e.to_string())?;
        for (file, data) in [
            ("app/start", b"exit 0\n".to_vec()),
            ("params", vec![0; 52]),
            ("fex.bin", vec![0; 4]),
            (
                "flat.cpio",
                format!("070701{}0000000500000000init\0\0", "0".repeat(88)).into_bytes(),
            ),
        ] {
            fs::write(temp.join(file), data).map_err(|e| e.to_string())?;
        }
        cfg.record = temp.join("board.tlm");
        cfg.power = true;
    }
    code.extend_from_slice(&0xe7feu16.to_le_bytes());
    fs::write(&cfg.flash, code).map_err(|e| e.to_string())?;
    Ok(cfg)
}
