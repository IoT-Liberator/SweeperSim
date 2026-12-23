// SPDX-License-Identifier: Apache-2.0
//! PID 1 of the SweeperSim Linux example, and the whole user space: it mounts
//! what it needs, spins the laser scanner, talks to the demo MCU on UART2 and
//! runs the shared AP logic (`firmware/ap`). Console commands: `status`,
//! `poweroff`, `help`.

mod sys;

use sweepersim_fw_ap::{Driver, Event};
use sweepersim_s50_serial_link::VERSION_REQUEST;
use std::fs::File;
use std::io::{self, Read, Write};
use std::os::fd::AsRawFd;
use std::time::Instant;

/// PIO and PWM of the R16, mapped together from the PIO's page.
const PIO_PAGE: u64 = 0x01c2_0000;
const PIO: usize = 0x0800;
const PWM: usize = 0x1400;
const PG_CFG1: usize = PIO + 6 * 0x24 + 4;
const PG_DATA: usize = PIO + 6 * 0x24 + 0x10;
const PH_CFG0: usize = PIO + 7 * 0x24;

/// The turntable's motor: PH0 on PWM0, high for 70 %, about 300 rpm.
fn turntable(io: &sys::Registers, run: bool) {
    io.write(PH_CFG0, 2);
    io.write(PWM + 4, (999 << 16) | 700);
    io.write(PWM, if run { 0x70 } else { 0 });
}

/// PG13 is wired to the MCU's idle request: high asks it to stop.
fn mcu_idle(io: &sys::Registers, idle: bool) {
    io.write(PG_DATA, u32::from(idle) << 13);
    io.write(PG_CFG1, 1 << 20);
}

struct System {
    started: Instant,
    io: sys::Registers,
    scanner: File,
    mcu: File,
    console: File,
    driver: Driver,
}

impl System {
    fn now_ms(&self) -> u64 {
        self.started.elapsed().as_millis() as u64
    }

    fn send(&mut self, frame: Option<Vec<u8>>) -> io::Result<()> {
        match frame {
            Some(frame) => {
                let (v, w) = self.driver.command();
                println!("init: drive v={v:.2} m/s w={w:.2} rad/s");
                self.mcu.write_all(&frame)
            }
            None => Ok(()),
        }
    }

    fn status(&mut self) {
        let ahead = self.driver.nearest_ahead.take().map_or("-".into(), |m| format!("{m:.2}"));
        let uptime = std::fs::read_to_string("/proc/uptime").unwrap_or_default();
        println!(
            "init: status uptime={} scanner_packets={} mcu_frames={} ahead_m={ahead}",
            uptime.split(' ').next().unwrap_or("?"),
            self.driver.packets,
            self.driver.frames,
        );
    }

    /// Stop the wheels and the turntable, then cut the power.
    fn shut_down(&mut self) -> io::Error {
        let stop = sweepersim_fw_ap::link::velocity(0.0, 0.0);
        let _ = self.mcu.write_all(&stop);
        // Give the MCU the request before the idle line makes it drop input.
        let _ = sys::wait(&mut [], 100);
        mcu_idle(&self.io, true);
        turntable(&self.io, false);
        println!("init: wheels and turntable stopped, powering off");
        sys::power_off()
    }

    fn command(&mut self, line: &str) -> io::Result<()> {
        match line {
            "status" => self.status(),
            "poweroff" => return Err(self.shut_down()),
            "" => {}
            _ => println!("init: commands are status, poweroff, help"),
        }
        Ok(())
    }

    fn run(&mut self) -> io::Result<()> {
        let mut present = false;
        let mut asked = None;
        let mut line = String::new();
        let mut next_status = 1_000;
        let mut buffer = [0u8; 256];
        loop {
            let now = self.now_ms();
            if !present && asked.is_none_or(|at| now >= at + 500) {
                self.mcu.write_all(&VERSION_REQUEST)?;
                asked = Some(now);
            }
            if now >= next_status {
                self.status();
                next_status = now + 1_000;
            }
            let frame = self.driver.cycle(now);
            self.send(frame)?;

            let mut fds = [&self.scanner, &self.mcu, &self.console]
                .map(|f| sys::PollFd { fd: f.as_raw_fd(), events: sys::POLLIN, revents: 0 });
            sys::wait(&mut fds, 20)?;
            if fds[1].revents != 0 {
                let count = self.mcu.read(&mut buffer)?;
                for &byte in &buffer[..count] {
                    match self.driver.mcu_byte(byte) {
                        Some(Event::McuPresent) if !present => {
                            present = true;
                            println!("init: MCU answered");
                            println!("init: ready, press Start");
                        }
                        Some(Event::Panel { keys, bumpers }) => {
                            println!("init: panel keys={keys} bumpers={bumpers}");
                        }
                        _ => {}
                    }
                    // A key counts from the report that carried it.
                    let now = self.now_ms();
                    let frame = self.driver.cycle(now);
                    self.send(frame)?;
                }
            }
            if fds[0].revents != 0 {
                let count = self.scanner.read(&mut buffer)?;
                for &byte in &buffer[..count] {
                    let now = self.now_ms();
                    let frame = self.driver.scanner_byte(byte, now);
                    self.send(frame)?;
                }
            }
            if fds[2].revents != 0 {
                let count = self.console.read(&mut buffer)?;
                for &byte in &buffer[..count] {
                    if byte == b'\n' || byte == b'\r' {
                        let text = std::mem::take(&mut line);
                        self.command(text.trim())?;
                    } else if line.len() < 80 {
                        line.push(char::from(byte));
                    }
                }
            }
        }
    }
}

fn start() -> io::Result<System> {
    sys::mount_on(c"proc", c"/proc")?;
    sys::mount_on(c"sysfs", c"/sys")?;
    sys::mount_on(c"devtmpfs", c"/dev")?;
    let console = sys::open("/dev/console")?;
    sys::adopt_console(&console)?;
    let release = std::fs::read_to_string("/proc/sys/kernel/osrelease")?;
    println!("init: SweeperSim Linux example, kernel {}", release.trim());
    // The console's line discipline delivers whole command lines.
    let console = sys::open("/dev/ttyS0")?;
    let io = sys::Registers::map(PIO_PAGE, 0x2000)?;
    let scanner = sys::open_raw("/dev/ttyS1", sys::B115200)?;
    let mcu = sys::open_raw("/dev/ttyS2", sys::B1152000)?;
    mcu_idle(&io, false);
    turntable(&io, true);
    println!("init: serial ports open, turntable on");
    Ok(System { started: Instant::now(), io, scanner, mcu, console, driver: Driver::default() })
}

/// PID 1 must not exit: the kernel would stop with it, before the console has
/// sent the reason.
fn stay() -> ! {
    loop {
        std::thread::park();
    }
}

fn main() {
    std::panic::set_hook(Box::new(|panic| {
        println!("init: {panic}");
        stay()
    }));
    let error = match start().and_then(|mut system| system.run()) {
        Ok(()) => stay(),
        Err(error) => error,
    };
    println!("init: stopped: {error}");
    stay()
}
