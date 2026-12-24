// SPDX-License-Identifier: Apache-2.0
//! The tests the program runs on itself when the command line asks for one.

use crate::stage;
use crate::{fail, get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::NumberBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::Slider;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::HZ;
use windows_core::Result;
use windows_core::HSTRING;

impl Screen {
    /// One tick of the self-test the command line asked for.
    pub(crate) fn test_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        if self.begin.elapsed().as_secs() > (if self.board_probe { 3600 } else { 55 })
            || !s.error.is_empty()
            || !self.problem.is_empty()
        {
            eprintln!("WinUI test failed at {step} {}", self.problem);
            std::process::exit(2);
        }
        if self.board_probe {
            self.probe_step(step)
        } else if s.config.bench() {
            self.bench_step(step)
        } else if s.config.board() {
            self.board_step(step)
        } else {
            self.native_step(step)
        }
    }
    /// The long test of a prepared board.
    pub(crate) fn probe_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        let r = s.live;
        let seconds = r.ticks as f64 / HZ;
        if seconds >= self.milestone as f64 {
            println!("Board T+{} s", self.milestone);
            self.milestone += 30;
        }
        if let Some((x, y, a)) = self.origin {
            self.motion[0] |= (r.x - x).hypot(r.y - y) > 0.05;
            self.motion[1] |= (r.yaw - a).abs() > 0.05;
        }
        match step {
            0 if seconds >= 15. => {
                if !self.scene_canvas.loaded() {
                    return Err(fail(&s::fault_missing_house_mesh()));
                }
                get::<ComboBox>(&self.root, "MapMode")?.SetSelectedIndex(3)?;
            }
            1 if seconds >= 30.
                && matches!(
                    s.reference,
                    sweepersim_gui_shared::reference::Reference::Ready(_)
                ) =>
            {
                get::<ComboBox>(&self.root, "MapMode")?.SetSelectedIndex(0)?;
                self.scene_view.coverage = true;
            }
            2 if seconds >= 120. => {
                self.origin = Some((r.x, r.y, r.yaw));
                self.click("Start")?;
            }
            3 if seconds >= 155.
                && self.motion == [true, true]
                && r.left > 0
                && r.right > 0
                && r.imu_hz > 0
                && s.scans > 0
                && !s.view.grid.is_empty()
                && !s.linux.is_empty()
                && !s.stm.is_empty() =>
            {
                self.click("Mech")?;
            }
            4 if self.stage.drawn == 1 && self.stage.frames >= 2 && self.stage.variation > 500 => {
                self.click("Play")?
            }
            5 if s.paused => self.held = r.ticks,
            6 if s.paused && r.ticks == self.held => self.click("Play")?,
            7 if !s.paused && r.ticks > self.held => self.click("Stop")?,
            8 if !s.running() => {
                self.sim.verify_recording(true).map_err(fail)?;
                println!("PASS WinUI board, 3D room and robot, reference, movement, encoders, SLAM, IMU, UART, pause, resume, TLM2, power, both compasses");
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of the MCU bench.
    pub(crate) fn bench_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        match step {
            0 if s.has_registers() => self.click("Step")?,
            1 if s.live.ticks == 72000 => {
                get::<ComboBox>(&self.root, "Duration")?.SetSelectedIndex(1)?;
                self.click("Step")?;
            }
            2 if s.live.ticks == 72072 => {
                self.click("Pose")?;
                for (id, value) in [("PosX", 1.), ("PosY", 1.2), ("Heading", 0.)] {
                    get::<NumberBox>(&self.root, id)?.SetValue2(value)?;
                }
                self.click("Place")?;
            }
            3 if s.paused && (s.live.x - 1.).abs() < 0.001 => {
                get::<Slider>(&self.root, "Velocity")?.SetValue2(150.)?;
                self.click("Drive")?;
            }
            4 if s.live.ticks > 72072 && s.drive_confirmed(150., 0.) => self.click("Brake")?,
            5 if s.drive_confirmed(0., 0.)
                && get::<Slider>(&self.root, "Velocity")?.Value()? == 0. =>
            {
                self.click("Stop")?
            }
            6 if !s.running() => {
                println!(
                    "PASS Rust WinUI 3, STM32 bench 1 ms + 1 µs, pose, drive, brake, shutdown"
                );
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of a board with the external worker.
    pub(crate) fn board_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        match step {
            0 if !s.stm.is_empty() && s.live.sequence != 0 => {
                get::<TextBox>(&self.root, "Input")?.SetText(&HSTRING::from("SweeperSim"))?;
                self.click("Send")?;
            }
            1 if s.linux.iter().any(|l| l.contains("SweeperSim"))
                && s.counts[10] >= 8
                && s.counts[11] >= 8 =>
            {
                if unsafe {
                    windows::Win32::System::LibraryLoader::GetModuleHandleW(windows_core::w!(
                        "unicorn.dll"
                    ))
                }
                .is_ok()
                {
                    return Err(fail("Unicorn loaded in UI process"));
                }
                self.click("Play")?;
            }
            2 if s.paused => self.held = s.live.ticks,
            3 if s.paused && s.live.ticks == self.held => self.click("Play")?,
            4 if !s.paused && s.live.ticks > self.held => self.click("Stop")?,
            5 if !s.running() => {
                self.sim.verify_recording(false).map_err(fail)?;
                println!("PASS Rust WinUI 3, external Unicorn worker, UART0 echo, USART1, pause, resume, TLM2, shutdown");
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// The test of the default, native session.
    pub(crate) fn native_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        let pick = get::<ComboBox>(&self.root, "Models")?;
        match step {
            0 if self.frames > 1 && s.scans > 0 => self.click("Start")?,
            1 if s.live.left > 0 => self.click("Play")?,
            2..=11 if s.paused => {
                if self.view != 2 {
                    self.click("Mech")?;
                }
                let picks: [i32; 10] = [4, 2, 4, 1, 1, 0, 2, 4, 2, 1];
                if step > 2 {
                    let expect = picks[(step - 3) as usize].max(1);
                    if self.stage.drawn != expect as u32
                        || self.stage.frames <= self.shown
                        || self.stage.variation < 500
                    {
                        return Ok(false);
                    }
                }
                self.shown = self.stage.frames;
                let id = picks[(step - 2) as usize].min(3);
                pick.SetSelectedIndex(id)?;
                if pick.SelectedIndex()? != id {
                    return Err(fail("Incorrect combo box selection"));
                }
            }
            12 if s.paused
                && self.stage.drawn == 1
                && self.stage.frames > self.shown
                && self.stage.variation > 500 =>
            {
                self.click("InspectWindow")?;
                self.click("ScopeWindow")?;
                self.click("Label")?;
                self.shown = self.stage.frames;
            }
            13 if self.stage.frames > self.shown + 1 && self.stage.variation > 500 => {
                get::<ComboBox>(&self.root, "Subject")?.SetSelectedIndex(2)?;
                self.shown = self.stage.frames;
            }
            14 if self.stage.frames > self.shown + 1 && self.stage.variation > 500 => {
                self.click("Play")?
            }
            15 if !s.paused => {
                if self.detached_plot().is_none() || self.inspector.is_none() {
                    return Err(fail("Detached windows did not open"));
                }
                self.close_panels();
                self.click("Focus")?;
                self.click("Stop")?;
            }
            16 if !s.running() => {
                self.sim.verify_recording(false).map_err(fail)?;
                stage::Stage::check_scene().map_err(fail)?;
                self.arrange(true, true)?;
                if get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "DockPage")?
                    .Visibility()?
                    != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible
                {
                    return Err(fail("Dock did not collapse to pages"));
                }
                self.arrange(false, false)?;
                self.click("Settings")?;
                self.click("Example")?;
                if get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "Setup")?
                    .Visibility()?
                    != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible
                {
                    return Err(fail("Missing settings"));
                }
                self.click("Cancel")?;
                println!("PASS Rust WinUI 3, TLM1, settings, detached inspector and analyzer, 10 selections, D3D11 room resize and three models, label, dock, native session, scans, motion, pause, resume, stop, {} 3D frames",self.stage.frames);
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
}
