// SPDX-License-Identifier: Apache-2.0
//! The tests the program runs on itself when the command line asks for one.

use crate::stage;
use crate::{fail, get, Screen};
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::NumberBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::Slider;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::self_test::{Act, Test, MODEL_PICKS};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::Settings;
use windows_core::Result;
use windows_core::HSTRING;

impl Screen {
    /// One tick of the self-test the command line asked for.
    pub(crate) fn test_step(&mut self, step: u32) -> Result<bool> {
        let long = self.script.as_ref().is_some_and(|x| x.test == Test::Board);
        let step = self.script.as_ref().map_or(step, |x| x.step);
        if self.begin.elapsed().as_secs() > (if long { 3600 } else { 55 })
            || !self.sim.error.is_empty()
            || !self.host.problem.is_empty()
        {
            let (problem, error) = (&self.host.problem, &self.sim.error);
            eprintln!("WinUI test failed at {step} {problem} {error}");
            crate::window::exit(2);
        }
        let done = match self.script {
            Some(_) => self.script_step(),
            None => self.native_step(step),
        };
        // An error that a timer returns ends the program without a word.
        done.or_else(|error| {
            eprintln!("WinUI test failed at {step}: {error}");
            crate::window::exit(2)
        })
    }
    /// One tick of a shared script, done through the window's controls.
    pub(crate) fn script_step(&mut self) -> Result<bool> {
        let shown = self.stage.drawn == 1 && self.stage.frames >= 2 && self.stage.variation > 500;
        let Some(script) = &mut self.script else {
            return Ok(false);
        };
        let test = script.test;
        let Some(act) = script.next(&mut self.sim, shown) else {
            return Ok(false);
        };
        let slider = |name| get::<Slider>(&self.root, name);
        match act {
            Act::Step(size) => {
                get::<ComboBox>(&self.root, "Duration")?.SetSelectedIndex(size as i32)?;
                self.click("Step")?;
            }
            Act::Place(pose) => {
                self.click("Pose")?;
                for (id, value) in ["PosX", "PosY", "Heading"].into_iter().zip(pose) {
                    get::<NumberBox>(&self.root, id)?.SetValue2(value)?;
                }
                self.click("Place")?;
            }
            Act::Drive(speed) => {
                slider("Velocity")?.SetValue2(speed)?;
                self.click("Drive")?;
            }
            Act::Brake => self.click("Brake")?,
            Act::Type(line) => {
                get::<TextBox>(&self.root, "Input")?.SetText(&HSTRING::from(line))?;
                self.click("Send")?;
            }
            Act::Play => {
                if test == Test::Echo
                    // SAFETY: the module name is a NUL-terminated literal.
                    && unsafe {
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
            Act::Clean => self.click("KeyStart")?,
            Act::Map(map) => {
                if !self.scene_canvas.loaded() && map == 3 {
                    return Err(fail(&s::fault_missing_house_mesh()));
                }
                get::<ComboBox>(&self.root, "MapMode")?.SetSelectedIndex(map as i32)?;
                for brush in [Layer::MainBrush, Layer::SideBrush] {
                    self.set_checked(brush.key(), map == 0)?;
                }
            }
            Act::ShowModel => self.click("Model")?,
            Act::Stop => self.click("Stop")?,
            Act::Pass(what) => {
                self.click("AnalyzerWindow")?;
                self.check_analyzer_window()?;
                println!("PASS Rust WinUI 3 {what}");
                return Ok(true);
            }
        }
        Ok(false)
    }
    /// The test of the default, native session.
    pub(crate) fn native_step(&mut self, step: u32) -> Result<bool> {
        let s = &self.sim;
        let pick = get::<ComboBox>(&self.root, "Models")?;
        match step {
            0 if self.frames > 1 && s.has_scanned() => self.click("KeyStart")?,
            1 if s.live.pulses[0] > 0 => {
                self.click("Physics")?;
                self.click("Play")?;
            }
            // The robot's column stands beside the graphs, then the model.
            2 if s.paused => {
                self.check_column()?;
                self.click("Model")?;
                self.click("Play")?;
            }
            3 if !s.paused => self.click("Stop")?,
            // The picker is there once no run is.
            4..=13 if !s.running() => {
                let picks = MODEL_PICKS.map(|pick| pick as i32);
                if step > 4 {
                    let expect = picks[(step - 5) as usize].max(1);
                    if self.stage.drawn != expect as u32
                        || self.stage.frames <= self.frames_at_last_step
                        || self.stage.variation < 500
                    {
                        return Ok(false);
                    }
                    self.check_column()?;
                }
                self.frames_at_last_step = self.stage.frames;
                let id = picks[(step - 4) as usize].min(3);
                pick.SetSelectedIndex(id)?;
                if pick.SelectedIndex()? != id {
                    return Err(fail("Incorrect combo box selection"));
                }
            }
            14 if !s.running()
                && self.stage.drawn == 1
                && self.stage.frames > self.frames_at_last_step
                && self.stage.variation > 500 =>
            {
                self.click("InspectWindow")?;
                // A run without one answers the click with a sentence.
                if self.sim.parts.logic_analyzer {
                    self.click("AnalyzerWindow")?;
                }
                self.click("Label")?;
                self.frames_at_last_step = self.stage.frames;
            }
            15 if self.stage.frames > self.frames_at_last_step + 1
                && self.stage.variation > 500 =>
            {
                if self.inspector.is_none() {
                    return Err(fail("The inspector's window did not open"));
                }
                self.check_analyzer_window()?;
                self.close_tool_windows();
                self.click("Focus")?;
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
                let mut example = Settings::default_scene();
                example.fill_offered();
                self.populate(&example)?;
                if get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, "Setup")?
                    .Visibility()?
                    != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible
                {
                    return Err(fail("Missing settings"));
                }
                self.click("Cancel")?;
                println!("PASS Rust WinUI 3, TLM1, settings, detached inspector, 10 selections, D3D11 room resize and three models, label, native session, scans, motion, pause, resume, stop, {} 3D frames",self.stage.frames);
                return Ok(true);
            }
            _ => return Ok(false),
        }
        self.test = Some(step + 1);
        Ok(false)
    }
    /// Its window opens for a run with an analyzer, and for no other.
    fn check_analyzer_window(&self) -> Result<()> {
        if self.analyzer.is_some() != self.sim.parts.logic_analyzer {
            return Err(fail("Analyzer window open against what this run has"));
        }
        Ok(())
    }
    fn check_column(&self) -> Result<()> {
        for name in ["RobotPanel", "Telemetry", "JointsPanel"] {
            let panel = get::<naui_winui3::Microsoft::UI::Xaml::UIElement>(&self.root, name)?;
            if panel.Visibility()? != naui_winui3::Microsoft::UI::Xaml::Visibility::Visible {
                return Err(fail("A view lacks the robot's column"));
            }
        }
        Ok(())
    }
}
