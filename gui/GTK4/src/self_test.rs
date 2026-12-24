// SPDX-License-Identifier: Apache-2.0
use crate::mechanics_page::Choice;
use crate::Shared;
use adw::prelude::*;
use std::cell::RefCell;
use std::rc::Rc;
use std::time::Instant;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::self_test::{Act, Script, Test, MODEL_PICKS};
use sweepersim_gui_shared::Settings;
pub struct SelfTest {
    mode: String,
    models: Choice,
    subjects: Choice,
    play: gtk::Button,
    start: gtk::Button,
    pages: adw::ViewStack,
    stop: gtk::Button,
    plate: gtk::Button,
    begin: Instant,
    at: Instant,
    step: usize,
    held: u64,
    captured: Option<usize>,
    /// The script of the bench, echo and board tests; none runs the native one.
    script: Option<Script>,
}
impl SelfTest {
    pub fn new(
        mode: String,
        models: Choice,
        subjects: Choice,
        play: gtk::Button,
        start: gtk::Button,
        pages: adw::ViewStack,
        stop: gtk::Button,
        plate: gtk::Button,
    ) -> Self {
        let script = match mode.as_str() {
            "bench" => Some(Test::Bench),
            "echo" => Some(Test::Echo),
            "board" => Some(Test::Board),
            _ => None,
        }
        .map(Script::new);
        Self {
            mode,
            models,
            subjects,
            play,
            start,
            pages,
            stop,
            plate,
            begin: Instant::now(),
            at: Instant::now(),
            step: 0,
            held: 0,
            captured: None,
            script,
        }
    }
    fn next(&mut self) {
        self.step += 1;
        self.at = Instant::now();
    }
    pub fn tick(&mut self, s: &Shared, win: &adw::ApplicationWindow) {
        if self.at.elapsed().as_millis() < 160 {
            return;
        }
        let (r, paused, stopped, frames, drawn, scans, history) = {
            let step = self.script.as_ref().map_or(self.step, |x| x.step as usize);
            let st = s.borrow();
            if !st.problem.is_empty() {
                eprintln!("UI test failed at step {step}");
                std::process::exit(2)
            }
            let Some(e) = &st.run else { return };
            (
                e.live,
                e.paused,
                !e.running(),
                st.frames,
                st.drawn,
                e.scans,
                e.view.stats.count,
            )
        };
        if self.begin.elapsed().as_secs() > if self.mode == "board" { 3600 } else { 120 } {
            let step = self.script.as_ref().map_or(self.step, |x| x.step as usize);
            eprintln!("Timeout step {step}");
            std::process::exit(3);
        }
        if let Some(script) = &mut self.script {
            let mut ui = s.borrow_mut();
            let shown = ui.frames >= 2 && ui.drawn == 1;
            let Some(e) = &mut ui.run else { return };
            let echoing = script.test == Test::Echo;
            let step = script.step;
            let act = script.next(e, shown);
            // A step that only notes something is paced like one that acts.
            if script.step != step {
                self.at = Instant::now();
            }
            let Some(act) = act else { return };
            match act {
                Act::Step(size) => {
                    ui.step = choices::STEPS[size];
                    ui.advance();
                }
                Act::Place([x, y, yaw]) => {
                    e.pause_for_pose();
                    e.place(x, y, yaw);
                }
                Act::Drive(speed) => e.drive(speed, 0., false),
                Act::Brake => e.drive(0., 0., true),
                Act::Type(line) => e.uart(line),
                Act::Play => {
                    if echoing {
                        assert!(!std::fs::read_to_string("/proc/self/maps")
                            .unwrap()
                            .contains("libunicorn.so"));
                    }
                    drop(ui);
                    self.play.emit_clicked();
                }
                Act::Clean => {
                    drop(ui);
                    self.start.emit_clicked();
                }
                Act::Map(map) => {
                    ui.view.map = map;
                    ui.view.coverage = map == 0;
                }
                Act::ShowMechanics => {
                    drop(ui);
                    self.pages.set_visible_child_name("mechanics");
                }
                Act::Stop => {
                    drop(ui);
                    self.stop.emit_clicked();
                }
                Act::Pass(what) => {
                    assert!(script.test != Test::Board || ui.mesh_frames > 0);
                    println!("PASS GTK {what}");
                    drop(ui);
                    win.close();
                }
            }
            return;
        }
        if self.mode == "native" && self.at.elapsed().as_millis() > 155 {
            let name = match self.step {
                1 => "simulation",
                2 => "focus",
                10 => "s6",
                13 => "g1",
                16 => "s50",
                36 => "label",
                38 => "dock",
                40 => "compact",
                _ => "",
            };
            if !name.is_empty() && self.captured != Some(self.step) {
                capture(s, win, name);
                self.captured = Some(self.step);
                self.at = Instant::now();
                return;
            }
        }
        match self.step {
            0 if history > 5 && scans > 0 => {
                self.start.emit_clicked();
                self.next()
            }
            1 if r.left > 0 => {
                self.pages.set_visible_child_name("focus");
                self.next()
            }
            2 => {
                self.pages.set_visible_child_name("mechanics");
                self.next()
            }
            3 if frames > 1 => {
                self.play.emit_clicked();
                self.next()
            }
            4 if paused => {
                self.held = r.ticks;
                self.next()
            }
            5..=34 => {
                let i = (self.step - 5) / 3;
                let wanted = MODEL_PICKS[i];
                assert_eq!(r.ticks, self.held);
                match (self.step - 5) % 3 {
                    0 => {
                        self.models.button.emit_clicked();
                    }
                    1 => {
                        assert!(self.models.panel.is_mapped());
                        self.models.rows[wanted.min(3)].emit_clicked();
                    }
                    _ => {
                        if drawn != wanted.max(1) as u32 {
                            return;
                        }
                        assert!(!self.models.panel.is_mapped());
                        println!("Selection {} model {}", i + 1, drawn);
                    }
                }
                self.next()
            }
            35 => {
                self.plate.emit_clicked();
                self.next()
            }
            36 => {
                assert!(s.borrow().camera.plate);
                self.subjects.button.emit_clicked();
                self.next()
            }
            37 => {
                self.subjects.rows[2].emit_clicked();
                self.next()
            }
            38 => {
                assert_eq!(s.borrow().camera.subject, 2);
                self.subjects.rows[1].emit_clicked();
                win.set_default_size(850, 650);
                self.next()
            }
            39 => {
                self.pages.set_visible_child_name("sim");
                self.play.emit_clicked();
                self.next()
            }
            40 if !paused && r.ticks > self.held => {
                self.stop.emit_clicked();
                self.next()
            }
            41 if stopped => {
                s.borrow_mut()
                    .run
                    .as_mut()
                    .unwrap()
                    .verify_recording(false)
                    .unwrap();
                let mut ui = s.borrow_mut();
                ui.restart(Settings::example());
                self.next();
            }
            42 if !stopped && history > 5 && scans > 0 => {
                self.stop.emit_clicked();
                self.next();
            }
            43 if stopped => {
                println!("PASS native GTK Rust, 3 tabs, 10 selections, label, dock, pause, resume, stop and restart");
                win.close();
            }
            _ => {}
        }
    }
}
fn capture(st: &Shared, win: &adw::ApplicationWindow, name: &str) {
    // Screenshots are strictly limited to the built-in public example.
    let s = st.borrow();
    let cfg = &s.settings;
    if cfg.scene != sweepersim_gui_shared::example()
        || cfg.board()
        || cfg.bench()
        || cfg.mcu != sweepersim_gui_shared::library()
        || cfg.nav != sweepersim_gui_shared::library()
    {
        return;
    }
    drop(s);
    let output = sweepersim_gui_shared::check_output().join("gtk-checks");
    if std::fs::create_dir_all(&output).is_err() {
        return;
    }
    let Some(clock) = win.frame_clock() else {
        return;
    };
    let weak = win.downgrade();
    let path = output.join(format!("{name}.png"));
    let handler = Rc::new(RefCell::new(None));
    let hold = handler.clone();
    let id = clock.connect_after_paint(move |clock| {
        if let Some(id) = hold.take() {
            clock.disconnect(id);
        }
        let Some(win) = weak.upgrade() else { return };
        let paint = gtk::WidgetPaintable::new(Some(&win));
        let snap = gtk::Snapshot::new();
        paint.snapshot(&snap, win.width() as f64, win.height() as f64);
        if let (Some(node), Some(renderer)) = (snap.to_node(), win.renderer()) {
            let texture = renderer.render_texture(&node, None);
            texture.save_to_png(&path).unwrap();
        }
    });
    handler.replace(Some(id));
    win.queue_draw();
}

pub use sweepersim_gui_shared::settings::fixture;
