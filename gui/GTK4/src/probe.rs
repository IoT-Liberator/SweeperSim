// SPDX-License-Identifier: Apache-2.0
use super::*;
use controls::Choice;
pub struct Probe {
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
    origin: Option<(f64, f64, f64)>,
    moved: bool,
    turned: bool,
}
impl Probe {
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
            origin: None,
            moved: false,
            turned: false,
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
        let (r, paused, stopped, frames, drawn, scans, grid, history) = {
            let st = s.borrow();
            if !st.problem.is_empty() {
                eprintln!("UI test failed at step {}", self.step);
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
                !e.view.grid.is_empty(),
                e.view.stats.count,
            )
        };
        if self.begin.elapsed().as_secs() > if self.mode == "board" { 3600 } else { 120 } {
            eprintln!("Timeout step {}", self.step);
            std::process::exit(3);
        }
        if self.mode == "bench" {
            if self.step == 0 && s.borrow().run.as_ref().is_some_and(|e| e.has_registers()) {
                s.borrow_mut().advance();
                self.next();
            } else if self.step == 1 && r.ticks == 72000 {
                let mut ui = s.borrow_mut();
                ui.step = 72;
                ui.advance();
                self.next()
            } else if self.step == 2 && r.ticks == 72072 {
                let mut ui = s.borrow_mut();
                let e = ui.run.as_mut().unwrap();
                e.pause_for_pose();
                e.place(1., 1.2, 0.);
                self.next()
            } else if self.step == 3 && (r.x - 1.).abs() < 0.001 {
                s.borrow_mut().run.as_mut().unwrap().drive(150., 0., false);
                self.next()
            } else if self.step == 4
                && r.ticks > 72072
                && s.borrow()
                    .run
                    .as_ref()
                    .is_some_and(|e| e.drive_confirmed(150., 0.))
            {
                s.borrow_mut().run.as_mut().unwrap().drive(0., 0., true);
                self.next()
            } else if self.step == 5
                && s.borrow()
                    .run
                    .as_ref()
                    .is_some_and(|e| e.drive_confirmed(0., 0.))
            {
                self.stop.emit_clicked();
                self.next()
            } else if self.step == 6 && stopped {
                println!("PASS STM32 bench 1 ms and 1 µs steps, pose, drive, brake");
                win.close();
            }
            return;
        }
        if self.mode == "echo" {
            let mut u = s.borrow_mut();
            let e = u.run.as_mut().unwrap();
            match self.step {
                0 if !e.stm.is_empty() && r.sequence != 0 => {
                    e.uart("SweeperSim");
                    self.next()
                }
                1 if e.linux.iter().any(|v| v.contains("SweeperSim"))
                    && e.counts[10] >= 8
                    && e.counts[11] >= 8 =>
                {
                    assert!(!std::fs::read_to_string("/proc/self/maps")
                        .unwrap()
                        .contains("libunicorn.so"));
                    e.toggle();
                    self.next()
                }
                2 if paused => {
                    self.held = r.ticks;
                    self.next()
                }
                3 if paused => {
                    assert_eq!(self.held, r.ticks);
                    e.toggle();
                    self.next()
                }
                4 if !paused && r.ticks > self.held => {
                    e.stop();
                    self.next()
                }
                5 if stopped => {
                    e.verify_recording(false).unwrap();
                    println!("PASS external worker, UART0 echo, USART1, pause, resume, TLM2 and shutdown");
                    drop(u);
                    win.close()
                }
                _ => {}
            }
            return;
        }
        if self.mode == "board" {
            let t = r.ticks as f64 / HZ;
            if t >= self.held as f64 {
                println!("Board T+{} s", t as u64);
                self.held += 30;
            }
            if t >= 30. && self.step == 0 {
                s.borrow_mut().floor.map = 3;
            }
            if let Some((x, y, a)) = self.origin {
                self.moved |= (r.x - x).hypot(r.y - y) > 0.05;
                self.turned |= (r.yaw - a).abs() > 0.05;
            }
            match self.step {
                0 if t >= 120. => {
                    if s.borrow().run.as_ref().unwrap().plan.mesh.is_some() {
                        let st = s.borrow();
                        match &st.run.as_ref().unwrap().reference {
                            sweepersim_desktop::reference::Reference::Ready(m) => {
                                assert!(m.cells.contains(&1) && m.cells.contains(&2))
                            }
                            _ => panic!("Incomplete LiDAR reference"),
                        }
                    }
                    s.borrow_mut().floor.map = 0;
                    self.origin = Some((r.x, r.y, r.yaw));
                    self.start.emit_clicked();
                    self.next()
                }
                1 if t > 155.
                    && self.moved
                    && self.turned
                    && grid
                    && scans > 0
                    && r.left > 0
                    && r.right > 0 =>
                {
                    self.pages.set_visible_child_name("mechanics");
                    self.next()
                }
                2 if frames >= 2 && drawn == 1 => {
                    self.play.emit_clicked();
                    self.next()
                }
                3 if paused => {
                    self.play.emit_clicked();
                    self.next()
                }
                4 if !paused => {
                    self.stop.emit_clicked();
                    self.next()
                }
                5 if stopped => {
                    let mut st = s.borrow_mut();
                    let frames = st.mesh_frames;
                    let e = st.run.as_mut().unwrap();
                    if !e.config.record.as_os_str().is_empty() {
                        e.verify_recording(e.config.power).unwrap();
                    }
                    assert!(frames > 0 && r.imu_hz > 0 && !e.stm.is_empty() && !e.linux.is_empty());
                    println!("PASS GTK Rust board, room mesh, movement, encoders, SLAM, IMU, UART, control and stop");
                    drop(st);
                    win.close()
                }
                _ => {}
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
        const PICKS: [usize; 10] = [4, 2, 4, 1, 1, 0, 2, 4, 2, 1];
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
                let wanted = PICKS[i];
                assert_eq!(r.ticks, self.held);
                match (self.step - 5) % 3 {
                    0 => {
                        if !pointer(&self.models.button, win) {
                            self.models.button.emit_clicked()
                        }
                    }
                    1 => {
                        assert!(self.models.panel.is_mapped());
                        if !pointer(&self.models.rows[wanted.min(3)], win) {
                            self.models.rows[wanted.min(3)].emit_clicked();
                        }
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
// An optional external XTEST driver clicks the widget in a private Xvfb display.
// This process only reports positions during the built-in synthetic probe.
fn pointer(widget: &impl IsA<gtk::Widget>, win: &adw::ApplicationWindow) -> bool {
    if std::env::var("SWEEPERSIM_XVFB_POINTER").as_deref() != Ok("1") {
        return false;
    }
    assert_eq!(std::env::var("GDK_BACKEND").as_deref(), Ok("x11"));
    let rect = widget.compute_bounds(win).expect("mapped selector");
    let scale = win.scale_factor() as f32;
    let x = ((rect.x() + 0.5 * rect.width()) * scale).round() as i32;
    let y = ((rect.y() + 0.5 * rect.height()) * scale).round() as i32;
    println!("GTK_PICK {x} {y}");
    true
}
fn capture(st: &Shared, win: &adw::ApplicationWindow, name: &str) {
    // Screenshots are strictly limited to the built-in public example.
    let s = st.borrow();
    let cfg = &s.settings;
    if cfg.scene != sweepersim_desktop::example()
        || cfg.board()
        || cfg.bench()
        || cfg.mcu != sweepersim_desktop::library()
        || cfg.nav != sweepersim_desktop::library()
    {
        return;
    }
    drop(s);
    let output = sweepersim_desktop::check_output().join("gtk-checks");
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

pub use sweepersim_desktop::desktop::fixture;
