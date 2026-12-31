// SPDX-License-Identifier: Apache-2.0
//! The main window: its pages and what the timer refreshes in them.
use crate::awake::Awake;
use crate::dock::{analyzer, consoles, dock, Analyzer, Consoles, Dock};
use crate::map_windows::map_window_controls;
use crate::mcu_page::{focus_page, Focus};
use crate::menu::{menu, PartsMenu};
use crate::model_page::{model_page, ModelPage};
use crate::opened;
use crate::physics_page::{physics_page, PhysicsPage};
use crate::refresh::Choices;
use crate::scenes::Scenes;
use crate::self_test;
use crate::simulation_page::{
    column_split, joints_card, robot_card, scene_view, telemetry_card, RobotCard, ScenePane,
    TelemetryCard,
};
use crate::widgets::{action, bx, combo, label, pad, scroll, strs, tip, update_text};
use crate::{Shared, State};
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use gtk::{gio, glib};
use std::cell::Cell;
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;
use std::time::{Duration, Instant};
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::fixed_speed;
use sweepersim_gui_shared::parts::{command_title, Parts};
use sweepersim_gui_shared::preferences::{Preferences, Saver};
use sweepersim_gui_shared::refresh::{Due, Pace, Shown};
use sweepersim_gui_shared::robot_model;
use sweepersim_gui_shared::shortcuts::Command;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{OpenedFile, Settings};

/// How often the window looks for what is new while nothing moves. A moving run
/// is followed frame by frame.
const IDLE_POLL: Duration = Duration::from_millis(32);

/// The monitors' sizes, in the units of a window's.
fn screens() -> Vec<(f64, f64)> {
    let Some(display) = gtk::gdk::Display::default() else {
        return Vec::new();
    };
    let monitors = display.monitors();
    (0..monitors.n_items())
        .filter_map(|i| monitors.item(i).and_downcast::<gtk::gdk::Monitor>())
        .map(|monitor| {
            let area = monitor.geometry();
            (area.width().into(), area.height().into())
        })
        .collect()
}

pub(super) fn build(
    app: &adw::Application,
    opts: Settings,
    check: Option<String>,
    kept: Preferences,
    saver: Option<Arc<Saver>>,
    robot: Option<OpenedFile>,
) {
    let state = Rc::new(RefCell::new(State::new(opts, check.is_some())));
    let win = adw::ApplicationWindow::builder()
        .application(app)
        .title("SweeperSim")
        .default_width(1440)
        .default_height(900)
        .build();
    if let Some(frame) = kept.window.and_then(|frame| frame.within(&screens())) {
        win.set_default_size(frame.width as i32, frame.height as i32);
        if frame.maximized {
            win.maximize();
        }
    }
    if check.as_deref() == Some("native") && std::env::var_os("SWEEPERSIM_TEST_DARK").is_some() {
        adw::StyleManager::default().set_color_scheme(adw::ColorScheme::ForceDark)
    }
    let css = gtk::CssProvider::new();
    // The shadow nobody sees: GTK clears a changed text by its own edge, a pixel
    // short of some letters' tops, and left a dash where a slash had stood.
    css.load_from_string(".secondary {color: alpha(@window_fg_color,0.82);} .tile { background-color: alpha(@window_fg_color,0.045); padding: 5px 8px; border-radius: 6px; } .inset { padding: 10px 12px; } .console {font-size:0.88em;} label.monospace, label.numeric {text-shadow: 0 0 2px alpha(@window_bg_color,0.01);} box.over-scene, menubutton.over-scene > button {background-color:@popover_bg_color;color:@popover_fg_color;} .card togglebutton:checked {background-color:@accent_bg_color;color:@accent_fg_color;} ");
    gtk::style_context_add_provider_for_display(
        &gtk::prelude::WidgetExt::display(&win),
        &css,
        gtk::STYLE_PROVIDER_PRIORITY_APPLICATION,
    );
    let shell = shell(&state, &win);
    let pages = &shell.pages;
    let mut areas = Vec::new();
    let pane = scene_view(&state, &win, pages);
    let card = robot_card(&state, &mut areas);
    let telemetry = telemetry_card(&state, &win, &card.details);
    let maps = map_window_controls(&state, &win, &pane.extra);
    let joints = joints_card(&card.details);
    let column = scroll(&card.details);
    let sidebar = column_split(&pane.card);
    sidebar.set_sidebar(Some(&column));
    pane.page.append(&sidebar);

    let focus = focus_page(&state, &win, pages, &mut areas);
    let model = model_page(&state, &win, pages, &sidebar);
    let physics = physics_page(&state, pages, &mut areas, &sidebar);
    let consoles = consoles(&state);
    let analyzer = analyzer(&state, &mut areas);
    let dock = dock();
    shell.body.set_end_child(Some(&dock.dock));
    win.set_size_request(790, 640);
    let breakpoint = adw::Breakpoint::new(adw::BreakpointCondition::new_length(
        adw::BreakpointConditionLengthType::MaxWidth,
        1089.,
        adw::LengthUnit::Px,
    ));
    breakpoint.add_setter(&sidebar, "collapsed", Some(&true.to_value()));
    breakpoint.add_setter(&shell.mobile, "reveal", Some(&true.to_value()));
    breakpoint.add_setter(&shell.switcher, "visible", Some(&false.to_value()));
    win.add_breakpoint(breakpoint);
    let scenes = Scenes::new(&win, &state, kept, saver);
    let (menu, parts_menu) = menu(app, &win, &state, pages, &sidebar, &scenes, &analyzer);
    let stop_action = win
        .lookup_action("stop")
        .and_downcast::<gio::SimpleAction>()
        .expect("the menu's Stop");
    shell.header.pack_end(&menu);
    shell.header.pack_end(&shell.sync);
    let (st, kept) = (state.clone(), scenes.clone());
    win.connect_close_request(move |win| {
        let win = win.downcast_ref().expect("the main window");
        kept.remember_window(win);
        let mut s = st.borrow_mut();
        if s.busy() {
            s.close();
            glib::Propagation::Stop
        } else {
            glib::Propagation::Proceed
        }
    });
    if state.borrow().host.settings.bench() {
        pages.set_visible_child_name("focus");
    }
    let ui = Ui {
        shell,
        pane,
        maps,
        card,
        telemetry,
        sidebar,
        column,
        joints,
        focus,
        model,
        physics,
        consoles,
        analyzer,
        dock,
        areas,
        parts_menu,
        scenes,
        stop_action,
    };
    let pages = ui.shell.pages.clone();
    opened::drop_target(&state, &win, &pages);
    ui.run(state.clone(), win.clone(), check);
    if let Some(file) = robot {
        opened::open(&state, &win, &pages, file);
    }
}

/// A pause in drawing, once a second while a run moves, for what GTK leaves for
/// an idle moment. Where frames take longer than the screen's, as without a
/// graphics driver, that moment would not come before the run stops, and what
/// waits to be freed would pile up.
#[derive(Default)]
struct Rest {
    /// When the latest pause began, or the run began to move.
    since: Cell<Option<Instant>>,
    waiting: Rc<Cell<bool>>,
}

impl Rest {
    const EVERY: Duration = Duration::from_secs(1);
    /// The longest the picture may stand still.
    const LONGEST: Duration = Duration::from_millis(100);

    fn wanted(&self, moving: bool, now: Instant) -> bool {
        if !moving {
            self.since.set(None);
            return false;
        }
        let since = self.since.get().unwrap_or(now);
        self.since.set(Some(since));
        if now - since < Self::EVERY {
            return self.waiting.get() && now - since < Self::LONGEST;
        }
        self.since.set(Some(now));
        if !self.waiting.replace(true) {
            let waiting = self.waiting.clone();
            // After everything else that waits for an idle moment.
            glib::idle_add_local_full(glib::Priority::LOW, move || {
                waiting.set(false);
                glib::ControlFlow::Break
            });
        }
        true
    }
}

/// The widgets the timer reads and refreshes.
pub(crate) struct Ui {
    shell: Shell,
    pane: ScenePane,
    /// What shows the robot's own map.
    maps: [gtk::Widget; 2],
    card: RobotCard,
    telemetry: TelemetryCard,
    sidebar: adw::OverlaySplitView,
    /// The robot's column, which every page but MCU Focus shares.
    column: gtk::ScrolledWindow,
    /// Its section of joint values: the card and what it says.
    joints: (gtk::Box, gtk::Label),
    focus: Focus,
    model: ModelPage,
    physics: PhysicsPage,
    consoles: Consoles,
    analyzer: Analyzer,
    dock: Dock,
    areas: Vec<gtk::DrawingArea>,
    parts_menu: PartsMenu,
    scenes: Scenes,
    /// The menu's Stop, enabled while there is something to stop.
    stop_action: gio::SimpleAction,
}

impl Ui {
    /// Polls the session and draws what changed: from a timer, and while a run
    /// moves at each frame of the window.
    fn run(self, state: Shared, win: adw::ApplicationWindow, check: Option<String>) {
        let weak = win.downgrade();
        let mut last = Instant::now();
        let mut version = 0;
        let mut pace = Pace::default();
        let mut preview = None;
        let compact = Cell::new(None);
        let mut self_test = check.map(|mode| {
            self_test::SelfTest::new(
                mode,
                self.model.models.clone(),
                self.joints.0.clone(),
                self.shell.play.clone(),
                self.card.key_buttons[0].clone(),
                self.shell.pages.clone(),
                self.shell.stop.clone(),
                self.model.plate.clone(),
            )
        });
        let rest = Rest::default();
        let app = win
            .application()
            .and_downcast::<adw::Application>()
            .expect("the window's application");
        let mut awake = Awake::default();
        // True while the run moves.
        let turn = Rc::new(RefCell::new(move || {
            let Some(win) = weak.upgrade() else {
                return None;
            };
            let now = Instant::now();
            if version != state.borrow().version {
                version = state.borrow().version;
                // A start that failed leaves the controls as they are.
                if state.borrow().host.failure().is_none() {
                    self.new_session(&state);
                }
                self.scenes.opened();
            }
            self.arrange(&win, &compact);
            let moving = {
                let mut s = state.borrow_mut();
                s.poll((now - last).as_secs_f64().min(0.1));
                last = now;
                // After the poll: a start clears what was said before.
                if let Some(why) = self.scenes.failure() {
                    s.host.problem = why;
                }
                if s.host.closed(s.run.as_ref()) {
                    drop(s);
                    awake.hold(&app, &win, false);
                    win.close();
                    return None;
                }
                awake.hold(&app, &win, s.host.keeps_awake(s.run.as_ref()));
                self.enable(&mut s);
                self.pane.standing.show(&s);
                let hint = s.run.as_ref().and_then(|run| self.scenes.first_run(run));
                self.pane.tell(hint);
                let moving = s.run.as_ref().is_some_and(|e| e.running() && !e.paused);
                let due = if rest.wanted(moving, now) {
                    Due::default()
                } else {
                    let choices = Choices::of(&s, &self, compact.get() == Some(true));
                    pace.due(choices, s.run.as_ref().map(Shown::of), now)
                };
                if due.scene {
                    self.pane.mesh_area.queue_render();
                    self.pane.canvas.queue_draw();
                }
                // A preview turns its rollers without a run.
                let turning = Some(s.preview);
                if due.scene || preview != turning {
                    preview = turning;
                    self.model.stage.queue_render();
                }
                if due.rest {
                    for area in &self.areas {
                        area.queue_draw();
                    }
                    self.refresh(&s);
                }
                moving
            };
            if let Some(test) = &mut self_test {
                test.tick(&state, &win);
            }
            Some(moving)
        }));
        let window = win.downgrade();
        let ticking = Rc::new(Cell::new(false));
        glib::timeout_add_local(IDLE_POLL, move || {
            let Some(moving) = (turn.borrow_mut())() else {
                return glib::ControlFlow::Break;
            };
            if let Some(win) = window.upgrade().filter(|_| moving && !ticking.get()) {
                ticking.set(true);
                let (turn, ticking) = (turn.clone(), ticking.clone());
                win.add_tick_callback(move |_, _| {
                    if (turn.borrow_mut())() == Some(true) {
                        glib::ControlFlow::Continue
                    } else {
                        ticking.set(false);
                        glib::ControlFlow::Break
                    }
                });
            }
            glib::ControlFlow::Continue
        });
        win.present();
    }

    /// The pages in front: of the window, of the analyzer and of the narrow dock.
    pub(crate) fn visible_pages(&self) -> [Option<glib::GString>; 3] {
        [
            self.shell.pages.visible_child_name(),
            self.analyzer.trace.visible_child_name(),
            self.dock.narrow.visible_child_name(),
        ]
    }

    /// The controls after a session was replaced.
    fn new_session(&self, state: &Shared) {
        let area = &self.pane.mesh_area;
        let models = &self.model.models.button;
        let (seek, review) = (&self.physics.seek, &self.analyzer.review);
        let pages = &self.shell.pages;
        area.set_visible(!state.borrow().mesh.is_empty());
        models.set_label(&format!("{}  ▾", s::model_follow()));
        seek.set_value(1.);
        review.set_value(1.);
        if state.borrow().host.settings.bench() {
            pages.set_visible_child_name("focus");
        }
        // The sliders tell their handlers: the state is not borrowed then.
        let range = state.borrow().run.as_ref().map(|run| run.drive_range());
        if let Some((forward, turn)) = range {
            for (scale, most) in self.focus.setpoints.iter().zip([forward, turn]) {
                scale.set_value(0.);
                scale.set_range(-most, most);
            }
        }
    }

    /// Wide or narrow layout, and what the visible page needs.
    fn arrange(&self, win: &adw::ApplicationWindow, compact: &Cell<Option<bool>>) {
        let pages = &self.shell.pages;
        let models = &self.model.models.button;
        let diagram = &self.focus.diagram;
        let Dock {
            dock,
            wide,
            narrow,
            tabs,
            bins,
            slots,
        } = &self.dock;
        let sidebar = &self.sidebar;
        let widgets = [
            &self.consoles.linux_panel,
            &self.consoles.mcu_panel,
            &self.analyzer.logic,
        ];
        let small = win.width() < 1090;
        let homeless = self.analyzer.logic.parent().is_none();
        if compact.replace(Some(small)) != Some(small) || homeless {
            sidebar.set_show_sidebar(!small);
            diagram.set_visible(!small);
            for b in bins.iter().chain(slots) {
                b.set_child(gtk::Widget::NONE);
            }
            // A detached panel stays in its window, which hands it back.
            let docked = widgets
                .iter()
                .enumerate()
                .filter(|(_, p)| p.parent().is_none());
            for (i, panel) in docked {
                (if small { &slots } else { &bins })[i].set_child(Some(*panel));
            }
            tabs.set_visible(small);
            wide.set_visible(!small);
            narrow.set_visible(small);
        }
        let front = pages.visible_child_name();
        let front = front.as_deref();
        dock.set_visible(!matches!(front, Some("model" | "physics")));
        if front != Some("model") {
            models.set_active(false);
        }
        self.move_column(front);
    }

    /// The column goes to the page in front, with the joint values beside the
    /// model and the graphs.
    fn move_column(&self, front: Option<&str>) {
        let split = |page: &gtk::Box| {
            page.first_child()
                .and_downcast::<adw::OverlaySplitView>()
                .expect("a page with the column")
        };
        let [sim, model, physics] = [
            self.sidebar.clone(),
            split(&self.model.page),
            split(&self.physics.page),
        ];
        let to = match front {
            Some("model") => &model,
            Some("physics") => &physics,
            _ => &sim,
        };
        if to.sidebar().is_none() {
            for from in [&sim, &model, &physics] {
                from.set_sidebar(gtk::Widget::NONE);
            }
            to.set_sidebar(Some(&self.column));
        }
        self.joints.0.set_visible(to != &sim);
    }

    /// Which controls work with this board; the MCU's trace follows what shows it.
    fn enable(&self, s: &mut State) {
        let bench = &self.focus.bench;
        let recent = &self.focus.recent;
        let Analyzer { trace, .. } = &self.analyzer;
        let Shell { speed, step, .. } = &self.shell;
        let key_buttons = &self.card.key_buttons;
        let is_bench = s.host.settings.bench();
        bench.set_visible(is_bench);
        // Record the MCU's transfers only while something shows them: the
        // dock's analyzer and bytes pages, or the MCU Focus counts.
        let shown = trace.is_mapped() || recent.is_mapped();
        if let Some(e) = &mut s.run {
            e.set_tracing(shown);
        }
        self.show_parts(s.run.as_ref().map(|run| run.parts).unwrap_or_default());
        self.follow_a_run(s);
        // The bench shows the field too, with nothing behind it.
        let typing = s.run.as_ref().is_none_or(|run| run.shows_input());
        self.consoles.typing.set_visible(typing);
        let removable = s.run.as_ref().map(|run| run.removable());
        self.parts_menu.show(removable.unwrap_or_default());
        let run = s.run.as_ref();
        let controls = run.map(|r| r.controls).unwrap_or_default();
        speed.set_sensitive(controls.pace);
        let fixed = fixed_speed(controls);
        let chosen = fixed
            .as_ref()
            .map_or_else(|| s.host.speed(), |fixed| fixed.0);
        speed.set_selected(chosen as u32);
        // Before the first run there is nothing to explain.
        let why = fixed.filter(|_| run.is_some()).map(|(_, why)| why);
        tip(speed, why.as_deref());
        step.set_sensitive(controls.step && run.is_some_and(|r| r.running()));
        let can_stop = s.host.can_stop(run);
        self.shell.stop.set_sensitive(can_stop);
        self.stop_action.set_enabled(can_stop);
        let mut help = s::cmd_tip(&s::cmd_step(), &Command::Step.label());
        if run.is_some() && !controls.step {
            help = format!("{help}\n{}", s::run_no_step());
        }
        tip(step, Some(&help));
        // The bench has no keys to press; it has the drive setpoints.
        self.card.keys.set_visible(!is_bench);
        let act = s.run.as_ref().is_some_and(|run| run.keys_act());
        for b in key_buttons {
            b.set_sensitive(act);
        }
        self.card.commands.set_sensitive(act);
        if let Some(run) = &s.run {
            self.card.keys_title.set_label(&run.keys_title());
        }
    }

    /// While a run goes on the 3D Model follows it: its robot is named and no
    /// other can be picked.
    fn follow_a_run(&self, s: &mut State) {
        let ModelPage { models, name, .. } = &self.model;
        let going = s.run.as_ref().filter(|run| run.running());
        name.set_visible(going.is_some());
        models.button.set_visible(going.is_none());
        let Some(run) = going else { return };
        name.set_label(&robot_model::name_of(run.config.robot_value()));
        models.button.set_active(false);
        models
            .button
            .set_label(&format!("{}  ▾", s::model_follow()));
        s.camera.model = 0;
    }

    /// Show only what the run has; before the first one, everything.
    fn show_parts(&self, parts: Parts) {
        let Dock {
            narrow,
            bins,
            slots,
            ..
        } = &self.dock;
        let pages = &self.shell.pages;
        let motor = parts.motor_controller;
        pages.page(&self.focus.page).set_visible(motor);
        if !motor && pages.visible_child_name().as_deref() == Some("focus") {
            pages.set_visible_child_name("sim");
        }
        let analyzer = parts.logic_analyzer;
        for (i, shown) in [(1, parts.mcu_console), (2, analyzer)] {
            narrow.page(&slots[i]).set_visible(shown);
            bins[i].set_visible(shown);
        }
        self.consoles.mcu_panel.set_visible(parts.mcu_console);
        self.consoles.port.set_visible(motor);
        self.analyzer.logic.set_visible(analyzer);
        self.analyzer.mcu.set_visible(motor);
        for widget in &self.maps {
            widget.set_visible(parts.robot_map);
        }
        for (button, shown) in self.card.key_buttons.iter().zip(parts.keys) {
            button.set_visible(shown);
        }
        let list = &self.card.command_list;
        if list.n_items() as usize != parts.commands.len() {
            list.remove_all();
            for command in parts.commands {
                let action = format!("commands.send::{}", command.id);
                list.append(Some(&command_title(command)), Some(&action));
            }
            self.card.commands.set_visible(!parts.commands.is_empty());
        }
    }

    /// The texts, a few times a second.
    fn refresh(&self, s: &State) {
        let Shell {
            notice,
            play,
            status,
            clock,
            sync,
            ..
        } = &self.shell;
        let RobotCard { twin, title, .. } = &self.card;
        let values = &self.telemetry.values;
        let ModelPage {
            rollers,
            plate,
            status: model_status,
            percent: model_percent,
            caption,
            ..
        } = &self.model;
        let Consoles {
            linux,
            mcu,
            typing,
            log_file,
            ..
        } = &self.consoles;
        let Analyzer {
            bytes,
            columns,
            shown,
            cursor,
            ..
        } = &self.analyzer;
        notice.set_label(&s.warning());
        notice.set_visible(!s.warning().is_empty());
        if let Some(e) = &s.run {
            play.set_icon_name(if e.running() && !e.paused {
                "media-playback-pause-symbolic"
            } else {
                "media-playback-start-symbolic"
            });
            status.set_label(&e.status_line());
            clock.set_label(&e.clock_line());
            let line = e.sync_line();
            sync.set_visible(!line.is_empty());
            sync.set_label(&line);
            self.pane.refresh(s);
            let titles = sweepersim_gui_shared::readouts::tile_titles(
                e.board.get("imu"),
                e.geometry.lidar.is_some(),
            );
            for (label, title) in self.telemetry.titles.iter().zip(titles) {
                if label.label() != title {
                    label.set_label(&title);
                }
            }
            self.consoles.port.set_label(&e.console_port());
            self.analyzer.name_channels(e.channel_names());
            let tiles = e.tiles();
            self.telemetry.show(tiles.len());
            let helps = &self.telemetry.helps;
            for (((value, detail), help), tile) in values.iter().zip(helps).zip(tiles) {
                value.set_label(tile.shown());
                if tile.value.is_some() {
                    value.remove_css_class("secondary");
                } else {
                    value.add_css_class("secondary");
                }
                detail.set_label(&tile.note);
                help.replace(tile.hover_text());
            }
            twin.set_content_height(
                sweepersim_gui_shared::drawing::twin_height(&e.geometry) as i32
            );
            twin.update_property(&[gtk::accessible::Property::Label(&e.sensor_summary())]);
            if self.joints.0.is_visible() {
                self.joints.1.set_label(&e.report(0, s.physics_tick));
            }
            title.set_label(&e.column_title());
            self.focus.show(e, s.bus);
            let preview = robot_model::Preview::active(s.camera, e);
            rollers.set_visible(preview);
            plate.set_sensitive(s.plate);
            model_percent.set_label(&s.camera.percent());
            let drawn = robot_model::drawn(s.camera, Some(e));
            // Only while it shows: nothing else holds this model, so asking
            // for it from another screen would read it again every time.
            let readable = model_status
                .is_mapped()
                .then(|| robot_model::shared(drawn, None));
            if let Some(Ok(model)) = readable.flatten() {
                let said = model.readout(robot_model::run_of_drawn(s.camera, Some(e)));
                model_status.set_label(&said.status);
                let mut words = said.figures;
                words.extend(said.note);
                words.push(s::view_hint());
                caption.set_label(&words.join("   ·   "));
            }
            for (pane, linux) in [(linux, true), (mcu, false)] {
                pane.title.set_label(&e.console_title(linux));
                pane.lines.set_label(&e.console_count(linux));
                if pane.log.view.is_mapped() {
                    pane.log.show(&e.console(linux));
                }
                pane.follow.set_visible(!pane.log.follows());
            }
            log_file.set_visible(e.log_file().is_some());
            typing.set_sensitive(e.takes_input());
            cursor.set_label(&e.cursor_time(s.analyzer_cursor));
            if bytes.is_mapped() {
                // The newest come first.
                let table = e.bytes(s.analyzer_cursor, s.lane, s.mcu, s.linux);
                columns.set_label(&table.header);
                shown.set_label(&format!("{} / {}", table.shown, table.total));
                update_text(bytes, &table.rows);
            }
            if let Some((_, page, seek, text)) = &s.inspector {
                // Only the joints have a history.
                seek.set_sensitive(page.selected() == choices::inspector_page("chassis"));
                text.set_label(&e.report(page.selected(), e.history_tick(seek.value())));
            }
        }
    }
}

struct Shell {
    pages: adw::ViewStack,
    header: adw::HeaderBar,
    switcher: adw::ViewSwitcher,
    mobile: adw::ViewSwitcherBar,
    play: gtk::Button,
    step: gtk::Button,
    stop: gtk::Button,
    speed: gtk::DropDown,
    notice: gtk::Label,
    body: gtk::Paned,
    status: gtk::Label,
    sync: gtk::Label,
    clock: gtk::Label,
}

/// The header, the page stack and the status bar.
fn shell(state: &Shared, win: &adw::ApplicationWindow) -> Shell {
    let pages = adw::ViewStack::builder()
        .vexpand(true)
        .hexpand(true)
        .hhomogeneous(false)
        .vhomogeneous(false)
        .build();
    let header = adw::HeaderBar::new();
    let switcher = adw::ViewSwitcher::builder()
        .stack(&pages)
        .policy(adw::ViewSwitcherPolicy::Wide)
        .build();
    let mobile = adw::ViewSwitcherBar::builder().stack(&pages).build();
    header.set_title_widget(Some(&switcher));
    let play = action(state, "▶", State::play);
    let step = action(state, &s::cmd_step(), State::advance);
    let stop = action(state, &s::cmd_stop(), State::stop);
    stop.set_icon_name("media-playback-stop-symbolic");
    let reset = action(state, "↻", |s| s.again());
    play.set_icon_name("media-playback-start-symbolic");
    step.set_icon_name("media-skip-forward-symbolic");
    reset.set_icon_name("view-refresh-symbolic");
    for (b, title) in [
        (&play, s::cmd_run_pause_tip(&Command::RunPause.label())),
        (&step, s::cmd_tip(&s::cmd_step(), &Command::Step.label())),
        (&stop, s::cmd_tip(&s::cmd_stop(), &Command::Stop.label())),
        (&reset, s::cmd_tip(&s::cmd_reset(), &Command::Reset.label())),
    ] {
        b.set_tooltip_text(Some(&title));
        header.pack_start(b);
    }
    let speed = combo(
        state,
        &strs(&choices::speed_labels()),
        choices::real_time() as u32,
        |s, i| {
            s.host.set_speed(i as usize, s.run.as_mut());
        },
    );
    header.pack_start(&speed);
    let root = adw::ToolbarView::new();
    root.add_top_bar(&header);
    root.add_bottom_bar(&mobile);
    let notice = label("", "error");
    notice.set_wrap(true);
    notice.set_margin_start(10);
    notice.set_margin_end(10);
    notice.set_visible(false);
    root.add_top_bar(&notice);
    let body = gtk::Paned::builder()
        .orientation(V)
        .wide_handle(true)
        .vexpand(true)
        .start_child(&pages)
        .position(516)
        .resize_end_child(false)
        .build();
    root.set_content(Some(&body));
    let status = label("", "caption");
    status.set_hexpand(true);
    status.set_ellipsize(gtk::pango::EllipsizeMode::End);
    let sync = label("", "caption-heading");
    sync.set_visible(false);
    let foot = bx(H, 10);
    pad(&foot, 8);
    foot.append(&status);
    let clock = label("", "caption");
    foot.append(&clock);
    sync.add_css_class("tile");
    root.add_bottom_bar(&foot);
    win.set_content(Some(&root));
    Shell {
        pages,
        header,
        switcher,
        mobile,
        play,
        step,
        stop,
        speed,
        notice,
        body,
        status,
        sync,
        clock,
    }
}

pub(crate) fn page(pages: &adw::ViewStack, id: &str, title: &str) -> gtk::Box {
    let b = bx(V, 6);
    pad(&b, 10);
    pages.add_titled_with_icon(
        &b,
        Some(id),
        title,
        match id {
            "sim" => "view-grid-symbolic",
            "focus" => "applications-engineering-symbolic",
            "model" => "applications-graphics-symbolic",
            _ => "applications-science-symbolic",
        },
    );
    b
}
