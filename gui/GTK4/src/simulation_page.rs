// SPDX-License-Identifier: Apache-2.0
//! The Simulation page: the scene, the robot's card and the telemetry.

use crate::draw;
use crate::inspector::inspector_button;
use crate::renderer::gl_area;
use crate::standing::Standing;
use crate::widgets::{action, area, bx, check_button, flex, gestures, label, pad, tip, toggle};
use crate::window::page;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use gtk::{gio, glib};
use std::cell::RefCell;
use std::rc::Rc;
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::drawing::{self, Ink};
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::scene_view::MAP_BESIDE_SCENE;
use sweepersim_gui_shared::shortcuts::Command;
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::Session;

pub(crate) struct ScenePane {
    pub(crate) page: gtk::Box,
    pub(crate) mesh_area: gtk::GLArea,
    /// The 2D scene drawn over the mesh.
    pub(crate) canvas: gtk::DrawingArea,
    pub(crate) card: gtk::Box,
    pub(crate) extra: gtk::Box,
    pub(crate) standing: Standing,
    percent: gtk::Label,
    layers: Vec<(Layer, gtk::CheckButton)>,
    /// The quarter turns, which the isometric view alone has.
    turns: gtk::Box,
    legend: Legend,
    map_card: MapCard,
    /// What to press before the first run.
    hint: gtk::Label,
}

impl ScenePane {
    /// Say what to press, or nothing.
    pub(crate) fn tell(&self, hint: Option<String>) {
        self.hint.set_visible(hint.is_some());
        if let Some(hint) = hint.filter(|hint| self.hint.label() != *hint) {
            self.hint.set_label(&hint);
        }
    }

    /// What of the controls over the scene follows the run and the view.
    pub(crate) fn refresh(&self, state: &State) {
        let Some(run) = &state.run else { return };
        let view = state.view;
        self.percent.set_label(&format!("{:.0}%", view.zoom * 100.));
        for (layer, check) in &self.layers {
            let offer = layer.offer(run);
            check.set_visible(offer.shown);
            check.set_sensitive(offer.enabled);
            tip(check, offer.help.as_deref());
        }
        self.turns.set_visible(view.iso);
        let contrast = adw::StyleManager::default().is_high_contrast();
        self.legend.show(view, self.dark(), contrast);
        self.map_card.show(run, view);
    }

    fn dark(&self) -> bool {
        adw::StyleManager::default().is_dark()
    }
}

/// What the colours of the brushes' floor mean, while a brush layer is on.
struct Legend {
    card: gtk::Box,
    main: gtk::Label,
    side: gtk::Label,
}

impl Legend {
    fn new() -> Self {
        let card = bx(V, 3);
        card.add_css_class("card");
        card.add_css_class("over-scene");
        card.set_halign(gtk::Align::Start);
        card.set_valign(gtk::Align::Start);
        card.set_margin_start(13);
        card.set_margin_top(13);
        card.set_tooltip_text(Some(&s::brush_estimated()));
        let title = label(&s::brush_estimates(), "caption-heading");
        let [main, side] = [(), ()].map(|()| label("", "caption"));
        for line in [&title, &main, &side] {
            line.set_margin_start(8);
            line.set_margin_end(8);
            card.append(line);
        }
        title.set_margin_top(5);
        side.set_margin_bottom(5);
        main.set_margin_bottom(1);
        Self { card, main, side }
    }

    fn show(&self, view: SceneView, dark: bool, contrast: bool) {
        self.card.set_visible(view.main_brush || view.side_brush);
        let entry = |mark: &str, ink: Ink, words: String| {
            let [r, g, b] = ink.shown(dark, contrast);
            let words = glib::markup_escape_text(&words);
            format!("<span foreground=\"#{r:02x}{g:02x}{b:02x}\">{mark}</span>  {words}")
        };
        self.main
            .set_markup(&entry("■", Ink::BrushBand, s::layer_main_brush()));
        self.side
            .set_markup(&entry("∿", Ink::BrushArc, s::brush_arcs()));
        self.main.set_visible(view.main_brush);
        self.side.set_visible(view.side_brush);
    }
}

/// The buttons over the title of the drawn card of the robot's map.
struct MapCard {
    overlay: gtk::Overlay,
    buttons: gtk::Box,
    compare: gtk::Button,
    collapse: gtk::Button,
    /// The card's place when the buttons were last put there.
    at: std::cell::Cell<Option<(f64, f64, f64, f64)>>,
}

impl MapCard {
    fn new(state: &Shared, win: &adw::ApplicationWindow, overlay: &gtk::Overlay) -> Self {
        let compare = gtk::Button::from_icon_name("view-dual-symbolic");
        compare.set_tooltip_text(Some(&s::map_compare()));
        let shared = state.clone();
        let parent = win.downgrade();
        compare.connect_clicked(move |_| {
            if let Some(win) = parent.upgrade() {
                crate::compare_window::present(&shared, &win);
            }
        });
        let collapse = action(state, "", |s| s.view.map_collapsed = !s.view.map_collapsed);
        let buttons = bx(H, 2);
        for button in [&compare, &collapse] {
            button.add_css_class("flat");
            button.set_size_request(26, 26);
            buttons.append(button);
        }
        buttons.set_halign(gtk::Align::Start);
        buttons.set_valign(gtk::Align::Start);
        buttons.set_visible(false);
        overlay.add_overlay(&buttons);
        let shared = state.clone();
        let own = buttons.clone();
        overlay.connect_get_child_position(move |overlay, child| {
            if child != own.upcast_ref::<gtk::Widget>() {
                return None;
            }
            let state = shared.try_borrow().ok()?;
            let run = state.run.as_ref()?;
            let (w, h) = (overlay.width().into(), overlay.height().into());
            let (left, top, width, _) = drawing::inset(run, state.view, w, h)?;
            let (_, wide, _, _) = own.measure(H, -1);
            let (_, high, _, _) = own.measure(V, -1);
            Some(gtk::gdk::Rectangle::new(
                (left + width) as i32 - wide - 4,
                top as i32 + 3,
                wide,
                high,
            ))
        });
        Self {
            overlay: overlay.clone(),
            buttons,
            compare,
            collapse,
            at: Default::default(),
        }
    }

    fn show(&self, run: &Session, view: SceneView) {
        let (w, h) = (self.overlay.width().into(), self.overlay.height().into());
        let card = drawing::inset(run, view, w, h)
            .filter(|_| run.parts.map_mode(view.map) == MAP_BESIDE_SCENE);
        self.buttons.set_visible(card.is_some());
        if self.at.replace(card) != card {
            self.overlay.queue_allocate();
        }
        self.compare.set_sensitive(!run.config.bench());
        let (icon, words) = if view.map_collapsed {
            ("pan-up-symbolic", s::map_show())
        } else {
            ("pan-down-symbolic", s::map_hide())
        };
        self.collapse.set_icon_name(icon);
        tip(&self.collapse, Some(&words));
    }
}

/// The Simulation page's scene and the controls over it.
pub(crate) fn scene_view(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
) -> ScenePane {
    let page = page(pages, "sim", &s::screen_simulation());
    let canvas = area(state, &s::scene_hint(), |s, e, c, w, h| {
        // With a mesh under it, the canvas leaves out what the mesh's renderer draws.
        let mut view = s.view;
        view.map = e.parts.map_mode(view.map);
        view.solid = s.mesh_frames > 0 && !s.mesh.is_empty() && view.takes_mesh();
        draw::scene(c, e, view, w, h, view.solid)
    });
    gestures(state, &canvas, false);
    let mesh_area = gl_area(state, true);
    mesh_area.set_can_target(false);
    let overlay = gtk::Overlay::builder()
        .child(&mesh_area)
        .vexpand(true)
        .hexpand(true)
        .build();
    overlay.add_overlay(&canvas);
    overlay.set_measure_overlay(&canvas, true);
    let standing = Standing::new();
    overlay.add_overlay(&standing.card);
    let scene = bx(V, 0);
    scene.add_css_class("card");
    scene.set_overflow(gtk::Overflow::Hidden);
    let scene_tools = bx(H, 6);
    scene_tools.set_valign(gtk::Align::Start);
    scene_tools.set_halign(gtk::Align::End);
    scene_tools.set_margin_top(13);
    scene_tools.set_margin_end(13);
    let layers = gtk::MenuButton::builder()
        .label(&s::layer_group())
        .tooltip_text(&s::layer_choose())
        .css_classes(["over-scene"])
        .build();
    let popover = gtk::Popover::new();
    let choices = bx(V, 4);
    let opening = SceneView::opening();
    let mut checks = Vec::new();
    for (i, group) in Layer::groups().iter().enumerate() {
        if i > 0 {
            choices.append(&gtk::Separator::new(H));
        }
        for &layer in group {
            let on = layer.on(&opening);
            let check = check_button(state, &layer.label(), on, move |s, v| {
                layer.set(&mut s.view, v)
            });
            choices.append(&check);
            checks.push((layer, check));
        }
    }
    popover.set_child(Some(&choices));
    layers.set_popover(Some(&popover));
    scene_tools.append(&layers);
    let angles = bx(H, 0);
    angles.add_css_class("card");
    angles.add_css_class("over-scene");
    // Either view starts unmoved.
    let iso_btn = toggle(state, &s::view_iso(), opening.iso, |s, v| {
        s.view.iso = v;
        s.view.pan = (0., 0.);
    });
    let top = gtk::ToggleButton::with_label(&s::view_top());
    top.set_group(Some(&iso_btn));
    top.set_active(!opening.iso);
    for btn in [&iso_btn, &top] {
        btn.add_css_class("flat");
        btn.add_css_class("caption-heading");
        angles.append(btn)
    }
    scene_tools.append(&angles);
    let turns = bx(H, 0);
    turns.add_css_class("card");
    turns.add_css_class("over-scene");
    for (icon, words, quarter) in [
        ("object-rotate-left-symbolic", s::view_rotate_left(), 1.),
        ("object-rotate-right-symbolic", s::view_rotate_right(), -1.),
    ] {
        let turn = action(state, "", move |s| {
            s.view.angle += quarter * std::f64::consts::FRAC_PI_2;
            s.view.pan = (0., 0.);
        });
        turn.set_icon_name(icon);
        turn.set_tooltip_text(Some(&words));
        turns.append(&turn);
    }
    scene_tools.append(&turns);
    let zoom = bx(H, 0);
    zoom.add_css_class("card");
    zoom.add_css_class("over-scene");
    let percent = label("100%", "caption");
    percent.add_css_class("numeric");
    let minus = action(state, "−", |s| {
        s.view.zoom = choices::zoom(s.view.zoom * 0.8)
    });
    let plus = action(state, "+", |s| {
        s.view.zoom = choices::zoom(s.view.zoom * 1.25)
    });
    let fit = action(state, &s::view_fit_short(), |s| s.view.reset());
    fit.set_icon_name("zoom-fit-best-symbolic");
    for (b, name, command) in [
        (&minus, s::view_zoom_out(), Command::ZoomOut),
        (&plus, s::view_zoom_in(), Command::ZoomIn),
        (&fit, s::view_fit(), Command::ZoomFit),
    ] {
        b.set_tooltip_text(Some(&s::cmd_tip(&name, &command.label())))
    }
    zoom.append(&minus);
    zoom.append(&percent);
    zoom.append(&plus);
    zoom.append(&fit);
    scene_tools.append(&zoom);
    let options = gtk::MenuButton::builder()
        .icon_name("view-more-symbolic")
        .tooltip_text(&s::view_options())
        .css_classes(["over-scene"])
        .build();
    let pop = gtk::Popover::new();
    let extra = bx(V, 5);
    pop.set_child(Some(&extra));
    options.set_popover(Some(&pop));
    let secondary = bx(H, 4);
    secondary.append(&check_button(state, &s::view_follow(), false, |s, v| {
        s.view.follow = v
    }));
    extra.append(&secondary);
    scene_tools.append(&options);
    let legend = Legend::new();
    overlay.add_overlay(&legend.card);
    let map_card = MapCard::new(state, win, &overlay);
    overlay.add_overlay(&scene_tools);
    under_the_tools(&overlay, &legend.card, &scene_tools);
    // At the right, clear of the card of the robot's map at the left.
    let hint = label("", "title-4");
    hint.add_css_class("card");
    hint.add_css_class("over-scene");
    hint.add_css_class("inset");
    hint.set_halign(gtk::Align::End);
    hint.set_valign(gtk::Align::End);
    hint.set_margin_end(13);
    hint.set_margin_bottom(13);
    hint.set_wrap(true);
    hint.set_max_width_chars(22);
    hint.set_can_target(false);
    hint.set_visible(false);
    overlay.add_overlay(&hint);
    scene.append(&overlay);
    ScenePane {
        page,
        mesh_area,
        canvas,
        card: scene,
        extra,
        percent,
        standing,
        layers: checks,
        turns,
        legend,
        map_card,
        hint,
    }
}

pub(crate) struct RobotCard {
    pub(crate) details: gtk::Box,
    pub(crate) twin: gtk::DrawingArea,
    pub(crate) title: gtk::Label,
    pub(crate) key_buttons: Vec<gtk::Button>,
    /// The keys' heading, and all of them with the line above.
    pub(crate) keys_title: gtk::Label,
    pub(crate) keys: gtk::Box,
    /// The drop-down of the phone app's commands and what it lists.
    pub(crate) commands: gtk::Box,
    pub(crate) command_list: gio::Menu,
}

/// The sidebar's column, with the robot and its physical keys.
pub(crate) fn robot_card(state: &Shared, areas: &mut Vec<gtk::DrawingArea>) -> RobotCard {
    let details = bx(V, 10);
    details.set_margin_start(10);
    details.set_margin_end(3);
    details.set_margin_bottom(4);
    let robot = bx(V, 2);
    robot.add_css_class("card");
    let row = bx(H, 5);
    pad(&row, 8);
    let title = label(&s::robot_title(), "heading");
    title.set_hexpand(true);
    row.append(&title);
    row.append(&label(&s::robot_sensors_from(), "caption"));
    robot.append(&row);
    robot.append(&gtk::Separator::new(H));
    let twin = area(state, &s::robot_sensor_area(), |_, e, c, w, h| {
        draw::twin(c, e, w, h)
    });
    areas.push(twin.clone());
    twin.set_content_height(217);
    hover(state, &twin);
    robot.append(&twin);
    let keys = bx(H, 3);
    pad(&keys, 4);
    let keys_title = label(&s::keys_title(), "caption");
    // Above the buttons: beside them it would make the column wider.
    keys_title.set_margin_start(6);
    keys_title.set_margin_top(4);
    let mut key_buttons = vec![];
    for key in PanelKey::ALL {
        let txt = format!("{}   {}", key.letter(), key.label());
        let b = action(state, &txt, move |s| s.key(key));
        b.set_tooltip_text(Some(&format!("{txt} · {}", key.command().label())));
        b.remove_css_class("flat");
        b.add_css_class("caption-heading");
        b.set_hexpand(true);
        keys.append(&b);
        key_buttons.push(b);
    }
    let key_row = bx(V, 0);
    key_row.append(&gtk::Separator::new(H));
    key_row.append(&keys_title);
    key_row.append(&keys);
    robot.append(&key_row);
    details.append(&robot);
    let (commands, command_list) = command_menu(state);
    details.append(&commands);
    RobotCard {
        details,
        twin,
        title,
        key_buttons,
        keys_title,
        keys: key_row,
        commands,
        command_list,
    }
}

/// Where the legend and the tools are too wide to stand side by side, as with
/// large text, the legend goes under the tools.
fn under_the_tools(overlay: &gtk::Overlay, legend: &gtk::Box, tools: &gtk::Box) {
    let (legend, tools) = (legend.clone(), tools.clone());
    overlay.connect_get_child_position(move |overlay, child| {
        if child != legend.upcast_ref::<gtk::Widget>() {
            return None;
        }
        // Both measures hold the margins, 13 around each.
        let wide = legend.measure(H, -1).1;
        let high = legend.measure(V, -1).1;
        let beside = wide + tools.measure(H, -1).1 <= overlay.width();
        let top = if beside {
            0
        } else {
            tools.measure(V, -1).1 - 7
        };
        Some(gtk::gdk::Rectangle::new(0, top, wide, high))
    });
}

/// The long form of the label under the pointer.
fn hover(state: &Shared, twin: &gtk::DrawingArea) {
    let state = state.clone();
    let latest = RefCell::new(None);
    twin.set_has_tooltip(true);
    twin.connect_query_tooltip(move |area, x, y, keyboard, tooltip| {
        // GTK also asks from within a change to another widget's tooltip, while
        // the window holds the state; the latest answer stands until it asks again.
        if let Ok(ui) = state.try_borrow() {
            let (w, h) = (area.width().into(), area.height().into());
            let told = ui.run.as_ref().filter(|_| !keyboard).and_then(|run| {
                sweepersim_gui_shared::drawing::twin_hover(run, w, h, x.into(), y.into())
            });
            latest.replace(told);
        }
        let told = latest.borrow();
        tooltip.set_text(told.as_deref());
        told.is_some()
    });
}

/// A drop-down, so that no command is taken for a physical key; hidden while
/// it lists none.
fn command_menu(state: &Shared) -> (gtk::Box, gio::Menu) {
    let list = gio::Menu::new();
    let menu = gtk::MenuButton::builder()
        .label(s::commands_choose())
        .menu_model(&list)
        .halign(gtk::Align::Start)
        .build();
    let send = gio::SimpleAction::new("send", Some(glib::VariantTy::STRING));
    let state = state.clone();
    send.connect_activate(move |_, id| {
        let id = id.and_then(|id| id.str());
        if let (Some(run), Some(id)) = (&mut state.borrow_mut().run, id) {
            run.command(id);
        }
    });
    let actions = gio::SimpleActionGroup::new();
    actions.add_action(&send);
    menu.insert_action_group("commands", Some(&actions));
    let section = bx(V, 4);
    section.set_visible(false);
    let title = label(&s::commands_title(), "heading");
    title.set_halign(gtk::Align::Start);
    section.append(&title);
    section.append(&menu);
    (section, list)
}

/// `content` with the robot's column at its end. The column itself is one: the
/// page in front holds it, and the pages show and fold it as one.
pub(crate) fn beside(
    one: &adw::OverlaySplitView,
    content: &impl IsA<gtk::Widget>,
) -> adw::OverlaySplitView {
    let split = column_split(content);
    for property in ["show-sidebar", "collapsed"] {
        one.bind_property(property, &split, property)
            .bidirectional()
            .sync_create()
            .build();
    }
    split
}

pub(crate) fn column_split(content: &impl IsA<gtk::Widget>) -> adw::OverlaySplitView {
    adw::OverlaySplitView::builder()
        .content(content)
        .sidebar_position(gtk::PackType::End)
        .min_sidebar_width(430.)
        .max_sidebar_width(440.)
        .sidebar_width_fraction(0.32)
        .build()
}

/// The joint values, in the column beside the model and the graphs.
pub(crate) fn joints_card(details: &gtk::Box) -> (gtk::Box, gtk::Label) {
    let card = bx(V, 4);
    card.add_css_class("card");
    card.add_css_class("inset");
    let title = label(&s::inspector_page_chassis(), "heading");
    let values = label("", "monospace");
    values.set_selectable(true);
    values.set_wrap(true);
    values.set_wrap_mode(gtk::pango::WrapMode::WordChar);
    card.append(&title);
    card.append(&values);
    card.set_visible(false);
    details.append(&card);
    (card, values)
}

pub(crate) struct TelemetryCard {
    grid: gtk::Grid,
    cells: Vec<gtk::Box>,
    pub(crate) titles: Vec<gtk::Label>,
    pub(crate) values: Vec<(gtk::Label, gtk::Label)>,
    /// What each tile says in full, asked for when the pointer rests on it: a
    /// reading changes too often to be set as a tooltip.
    pub(crate) helps: Vec<Rc<RefCell<String>>>,
}

pub(crate) fn telemetry_card(
    state: &Shared,
    win: &adw::ApplicationWindow,
    details: &gtk::Box,
) -> TelemetryCard {
    let telemetry = bx(V, 1);
    telemetry.add_css_class("card");
    let bar = bx(H, 4);
    bar.set_margin_start(10);
    bar.append(&label(&s::telemetry_title(), "heading"));
    bar.append(&flex());
    let inspector = inspector_button(state, win, "motors");
    inspector.set_label(&format!("{}  ›", s::inspector_full()));
    inspector.add_css_class("caption-heading");
    inspector.add_css_class("accent");
    bar.append(&inspector);
    telemetry.append(&bar);
    let grid = gtk::Grid::builder()
        .column_homogeneous(true)
        .row_homogeneous(true)
        .column_spacing(5)
        .row_spacing(5)
        .build();
    pad(&grid, 6);
    let mut titles = Vec::new();
    let mut values = Vec::new();
    let mut cells = Vec::new();
    let mut helps = Vec::new();
    for (i, key) in sweepersim_gui_shared::readouts::tile_titles(None, true)
        .into_iter()
        .enumerate()
    {
        let cell = bx(V, 0);
        cell.add_css_class("tile");
        let value = label("—", "monospace");
        value.add_css_class("caption-heading");
        let detail = label("", "caption");
        detail.add_css_class("secondary");
        detail.add_css_class("numeric");
        for l in [&value, &detail] {
            l.set_wrap(true);
            l.set_wrap_mode(gtk::pango::WrapMode::WordChar);
        }
        let title = label(&key, "caption");
        cell.append(&title);
        titles.push(title);
        cell.append(&value);
        cell.append(&detail);
        // Two a row: a pair of signed values has one line.
        grid.attach(&cell, i as i32 % 2, i as i32 / 2, 1, 1);
        let help = Rc::new(RefCell::new(String::new()));
        for l in [&value, &detail] {
            let help = help.clone();
            l.set_has_tooltip(true);
            l.connect_query_tooltip(move |_, _, _, _, tooltip| {
                let help = help.borrow();
                tooltip.set_text(Some(&help));
                !help.is_empty()
            });
        }
        helps.push(help);
        values.push((value, detail));
        cells.push(cell);
    }
    telemetry.append(&grid);
    details.append(&telemetry);
    TelemetryCard {
        grid,
        cells,
        titles,
        values,
        helps,
    }
}

impl TelemetryCard {
    /// Show `count` tiles. One left alone in a row takes the whole of it.
    pub(crate) fn show(&self, count: usize) {
        let layout = self.grid.layout_manager();
        for (i, cell) in self.cells.iter().enumerate() {
            cell.set_visible(i < count);
            let Some(layout) = &layout else { continue };
            let alone = i + 1 == count && count % 2 == 1;
            let child = layout.layout_child(cell);
            if let Ok(child) = child.downcast::<gtk::GridLayoutChild>() {
                child.set_column_span(if alone { 2 } else { 1 });
            }
        }
    }
}
