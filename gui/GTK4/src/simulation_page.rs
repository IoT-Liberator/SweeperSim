// SPDX-License-Identifier: Apache-2.0
//! The Simulation page: the scene, the robot's card and the telemetry.

use crate::draw;
use crate::inspector::inspector_tab;
use crate::renderer::gl_area;
use crate::standing::Standing;
use crate::widgets::{
    action, area, button, bx, check_button, combo, flex, gestures, label, pad, toggle,
};
use crate::window::page;
use crate::Shared;
use adw::prelude::*;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use gtk::{gio, glib};
use sweepersim_gui_shared::choices;
use sweepersim_gui_shared::refresh::{Shown, NUMBERS};
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::shortcuts;
use sweepersim_gui_shared::strings as s;

pub(crate) struct ScenePane {
    pub(crate) page: gtk::Box,
    pub(crate) mesh_area: gtk::GLArea,
    /// The 2D scene drawn over the mesh.
    pub(crate) canvas: gtk::DrawingArea,
    pub(crate) card: gtk::Box,
    pub(crate) extra: gtk::Box,
    pub(crate) percent: gtk::Label,
    pub(crate) standing: Standing,
}

/// The Simulation page's scene and the controls over it.
pub(crate) fn scene_view(state: &Shared, pages: &adw::ViewStack, iso: bool) -> ScenePane {
    let page = page(pages, "sim", &s::screen_simulation());
    let canvas = area(state, &s::scene_hint(), |s, e, c, w, h| {
        // With a mesh under it, the canvas leaves out what the mesh's renderer draws.
        let mut view = s.view;
        view.map = e.parts.map_mode(view.map);
        view.solid = s.mesh_frames > 0 && !s.mesh.is_empty() && matches!(view.map, 0 | 2);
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
    choices.append(&check_button(
        state,
        &s::layer_trail_long(),
        true,
        |s, v| s.view.trail = v,
    ));
    choices.append(&check_button(state, &s::layer_lidar(), true, |s, v| {
        s.view.rays = v
    }));
    choices.append(&check_button(state, &s::layer_contacts(), true, |s, v| {
        s.view.contacts = v
    }));
    choices.append(&check_button(state, &s::layer_zones(), true, |s, v| {
        s.view.segments = v
    }));
    choices.append(&check_button(state, &s::layer_brush(), false, |s, v| {
        s.view.coverage = v
    }));
    let cloud = check_button(state, &s::layer_cloud(), false, |s, v| s.view.cloud = v);
    cloud.set_tooltip_text(Some(&s::layer_cloud_help()));
    choices.append(&cloud);
    popover.set_child(Some(&choices));
    layers.set_popover(Some(&popover));
    scene_tools.append(&layers);
    let angles = bx(H, 0);
    angles.add_css_class("card");
    angles.add_css_class("over-scene");
    let iso_btn = toggle(state, &s::view_iso(), iso, |s, v| s.view.iso = v);
    let top = gtk::ToggleButton::with_label(&s::view_top());
    top.set_group(Some(&iso_btn));
    top.set_active(!iso);
    for btn in [&iso_btn, &top] {
        btn.add_css_class("flat");
        btn.add_css_class("caption-heading");
        angles.append(btn)
    }
    scene_tools.append(&angles);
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
    for (b, t) in [
        (&minus, &s::view_zoom_out()),
        (&plus, &s::view_zoom_in()),
        (&fit, &s::view_fit()),
    ] {
        b.set_tooltip_text(Some(t))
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
    secondary.append(&action(state, "↶", |s| {
        s.view.angle += std::f64::consts::FRAC_PI_2
    }));
    secondary.append(&action(state, "↷", |s| {
        s.view.angle -= std::f64::consts::FRAC_PI_2
    }));
    extra.append(&secondary);
    scene_tools.append(&options);
    overlay.add_overlay(&scene_tools);
    scene.append(&overlay);
    ScenePane {
        page,
        mesh_area,
        canvas,
        card: scene,
        extra,
        percent,
        standing,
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
    keys.append(&keys_title);
    let mut key_buttons = vec![];
    for (ch, txt, key) in [
        (
            'A',
            format!("A   {}", s::keys_start()),
            shortcuts::PANEL_KEY_A,
        ),
        (
            'B',
            format!("B   {}", s::keys_dock()),
            shortcuts::PANEL_KEY_B,
        ),
        (
            'C',
            format!("C   {}", s::keys_spot()),
            shortcuts::PANEL_KEY_C,
        ),
    ] {
        let b = action(state, &txt, move |s| s.key(ch));
        b.set_tooltip_text(Some(&format!("{txt} · {}", shortcuts::label(key))));
        b.remove_css_class("flat");
        b.add_css_class("caption-heading");
        b.set_hexpand(true);
        keys.append(&b);
        key_buttons.push(b);
    }
    let key_row = bx(V, 0);
    key_row.append(&gtk::Separator::new(H));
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

/// The long form of the label under the pointer.
fn hover(state: &Shared, twin: &gtk::DrawingArea) {
    let state = state.clone();
    twin.set_has_tooltip(true);
    twin.connect_query_tooltip(move |area, x, y, keyboard, tooltip| {
        let ui = state.borrow();
        let (w, h) = (area.width().into(), area.height().into());
        let told = ui.run.as_ref().filter(|_| !keyboard).and_then(|run| {
            sweepersim_gui_shared::drawing::twin_hover(run, w, h, x.into(), y.into())
        });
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
    pub(crate) titles: Vec<gtk::Label>,
    pub(crate) values: Vec<(gtk::Label, gtk::Label)>,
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
    let inspector = inspector_tab(state, win, choices::inspector_page("motors"));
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
    for (i, key) in sweepersim_gui_shared::readouts::tile_titles(true)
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
        values.push((value, detail));
    }
    telemetry.append(&grid);
    details.append(&telemetry);
    TelemetryCard { titles, values }
}

/// The map choice and the scope windows, in the scene's options; returns what
/// of them shows the robot's own map.
pub(crate) fn scope_controls(
    state: &Shared,
    win: &adw::ApplicationWindow,
    extra: &gtk::Box,
) -> [gtk::Widget; 2] {
    let maps = choices::map_mode_labels();
    let maps: Vec<&str> = maps.iter().map(String::as_str).collect();
    let mode = combo(state, &maps, 0, |s, i| s.view.map = i);
    extra.append(&mode);
    let scopes = bx(H, 6);
    let [map, _] = [(&s::map_window(), false), (&s::map_scope(), true)].map(|(name, laser)| {
        let b = scope_button(state, win, name, laser);
        b.set_hexpand(true);
        scopes.append(&b);
        b
    });
    extra.append(&scopes);
    [mode.upcast(), map.upcast()]
}

pub fn scope_button(
    st: &Shared,
    win: &adw::ApplicationWindow,
    name: &str,
    laser: bool,
) -> gtk::Button {
    let name = name.to_owned();
    let win = win.downgrade();
    let state = st.clone();
    let window = glib::WeakRef::<adw::Window>::new();
    button(&name.clone(), move || {
        if let Some(w) = window.upgrade() {
            w.present();
            return;
        }
        let Some(parent) = win.upgrade() else { return };
        let w = adw::Window::builder()
            .transient_for(&parent)
            .destroy_with_parent(true)
            .title(&name)
            .default_width(760)
            .default_height(610)
            .build();
        window.set(Some(&w));
        let content = bx(V, 3);
        let bar = adw::HeaderBar::new();
        let labels: Vec<String> = if laser {
            let ranges = choices::scope_ranges().iter();
            ranges.map(|m| format!("{m} m")).collect()
        } else {
            choices::map_mode_labels().split_off(1)
        };
        let modes: Vec<&str> = labels.iter().map(String::as_str).collect();
        let mode = gtk::DropDown::from_strings(&modes);
        if laser {
            mode.set_selected(choices::scope_range_index() as u32);
        }
        bar.set_title_widget(Some(&mode));
        content.append(&bar);
        let area = gtk::DrawingArea::builder()
            .hexpand(true)
            .vexpand(true)
            .build();
        let st = state.clone();
        let view = mode.clone();
        area.set_draw_func(move |_, c, width, height| {
            let st = st.borrow();
            let Some(e) = st.run.as_ref() else { return };
            let (w, h) = (width as f64, height as f64);
            if laser {
                let range = choices::scope_ranges()[view.selected() as usize];
                draw::laser(c, e, w, h, range);
            } else {
                draw::scene(
                    c,
                    e,
                    SceneView {
                        map: view.selected() + 1,
                        rays: false,
                        map_summary: false,
                        ..SceneView::default()
                    },
                    w,
                    h,
                    false,
                );
            }
        });
        content.append(&area);
        let label = label("", "caption");
        pad(&label, 8);
        content.append(&label);
        w.set_content(Some(&content));
        let a = area.downgrade();
        let st = state.clone();
        let mut drawn = None;
        glib::timeout_add_local(NUMBERS, move || {
            let Some(area) = a.upgrade() else {
                return glib::ControlFlow::Break;
            };
            if area.is_mapped() {
                let mut ui = st.borrow_mut();
                let version = ui.version;
                if let Some(e) = &mut ui.run {
                    if !laser && mode.selected() == 2 {
                        e.request_reference();
                    }
                    let shown = Some((version, mode.selected(), Shown::of(e)));
                    if drawn != shown {
                        drawn = shown;
                        label.set_label(&e.scope_summary(laser));
                        area.queue_draw();
                    }
                }
            }
            glib::ControlFlow::Continue
        });
        w.present();
    })
}
