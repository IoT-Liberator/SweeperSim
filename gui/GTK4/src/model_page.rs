// SPDX-License-Identifier: Apache-2.0
//! The 3D Model page: a robot's model, its camera and its brushes.

use crate::inspector::inspector_button;
use crate::renderer::gl_area;
use crate::simulation_page::beside;
use crate::widgets::{action, button, bx, check_button, flex, gestures, icon_action, label};
use crate::window::page;
use crate::{Shared, State};
use adw::prelude::*;
use gtk::gdk;
use gtk::glib;
use gtk::Orientation::Horizontal as H;
use gtk::Orientation::Vertical as V;
use sweepersim_gui_shared::robot_model::Preset;
use sweepersim_gui_shared::robot_model::{self, ROBOTS};
use sweepersim_gui_shared::shortcuts::Command;
use sweepersim_gui_shared::strings as s;

pub(crate) struct ModelPage {
    /// The page, whose first child holds the robot's column beside it.
    pub(crate) page: gtk::Box,
    pub(crate) stage: gtk::GLArea,
    pub(crate) models: Choice,
    pub(crate) plate: gtk::Button,
    pub(crate) rollers: gtk::Box,
    /// The session's robot, named while its run has the view.
    pub(crate) name: gtk::Label,
    pub(crate) status: gtk::Label,
    pub(crate) percent: gtk::Label,
    pub(crate) caption: gtk::Label,
}

pub(crate) fn model_page(
    state: &Shared,
    win: &adw::ApplicationWindow,
    pages: &adw::ViewStack,
    sidebar: &adw::OverlaySplitView,
) -> ModelPage {
    let content = bx(V, 6);
    let frame = page(pages, "model", &s::screen_model_3d());
    frame.append(&beside(sidebar, &content));
    let stage = gl_area(state, false);
    stage.set_tooltip_text(Some(&s::view_hint_fit()));
    gestures(state, &stage, true);
    let stage_shell = bx(V, 6);
    stage_shell.append(&stage);
    let tools = bx(H, 8);
    let models = Choice::new(
        &std::iter::once(s::model_follow().as_str())
            .chain(ROBOTS.iter().map(|r| r.title))
            .collect::<Vec<_>>(),
        0,
        state,
        |s, i| {
            s.camera.model = robot_model::picked(i);
            s.camera.plate = false;
            s.preview.reset();
            s.camera.zoom = 1.;
        },
    );
    tools.append(&models.button);
    let name = label("", "heading");
    name.set_visible(false);
    tools.append(&name);
    let status = label("", "caption");
    status.add_css_class("secondary");
    tools.append(&status);
    content.append(&tools);
    let under = gtk::Overlay::builder()
        .vexpand(true)
        .child(&stage_shell)
        .build();
    under.add_overlay(&models.panel);
    content.append(&under);
    let bar = bx(H, 4);
    bar.append(&action(state, &s::view_top(), |s| {
        s.camera.preset(Preset::Top)
    }));
    bar.append(&action(state, &s::model_underside(), |s| {
        s.camera.preset(Preset::Under)
    }));
    let plate = action(state, &s::model_label(), |s| s.camera.preset(Preset::Label));
    bar.append(&plate);
    bar.append(&inspector_button(state, win, "chassis"));
    bar.append(&flex());
    let rollers = bx(H, 2);
    let main = check_button(state, &s::layer_main_brush(), true, |s, b| {
        s.preview.enabled[0] = b
    });
    let side = check_button(state, &s::model_side(), true, |s, b| {
        s.preview.enabled[1] = b
    });
    rollers.append(&main);
    rollers.append(&side);
    rest_when_still([main, side]);
    rollers.append(&check_button(state, "0.1×", false, |s, b| {
        s.preview.slow = b
    }));
    bar.append(&rollers);
    stage_shell.append(&bar);
    let camera = bx(H, 4);
    for (icon, name, act) in [
        (
            "object-rotate-left-symbolic",
            s::view_rotate_left(),
            (|s: &mut State| s.camera.turn(-1, 0)) as fn(&mut State),
        ),
        (
            "object-rotate-right-symbolic",
            s::view_rotate_right(),
            |s| s.camera.turn(1, 0),
        ),
        ("go-up-symbolic", s::view_tilt_up(), |s| s.camera.turn(0, 1)),
        ("go-down-symbolic", s::view_tilt_down(), |s| {
            s.camera.turn(0, -1)
        }),
    ] {
        camera.append(&icon_action(state, icon, &name, act));
    }
    // A zoom button's tooltip names its key too.
    let zoom_button = |icon: &str, name: String, command: Command, act: fn(&mut State)| {
        let button = icon_action(state, icon, &name, act);
        button.set_tooltip_text(Some(&s::cmd_tip(&name, &command.label())));
        button
    };
    camera.append(&zoom_button(
        "zoom-out-symbolic",
        s::view_zoom_out(),
        Command::ZoomOut,
        |s| s.camera.scale(0.8),
    ));
    let percent = label("", "caption");
    percent.add_css_class("numeric");
    percent.set_width_chars(6);
    percent.set_xalign(0.5);
    camera.append(&percent);
    camera.append(&zoom_button(
        "zoom-in-symbolic",
        s::view_zoom_in(),
        Command::ZoomIn,
        |s| s.camera.scale(1.25),
    ));
    camera.append(&zoom_button(
        "zoom-fit-best-symbolic",
        s::view_reset_camera(),
        Command::ZoomFit,
        |s| s.camera.preset(Preset::Fit),
    ));
    tools.append(&flex());
    tools.append(&camera);
    let caption = label("", "caption");
    caption.set_wrap(true);
    stage_shell.append(&caption);
    ModelPage {
        page: frame,
        stage,
        models,
        plate,
        rollers,
        name,
        status,
        percent,
        caption,
    }
}

/// The preview's brushes rest where the system asks for reduced motion, from
/// the start and whenever it begins to; the reader can turn them on.
fn rest_when_still(brushes: [gtk::CheckButton; 2]) {
    let Some(settings) = gtk::Settings::default() else {
        return;
    };
    let rest = move |settings: &gtk::Settings| {
        if !settings.is_gtk_enable_animations() {
            brushes.iter().for_each(|brush| brush.set_active(false));
        }
    };
    rest(&settings);
    settings.connect_gtk_enable_animations_notify(rest);
}

#[derive(Clone)]
pub struct Choice {
    pub button: gtk::ToggleButton,
    pub panel: gtk::Box,
    pub rows: Vec<gtk::Button>,
}

impl Choice {
    pub fn new(
        names: &[&str],
        selected: usize,
        state: &Shared,
        change: fn(&mut State, usize),
    ) -> Self {
        let b = gtk::ToggleButton::with_label(&format!("{}  ▾", names[selected]));
        b.set_width_request(210);
        let list = bx(V, 0);
        list.set_halign(gtk::Align::Start);
        list.set_valign(gtk::Align::Start);
        list.set_width_request(210);
        list.add_css_class("card");
        list.set_visible(false);
        let mut rows = vec![];
        for (i, name) in names.iter().enumerate() {
            let text = format!("{name}  ▾");
            let weak = b.downgrade();
            let st = state.clone();
            let row = button(name, move || {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.set_label(&text);
                    b.grab_focus();
                }
                change(&mut st.borrow_mut(), i);
            });
            row.set_hexpand(true);
            list.append(&row);
            rows.push(row);
        }
        let panel = list.clone();
        b.connect_toggled(move |b| {
            panel.set_visible(b.is_active());
            if b.is_active() {
                panel.child_focus(gtk::DirectionType::TabForward);
            }
        });
        let key = gtk::EventControllerKey::new();
        let weak = b.downgrade();
        key.connect_key_pressed(move |_, k, _, _| {
            if k == gdk::Key::Escape {
                if let Some(b) = weak.upgrade() {
                    b.set_active(false);
                    b.grab_focus();
                }
                glib::Propagation::Stop
            } else {
                glib::Propagation::Proceed
            }
        });
        list.add_controller(key);
        Self {
            button: b,
            panel: list,
            rows,
        }
    }
}
