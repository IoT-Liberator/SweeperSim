// SPDX-License-Identifier: Apache-2.0
//! Building the window: the markup, the drawing surfaces and the session it opens with.

use crate::input::{connect_buttons, connect_choices, connect_keys, connect_pointer};
use crate::opened::connect_drop;
use crate::remembered::config_folder;
use crate::scene_canvas;
use crate::SCREEN;
use crate::{access, fail, get, keep_toolbar, Screen};
use naui_windows::Canvas;
use naui_windows::Ui;
use naui_windows::Window;
use naui_winui3::Microsoft::UI::Dispatching::DispatcherQueue;
use naui_winui3::Microsoft::UI::Dispatching::DispatcherQueueTimer;
use naui_winui3::Microsoft::UI::Xaml::Controls::ComboBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBlock;
use naui_winui3::Microsoft::UI::Xaml::Markup::XamlReader;
use std::{
    cell::RefCell,
    time::{Duration, Instant},
};
use sweepersim_gui_shared::background::Pending;
use sweepersim_gui_shared::channels::{data, default_row, Row};
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::parts::PanelKey;
use sweepersim_gui_shared::preferences::{Preferences, Saver};
use sweepersim_gui_shared::refresh::Due;
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::self_test::{Script, Test};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{
    leave_if_library_stuck, Opened, OpenedFile, Opening, SessionHost, Settings,
};
use windows::Foundation::TimeSpan;
use windows::Foundation::TypedEventHandler;
use windows::Win32::Foundation::HWND;
use windows_core::IInspectable;
use windows_core::Interface;
use windows_core::Result;
use windows_core::HSTRING;
/// The period of the window's one timer. A run's scene is drawn when it ticks,
/// so at most this often.
const TICK: Duration = Duration::from_millis(50);

/// The window's markup with the robots of the registry in the preview's list
/// and the packaged scenes in the session's.
fn shell_markup() -> String {
    let item = |title: &str| {
        let title = title
            .replace('&', "&amp;")
            .replace('<', "&lt;")
            .replace('"', "&quot;");
        format!("<ComboBoxItem Content=\"{title}\"/>")
    };
    let robots = sweepersim_gui_shared::robot_model::ROBOTS.iter();
    let robots: String = robots.map(|r| item(r.title)).collect();
    let scenes = sweepersim_gui_shared::scenes();
    let scenes: String = scenes.iter().map(|(name, _)| item(name)).collect();
    filled(s::xaml(include_str!("shell.xaml")))
        .replace(
            "<!-- ROBOTS: one item per built-in robot, filled in when loaded. -->",
            &robots,
        )
        .replace("<!-- SCENES -->", &scenes)
        .replace(
            "<!-- LAYERS: one row of switches per group of gui/shared/data/layers.json. -->",
            &layer_rows(),
        )
}

/// The switches of the scene's layers, a row for each group.
fn layer_rows() -> String {
    let opening = SceneView::opening();
    let row = |group: &Vec<Layer>| {
        let switches: String = group
            .iter()
            .map(|layer| {
                let checked = if layer.on(&opening) { "True" } else { "False" };
                format!(
                    "<ToggleButton x:Name=\"{}\" Content=\"{}\" IsChecked=\"{checked}\" FontSize=\"12\" Padding=\"10,4\"/>",
                    layer.key(),
                    layer.label().replace('&', "&amp;")
                )
            })
            .collect();
        format!("<Border Background=\"{{ThemeResource OverlayBrush}}\" BorderBrush=\"{{ThemeResource OverlayEdge}}\" BorderThickness=\"1\" CornerRadius=\"8\" Padding=\"3\" HorizontalAlignment=\"Left\"><StackPanel Orientation=\"Horizontal\" Spacing=\"3\">{switches}</StackPanel></Border>")
    };
    Layer::groups().iter().map(row).collect()
}

/// The markup with the shared lists in the pickers that offer them, and the
/// shared shortcuts where it names them.
pub(crate) fn filled(markup: String) -> String {
    use sweepersim_gui_shared::{choices, physics, shortcuts::Command, shortcuts::Modifier};
    let items = |labels: Vec<String>| -> String {
        let item = |label| format!("<ComboBoxItem Content=\"{label}\"/>");
        labels.iter().map(item).collect()
    };
    let rows = Row::all();
    let peripherals: String = rows
        .iter()
        .enumerate()
        .map(|(i, row)| {
            let (weight, indent) = match row {
                Row::Peripheral(_) => ("SemiBold", 0),
                Row::Channel(_) => ("Normal", 12),
            };
            format!(
                "<ListViewItem x:Name=\"Row{i}\" MinHeight=\"28\"><Grid Width=\"226\" ColumnSpacing=\"6\"><Grid.ColumnDefinitions><ColumnDefinition Width=\"*\"/><ColumnDefinition Width=\"Auto\"/></Grid.ColumnDefinitions><TextBlock x:Name=\"Name{i}\" Margin=\"{indent},0,0,0\" FontWeight=\"{weight}\" FontSize=\"12\" TextTrimming=\"CharacterEllipsis\"/><TextBlock x:Name=\"Count{i}\" Grid.Column=\"1\" FontFamily=\"Cascadia Mono, Consolas\" FontSize=\"12\"/></Grid></ListViewItem>",
            )
        })
        .collect();
    // Named once a run says which board they are of.
    let channels: String = (0..data().channels.len())
        .map(|i| format!("<ComboBoxItem x:Name=\"Lane{i}\"/>"))
        .collect();
    let mut markup = markup
        .replace("%SPEED_AT_START%", &choices::real_time().to_string())
        .replace("%SPAN_AT_START%", &choices::SPAN_AT_START.to_string())
        .replace("%STEP_AT_START%", &choices::STEP_AT_START.to_string())
        .replace("<!-- PERIPHERALS -->", &peripherals)
        .replace("<!-- PAGES -->", &items(choices::inspector_pages()))
        .replace("<!-- CHANNELS -->", &channels)
        .replace("<!-- SPEEDS -->", &items(choices::speed_labels()))
        .replace("<!-- MAPS -->", &items(choices::map_mode_labels()))
        .replace("<!-- SPANS -->", &items(choices::span_labels()))
        .replace("<!-- STEPS -->", &items(choices::step_labels()))
        .replace("<!-- PLOT_SPANS -->", &items(physics::span_labels()));
    for (name, command) in [
        ("SIMULATION", Command::Simulation),
        ("MCU_FOCUS", Command::McuFocus),
        ("MODEL_3D", Command::Model),
        ("PHYSICS", Command::Physics),
        ("OPEN", Command::OpenScene),
        ("SETTINGS", Command::SessionSettings),
        ("STOP", Command::Stop),
        ("RESTART", Command::Reset),
        ("STEP", Command::Step),
        ("KEY_A", Command::KeyA),
        ("KEY_B", Command::KeyB),
        ("KEY_C", Command::KeyC),
        ("INSPECTOR", Command::Inspector),
        ("ANALYZER", Command::AnalyzerWindow),
        ("SIDEBAR", Command::RobotColumn),
        ("ZOOM_IN", Command::ZoomIn),
        ("ZOOM_OUT", Command::ZoomOut),
        ("ZOOM_FIT", Command::ZoomFit),
    ] {
        // XAML calls Alt the menu key.
        let held: Vec<String> = command
            .modifiers()
            .iter()
            .map(|&m| match m {
                Modifier::Alt => "Menu".to_owned(),
                other => format!("{other:?}"),
            })
            .collect();
        let held = if held.is_empty() {
            "None".to_owned()
        } else {
            held.join(",")
        };
        markup = markup
            .replace(&format!("%{name}%"), &command.label())
            .replace(&format!("%{name}.key%"), &command.key().to_uppercase())
            .replace(&format!("%{name}.modifiers%"), &held);
    }
    markup
}

/// Draws what is due of the surfaces on the screen. A canvas draws while it is
/// asked to, so the screen is not borrowed then.
fn redraw(due: Due) -> Result<()> {
    let mut canvases = Vec::new();
    access(|s| {
        let main = s.seen()[0];
        if due.scene {
            if main {
                canvases.push(s.canvas.clone());
            }
            canvases.extend(s.map_window_plots());
        }
        if due.rest {
            if main {
                // The robot's card is in every view; the wiring's signals are
                // not beside the model or the graphs.
                canvases.push(s.detail.clone());
                if !s.beside_column() {
                    canvases.push(s.signals.clone());
                }
                if s.comparing()? {
                    canvases.extend(s.compare.iter().cloned());
                    canvases.push(s.compare_legend.clone());
                }
            }
            canvases.extend(s.analyzer_window_plot());
        }
        Ok(())
    })?;
    canvases.iter().for_each(Canvas::redraw);
    Ok(())
}

/// Shows at once what a click, a key or a choice changed.
pub(crate) fn refresh_now() -> Result<()> {
    access(Screen::show_changes)?;
    redraw(Due {
        scene: true,
        rest: true,
    })
}

/// Only start a session once the preferences and the selected profile have
/// finished loading.
enum Startup {
    Settings(Pending<sweepersim_gui_shared::Result<(Settings, Preferences)>>),
    Session(Opening),
}

/// The window before its first session has started.
struct Starting {
    startup: Startup,
    /// The window was asked to close: it does once the session is over.
    closing: bool,
    /// A self-test, which ends where its session does not start.
    test: bool,
    /// The window, which a message about the start belongs to.
    owner: HWND,
    win: Window,
    kept: Preferences,
    screen: Box<dyn FnOnce(Opened, Preferences) -> Result<()>>,
}

/// Open the window as large as it was left, within the screen.
fn place(win: &Window, owner: HWND, kept: &Preferences) -> Result<()> {
    let room = crate::screen_room();
    let Some(frame) = kept.window.and_then(|frame| frame.within(&[room])) else {
        return Ok(());
    };
    win.set_size(frame.width, frame.height);
    centre(owner)?;
    if frame.maximized {
        win.set_state(naui_core::WindowState::Maximized);
    }
    Ok(())
}
thread_local! {static STARTING: RefCell<Option<Starting>> = const{RefCell::new(None)};}

/// Make the screen once the first session is there. Where the one asked for
/// does not start, the built-in scene does and the window says why; without
/// any there is nothing to show: say why and end.
fn start() -> Result<()> {
    let taken = STARTING.with(|slot| {
        let mut slot = slot.borrow_mut();
        let starting = slot.as_mut()?;
        let opened = match &starting.startup {
            Startup::Settings(pending) => match pending.take()? {
                Ok((cfg, kept)) => {
                    // A failure leaves the window as it was made.
                    let _ = place(&starting.win, starting.owner, &kept);
                    starting.kept = kept;
                    starting.startup = Startup::Session(if starting.test {
                        Opening::new(cfg)
                    } else {
                        Opening::first(cfg, Settings::default_scene())
                    });
                    return None;
                }
                Err(why) => Err(why),
            },
            Startup::Session(opening) => opening.take()?.1,
        };
        let starting = slot.take()?;
        let (screen, kept) = (starting.screen, starting.kept);
        Some((screen, kept, starting.closing, starting.owner, opened))
    });
    match taken {
        Some((screen, kept, closing, _, Ok(mut opened))) => {
            let refused = opened.instead_of.take();
            screen(opened, kept)?;
            if let Some(why) = refused {
                access(|s| {
                    s.host.problem = why;
                    s.show_changes()
                })?;
            }
            if closing {
                access(|s| {
                    s.host.close(Some(&mut s.sim));
                    Ok(())
                })?;
            }
            Ok(())
        }
        Some((_, _, true, _, Err(_))) => exit(0),
        Some((_, _, false, owner, Err(why))) => {
            report(owner, &why);
            exit(1)
        }
        None => Ok(()),
    }
}

/// End the program from where no session is left, also where a stuck library
/// would keep the exit handlers waiting.
pub(crate) fn exit(code: i32) -> ! {
    leave_if_library_stuck(code);
    std::process::exit(code)
}

fn report(owner: HWND, why: &str) {
    use windows::Win32::UI::WindowsAndMessaging::{MessageBoxW, MB_ICONERROR, MB_OK};
    eprintln!("{why}");
    // A test has nobody to close a message.
    if std::env::args().any(|a| a.ends_with("-test")) {
        return;
    }
    let (why, title) = (HSTRING::from(why), HSTRING::from("SweeperSim"));
    // SAFETY: `why` and `title` are NUL-terminated and live through the call.
    unsafe {
        MessageBoxW(
            Some(owner),
            windows_core::PCWSTR(why.as_ptr()),
            windows_core::PCWSTR(title.as_ptr()),
            MB_OK | MB_ICONERROR,
        );
    }
}

fn tick() -> Result<()> {
    if STARTING.with(|slot| slot.borrow().is_some()) {
        return start();
    }
    // A tick that finds the screen busy draws and ends nothing.
    let mut due = Some(Due::default());
    access(|s| {
        due = s.update()?;
        Ok(())
    })?;
    if let Some(due) = due {
        redraw(due)?;
    } else {
        if let Some(mut s) = SCREEN.with(|slot| slot.take()) {
            s.close_tool_windows();
            s.close_map_windows();
            s.timer.Stop()?;
            s.win.close();
            // Waits until what is remembered is written.
            drop(s);
            // The session is over and its files are closed.
            leave_if_library_stuck(0);
        }
    }
    Ok(())
}

pub(crate) fn build(ui: &Ui, win: Window, canvas: Canvas, test: Option<&str>) -> Result<()> {
    let root: Grid = XamlReader::Load(&HSTRING::from(shell_markup()))?.cast()?;
    keep_toolbar(&root)?;
    use naui_winui3::Microsoft::UI::Xaml::{ElementTheme, Media::MicaBackdrop};
    if let Ok(backdrop) = MicaBackdrop::new() {
        let _ = win.native_window().SetSystemBackdrop(&backdrop);
    }
    let preview = test.is_none() && std::env::args().any(|a| a == "--preview");
    if preview {
        root.SetRequestedTheme(if std::env::args().any(|a| a == "--dark") {
            ElementTheme::Dark
        } else {
            ElementTheme::Light
        })?;
    }
    let (detail, signals) = canvases(ui, &root, &canvas)?;
    let compare = compare_maps(ui, &root)?;
    let compare_legend = legend_canvas(ui, &root)?;
    about(&root)?;
    connect_keys(&root)?;
    connect_drop(&root)?;
    win.native_window().SetContent(&root)?;
    set_icon(&win)?;
    let timer = DispatcherQueue::GetForCurrentThread()?.CreateTimer()?;
    // A TimeSpan counts 100 ns.
    timer.SetInterval(TimeSpan {
        Duration: (TICK.as_nanos() / 100) as i64,
    })?;
    timer.SetIsRepeating(true)?;
    timer.Tick(&TypedEventHandler::<DispatcherQueueTimer, IInspectable>::new(|_, _| tick()))?;
    connect_buttons(&root)?;
    get::<ComboBox>(&root, "PlotSpan")?
        .SetSelectedIndex(sweepersim_gui_shared::physics::default_span() as i32)?;
    connect_choices(&root)?;
    connect_pointer(&canvas);
    win.on_close_request(|| {
        let mut held = false;
        let _ = access(|s| {
            held = true;
            s.remember_window();
            s.host.close(Some(&mut s.sim));
            Ok(())
        });
        // Nor does it go while its first session starts.
        if !held {
            STARTING.with(|slot| {
                let mut slot = slot.borrow_mut();
                if let Some(starting) = slot.as_mut() {
                    if let Startup::Session(opening) = &mut starting.startup {
                        starting.closing = true;
                        opening.stop();
                        held = true;
                    } else {
                        // Only the profile is loading. Closing can discard its reply.
                        slot.take();
                    }
                }
            });
        }
        if held {
            naui_core::CloseResponse::KeepOpen
        } else {
            naui_core::CloseResponse::Close
        }
    });
    let testing = test.is_some();
    let test = test.map(str::to_owned);
    let mode = test.clone();
    let settings = Pending::run(move || session_settings(mode.as_deref()));
    let (ui, window, started) = (ui.clone(), win.clone(), timer.clone());
    let placed = win.clone();
    let screen = Box::new(move |opened: Opened, kept: Preferences| {
        let parts = Parts {
            ui,
            win: window,
            root,
            canvas,
            signals,
            detail,
            compare,
            compare_legend,
            timer: started,
        };
        show_screen(parts, opened, kept, test.as_deref(), preview)
    });
    let native = win.native_window().cast::<naui_winui3::IWindowNative>()?;
    // SAFETY: the window made above lives.
    let owner = unsafe { native.WindowHandle()? };
    STARTING.with(|slot| {
        slot.replace(Some(Starting {
            startup: Startup::Settings(settings),
            closing: false,
            test: testing,
            owner,
            win: placed,
            kept: Default::default(),
            screen,
        }))
    });
    win.show();
    // Only now it has its size.
    centre(owner)?;
    timer.Start()
}

/// Put the window in the middle of the work area: placed by Windows' cascade, a
/// window as high as the screen leaves its lower edge outside it.
fn centre(window: HWND) -> Result<()> {
    use windows::Win32::UI::WindowsAndMessaging::{
        GetWindowRect, SetWindowPos, SWP_NOACTIVATE, SWP_NOSIZE, SWP_NOZORDER,
    };
    let Some(area) = crate::work_area() else {
        return Ok(());
    };
    let mut own = windows::Win32::Foundation::RECT::default();
    // SAFETY: the window is this program's and lives.
    unsafe {
        GetWindowRect(window, &mut own)?;
        // A window as wide as the screen has its unseen borders outside it on both
        // sides; one as high keeps its title bar inside.
        let x = area.left + ((area.right - area.left) - (own.right - own.left)) / 2;
        let y = area.top + ((area.bottom - area.top) - (own.bottom - own.top)).max(0) / 2;
        SetWindowPos(
            window,
            None,
            x,
            y,
            0,
            0,
            SWP_NOSIZE | SWP_NOZORDER | SWP_NOACTIVATE,
        )
    }
}

/// What the window is made of before it has a session.
struct Parts {
    ui: Ui,
    win: Window,
    root: Grid,
    canvas: Canvas,
    signals: Canvas,
    detail: Canvas,
    compare: [Canvas; 3],
    compare_legend: Canvas,
    timer: DispatcherQueueTimer,
}

fn show_screen(
    parts: Parts,
    opened: Opened,
    kept: Preferences,
    test: Option<&str>,
    preview: bool,
) -> Result<()> {
    let Parts {
        ui,
        win,
        root,
        canvas,
        signals,
        detail,
        compare,
        compare_legend,
        timer,
    } = parts;
    let mut screen = Screen {
        ui,
        inspector: None,
        analyzer: None,
        win,
        awake: Default::default(),
        root,
        canvas,
        host: SessionHost::new(opened.session.config.repeat()),
        sim: opened.session,
        view: 0,
        timer,
        test: test.map(|_| 0),
        begin: Instant::now(),
        jobs: Vec::new(),
        signals,
        detail,
        tile_help: Default::default(),
        layer_help: Default::default(),
        analyzer_range: (
            0.,
            sweepersim_gui_shared::choices::span(sweepersim_gui_shared::choices::SPAN_AT_START),
        ),
        bus: default_row(),
        analyzer_cursor: Default::default(),
        lanes: Vec::new(),
        setup: Default::default(),
        setup_options: Default::default(),
        setup_house: Default::default(),
        chip_id_asked: None,
        physics_cursor: Default::default(),
        scene_view: SceneView::opening(),
        map_windows: Default::default(),
        compare_legend,
        scene_canvas: Default::default(),
        still: false,
        refreshed: Instant::now(),
        drawing: Default::default(),
        frames: 0,
        stage: Default::default(),
        drag: None,
        frames_at_last_step: 0,
        script: match test {
            Some("bench") => Some(Script::new(Test::Bench)),
            Some("echo") => Some(Script::new(Test::Echo)),
            Some("board") => Some(Script::new(Test::Board)),
            _ => None,
        },
        preview: Default::default(),
        last: Instant::now(),
        kept,
        // A self-test leaves what the person chose as it is.
        saver: test
            .is_none()
            .then(|| Saver::new(Preferences::file_in(&config_folder()))),
        followed: [crate::dock::Followed::START; 2],
        compare,
    };
    if test.is_none() {
        screen.host.keep_chip_ids_in(config_folder());
    }
    screen.stage.counting = test.is_some();
    screen.scene_canvas.load(opened.mesh);
    screen.show_preferences()?;
    screen.drive_sliders()?;
    screen.select_view()?;
    if preview {
        screen.sim.key(PanelKey::Start);
        if std::env::args().any(|a| a == "--settings") {
            screen.click("Settings")?;
        }
        if std::env::args().any(|a| a == "--focus") {
            screen.click("Focus")?;
        }
    }
    if screen.sim.config.bench() {
        screen.click("Focus")?;
    }
    SCREEN.with(|slot| slot.replace(Some(screen)));
    // A scene the command line names is in the settings already.
    if let (None, Some(robot @ OpenedFile::Robot(_))) = (test, named_file()) {
        access(|s| s.open_dropped(robot))?;
    }
    refresh_now()
}

/// The file the command line names without an option, as Explorer's "Open
/// with" and the jump list do.
fn named_file() -> Option<OpenedFile> {
    OpenedFile::on_command_line(std::env::args_os().skip(1), &["--profile"])
}

/// The long form of the label of the sensor drawing under the pointer.
fn hover_twin(detail: &Canvas) {
    let target = detail.native_grid();
    let told = std::cell::RefCell::new(None::<String>);
    detail.on_pointer(move |e| {
        if e.phase != naui_core::PointerPhase::Move {
            return;
        }
        let _ = access(|s| {
            let (w, h) = (target.ActualWidth()?, target.ActualHeight()?);
            let now = (s.view != crate::panels::FOCUS)
                .then(|| {
                    sweepersim_gui_shared::drawing::twin_hover(&s.sim, w, h, e.point.x, e.point.y)
                })
                .flatten();
            // Set anew, a tooltip closes: only when it says something else.
            if *told.borrow() != now {
                crate::panels::tooltip(&target, now.as_deref())?;
                told.replace(now);
            }
            Ok(())
        });
    });
}

/// The drawing surfaces in their places: the sidebar's detail, the scene and
/// the signals. Returns the detail's and the signals' canvas.
fn canvases(ui: &Ui, root: &Grid, canvas: &Canvas) -> Result<(Canvas, Canvas)> {
    let detail = ui.canvas().map_err(fail)?;
    get::<Grid>(root, "Twin")?
        .Children()?
        .Append(&detail.native_grid())?;
    detail.on_draw(|p| {
        let _ = access(|s| {
            let (w, h) = (p.width(), p.height());
            let canvas = &mut scene_canvas::Fluent(p, s.dark(), s.contrast());
            // MCU Focus has the scene here; every other view the robot.
            if s.view == crate::panels::FOCUS {
                let at = Default::default();
                sweepersim_gui_shared::drawing::scene(canvas, &s.sim, at, w, h, false)
            } else {
                sweepersim_gui_shared::drawing::twin(canvas, &s.sim, w, h)
            }
            Ok(())
        });
    });
    hover_twin(&detail);
    get::<Grid>(root, "Surface")?
        .Children()?
        .Append(&canvas.native_grid())?;
    let signals = ui.canvas().map_err(fail)?;
    get::<Grid>(root, "Signals")?
        .Children()?
        .Append(&signals.native_grid())?;
    signals.on_draw(|p| {
        let _ = access(|s| {
            s.draw_analyzer(p);
            Ok(())
        });
    });
    Ok((detail, signals))
}

/// The three maps of the comparison page.
fn compare_maps(ui: &Ui, root: &Grid) -> Result<[Canvas; 3]> {
    let compare = [ui.canvas(), ui.canvas(), ui.canvas()];
    let compare = compare.map(|c| c.map_err(fail));
    let [a, b, c] = compare;
    let compare = [a?, b?, c?];
    for (pane, map) in compare.iter().enumerate() {
        get::<Grid>(root, &format!("Compare{pane}"))?
            .Children()?
            .Append(&map.native_grid())?;
        map.on_draw(move |p| {
            let _ = access(|s| {
                let (w, h) = (p.width(), p.height());
                let dark = s.dark();
                sweepersim_gui_shared::drawing::compare(
                    &mut scene_canvas::Fluent(p, dark, s.contrast()),
                    &s.sim,
                    pane,
                    w,
                    h,
                );
                Ok(())
            });
        });
    }
    Ok(compare)
}

/// The legend under the comparison's maps.
fn legend_canvas(ui: &Ui, root: &Grid) -> Result<Canvas> {
    let legend = ui.canvas().map_err(fail)?;
    get::<Grid>(root, "CompareLegend")?
        .Children()?
        .Append(&legend.native_grid())?;
    legend.on_draw(|p| {
        let _ = access(|s| {
            let (w, h) = (p.width(), p.height());
            let dark = s.dark();
            sweepersim_gui_shared::drawing::compare_legend(
                &mut scene_canvas::Fluent(p, dark, s.contrast()),
                &s.sim,
                w,
                h,
            );
            Ok(())
        });
    });
    Ok(legend)
}

/// The session the window opens with, and what is remembered.
fn session_settings(test: Option<&str>) -> sweepersim_gui_shared::Result<(Settings, Preferences)> {
    let kept = || Preferences::load(&Preferences::file_in(&config_folder()));
    let (mut cfg, kept) = match test {
        Some("board") => {
            let location = std::env::var_os("SWEEPERSIM_BOARD_TEST_PROFILE")
                .ok_or_else(s::error_choose_preset)?;
            let mut cfg = Settings::load(std::path::Path::new(&location))?;
            cfg.record = std::env::var_os("SWEEPERSIM_BOARD_TEST_OUTPUT")
                .ok_or_else(s::error_new_recording)?
                .into();
            cfg.power = true;
            (cfg, Preferences::default())
        }
        Some(mode) => (
            sweepersim_gui_shared::self_test::fixture(mode)?,
            Preferences::default(),
        ),
        // `--profile FILE` starts with saved board paths, its scene among them.
        None => match std::env::args_os().skip_while(|a| a != "--profile").nth(1) {
            Some(file) => (Settings::load(std::path::Path::new(&file))?, kept()),
            None => {
                let kept = kept();
                let mut cfg = Settings::default_scene();
                if let Some(scene) = kept.start_scene() {
                    cfg.scene = scene;
                }
                (cfg, kept)
            }
        },
    };
    if let (None, Some(OpenedFile::Scene(scene))) = (test, named_file()) {
        cfg.scene = scene;
    }
    // What was last applied runs; a self-test has nothing of it.
    let mut cfg = kept.chosen.start(cfg);
    // A self-test reads and keeps nothing of the person's.
    if test.is_none() {
        cfg.chip_id_folder = Some(config_folder());
    }
    Ok((cfg, kept))
}

/// Device pixels per layout unit, for images rendered off screen.
pub(crate) fn density(root: &Grid) -> f64 {
    use naui_winui3::Microsoft::UI::Xaml::UIElement;
    root.cast::<UIElement>()
        .and_then(|v| v.XamlRoot())
        .and_then(|v| v.RasterizationScale())
        .map_or(1., |v| v.clamp(1., 4.))
}

/// The icon and the version in Settings → About.
fn about(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::{Controls::Image, Media::Imaging::BitmapImage};
    use sweepersim_gui_shared::shortcuts::Modifier;
    use windows::Storage::Streams::IRandomAccessStream;
    use windows::Win32::System::WinRT::{CreateRandomAccessStreamOverStream, BSOS_DEFAULT};
    use windows::Win32::UI::Shell::SHCreateMemStream;
    get::<TextBlock>(root, "AboutName")?.SetText(&HSTRING::from(format!(
        "SweeperSim {}",
        sweepersim_gui_shared::VERSION
    )))?;
    let robots = sweepersim_gui_shared::robot_model::ROBOTS.iter();
    let robots: Vec<&str> = robots.map(|r| r.app_title).collect();
    get::<TextBlock>(root, "AboutRobots")?.SetText(&HSTRING::from(format!(
        "{}: {}",
        s::about_robots(),
        robots.join(", ")
    )))?;
    let mut listed = sweepersim_gui_shared::shortcuts::listed();
    // The speed box's access key, which is this app's own.
    let speed = [format!("{:?}", Modifier::Alt), "V".to_owned()].join("+");
    listed.push((speed, s::cmd_speed_long()));
    let (keys, what): (Vec<_>, Vec<_>) = listed.into_iter().unzip();
    get::<TextBlock>(root, "ShortcutKeys")?.SetText(&HSTRING::from(keys.join("\n")))?;
    get::<TextBlock>(root, "Shortcuts")?.SetText(&HSTRING::from(what.join("\n")))?;
    let icon =
        include_bytes!("../../GTK4/icons/hicolor/128x128/apps/org.iot_liberator.SweeperSim.png");
    // SAFETY: the PNG bytes are static and the stream lives through decoding.
    if let Some(bytes) = unsafe { SHCreateMemStream(Some(icon)) } {
        let stream: IRandomAccessStream =
            // SAFETY: `bytes` is a live stream, and the interface asked for is the one it is given
            // as.
            unsafe { CreateRandomAccessStreamOverStream(&bytes, BSOS_DEFAULT)? };
        let image = BitmapImage::new()?;
        image.SetSource(&stream)?;
        get::<Image>(root, "AboutIcon")?.SetSource(&image)?;
    }
    Ok(())
}

/// The program's own icon (resource 1, see build.rs) for a window's title bar
/// and task bar button; an unpackaged WinUI window has none by itself.
pub(crate) fn set_icon(win: &Window) -> Result<()> {
    use windows::Win32::{
        Foundation::{LPARAM, WPARAM},
        System::LibraryLoader::GetModuleHandleW,
        UI::HiDpi::{GetDpiForWindow, GetSystemMetricsForDpi},
        UI::WindowsAndMessaging::{
            LoadImageW, SendMessageW, ICON_BIG, ICON_SMALL, IMAGE_ICON, LR_DEFAULTCOLOR, SM_CXICON,
            SM_CXSMICON, WM_SETICON,
        },
    };
    // SAFETY: the window is `win`'s and live; resource 1 is named as `MAKEINTRESOURCE` does.
    unsafe {
        let window = win
            .native_window()
            .cast::<naui_winui3::IWindowNative>()?
            .WindowHandle()?;
        let module = GetModuleHandleW(None)?;
        for (kind, metric) in [(ICON_BIG, SM_CXICON), (ICON_SMALL, SM_CXSMICON)] {
            let size = GetSystemMetricsForDpi(metric, GetDpiForWindow(window));
            let icon = LoadImageW(
                Some(module.into()),
                windows_core::PCWSTR(1 as *const u16),
                IMAGE_ICON,
                size,
                size,
                LR_DEFAULTCOLOR,
            )?;
            SendMessageW(
                window,
                WM_SETICON,
                Some(WPARAM(kind as usize)),
                Some(LPARAM(icon.0 as isize)),
            );
        }
    }
    Ok(())
}
