// SPDX-License-Identifier: Apache-2.0
//! Building the window: the markup, the drawing surfaces and the session it opens with.

use crate::input::{connect_buttons, connect_choices, connect_keys, connect_pointer};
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
use std::{cell::RefCell, time::Instant};
use sweepersim_gui_shared::background::Pending;
use sweepersim_gui_shared::channels::{data, Row};
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::scene_view::SceneView;
use sweepersim_gui_shared::self_test::{Script, Test};
use sweepersim_gui_shared::strings as s;
use sweepersim_gui_shared::{leave_if_library_stuck, Opened, Opening, Settings};
use windows::Foundation::TimeSpan;
use windows::Foundation::TypedEventHandler;
use windows::Win32::Foundation::HWND;
use windows_core::IInspectable;
use windows_core::Interface;
use windows_core::Result;
use windows_core::HSTRING;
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
    use sweepersim_gui_shared::{choices, physics, shortcuts};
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
                "<ListViewItem x:Name=\"Row{i}\" MinHeight=\"28\"><Grid Width=\"226\"><TextBlock x:Name=\"Name{i}\" Margin=\"{indent},0,0,0\" FontWeight=\"{weight}\" FontSize=\"12\"/><TextBlock x:Name=\"Count{i}\" FontFamily=\"Cascadia Mono, Consolas\" FontSize=\"12\" HorizontalAlignment=\"Right\"/></Grid></ListViewItem>",
            )
        })
        .collect();
    // Named once a run says which board they are of.
    let channels: String = (0..data().channels.len())
        .map(|i| format!("<ComboBoxItem x:Name=\"Lane{i}\"/>"))
        .collect();
    let mut markup = markup
        .replace("<!-- PERIPHERALS -->", &peripherals)
        .replace("<!-- PAGES -->", &items(choices::inspector_pages()))
        .replace("<!-- CHANNELS -->", &channels)
        .replace("<!-- SPEEDS -->", &items(choices::speed_labels()))
        .replace("<!-- MAPS -->", &items(choices::map_mode_labels()))
        .replace("<!-- SPANS -->", &items(choices::span_labels()))
        .replace("<!-- STEPS -->", &items(choices::step_labels()))
        .replace("<!-- PLOT_SPANS -->", &items(physics::span_labels()));
    for (name, accelerator) in [
        ("OPEN", shortcuts::OPEN_SCENE),
        ("SETTINGS", shortcuts::SESSION_SETTINGS),
        ("STOP", shortcuts::STOP),
        ("RESTART", shortcuts::RESTART),
        ("STEP", shortcuts::STEP),
        ("SIMULATION", shortcuts::SIMULATION),
        ("MCU_FOCUS", shortcuts::MCU_FOCUS),
        ("MODEL_3D", shortcuts::MODEL_3D),
        ("PHYSICS", shortcuts::PHYSICS),
        ("KEY_A", shortcuts::PANEL_KEY_A),
        ("KEY_B", shortcuts::PANEL_KEY_B),
        ("KEY_C", shortcuts::PANEL_KEY_C),
        ("INSPECTOR", shortcuts::INSPECTOR),
        ("ANALYZER", shortcuts::ANALYZER_WINDOW),
        ("SIDEBAR", shortcuts::ROBOT_SIDEBAR),
    ] {
        // XAML calls Alt the menu key.
        let held: Vec<&str> = shortcuts::modifiers(accelerator)
            .map(|m| if m == "Alt" { "Menu" } else { m })
            .collect();
        let held = if held.is_empty() {
            "None".to_owned()
        } else {
            held.join(",")
        };
        markup = markup
            .replace(&format!("%{name}%"), &shortcuts::label(accelerator))
            .replace(&format!("%{name}.key%"), &shortcuts::key(accelerator))
            .replace(&format!("%{name}.modifiers%"), &held);
    }
    markup
}

/// Draws the surfaces in view. A canvas draws while it is asked to, so the
/// screen is not borrowed then.
fn redraw() -> Result<()> {
    let mut next = None;
    access(|s| {
        next = Some((
            s.canvas.clone(),
            s.signals.clone(),
            s.detail.clone(),
            !s.beside_column(),
            s.detached_plot(),
            s.comparing()?
                .then(|| (s.compare.clone(), s.compare_legend.clone())),
            s.map_window_plots(),
        ));
        Ok(())
    })?;
    if let Some((c, sig, detail, active, floating, compare, windows)) = next {
        if let Some((maps, legend)) = compare {
            maps.iter().for_each(Canvas::redraw);
            legend.redraw();
        }
        windows.iter().for_each(Canvas::redraw);
        c.redraw();
        // The robot's card is in every view; the wiring's signals are not beside the model or the graphs.
        detail.redraw();
        if active {
            sig.redraw();
        }
        if let Some(plot) = floating {
            plot.redraw();
        }
    }
    Ok(())
}

/// Shows at once what a click, a key or a choice changed.
pub(crate) fn refresh_now() -> Result<()> {
    access(Screen::show_changes)?;
    redraw()
}

/// Only start a session once the selected profile has finished loading.
enum Startup {
    Settings(Pending<sweepersim_gui_shared::Result<Settings>>),
    Session(Opening),
}

/// The window before its first session has started.
struct Starting {
    startup: Startup,
    /// The window was asked to close: it does once the session is over.
    closing: bool,
    /// The window, which a message about the start belongs to.
    owner: HWND,
    screen: Box<dyn FnOnce(Opened) -> Result<()>>,
}
thread_local! {static STARTING: RefCell<Option<Starting>> = const{RefCell::new(None)};}

/// Make the screen once the first session is there. Without one there is
/// nothing to show: say why and end.
fn start() -> Result<()> {
    let taken = STARTING.with(|slot| {
        let mut slot = slot.borrow_mut();
        let starting = slot.as_mut()?;
        let opened = match &starting.startup {
            Startup::Settings(pending) => match pending.take()? {
                Ok(cfg) => {
                    starting.startup = Startup::Session(Opening::new(cfg));
                    return None;
                }
                Err(why) => Err(why),
            },
            Startup::Session(opening) => opening.take()?.1,
        };
        let starting = slot.take()?;
        Some((starting.screen, starting.closing, starting.owner, opened))
    });
    match taken {
        Some((screen, closing, _, Ok(opened))) => {
            screen(opened)?;
            if closing {
                access(|s| {
                    s.closing = true;
                    s.stop();
                    Ok(())
                })?;
            }
            Ok(())
        }
        Some((_, true, _, Err(_))) => exit(0),
        Some((_, false, owner, Err(why))) => {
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
    let mut finish = false;
    access(|s| {
        finish = s.update()?;
        Ok(())
    })?;
    if !finish {
        redraw()?;
    } else {
        if let Some(mut s) = SCREEN.with(|slot| slot.take()) {
            s.close_panels();
            s.close_map_windows();
            s.timer.Stop()?;
            // The session is over and its files are closed.
            leave_if_library_stuck(0);
            s.win.close();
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
    win.native_window().SetContent(&root)?;
    set_icon(&win)?;
    let timer = DispatcherQueue::GetForCurrentThread()?.CreateTimer()?;
    timer.SetInterval(TimeSpan { Duration: 500000 })?;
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
            s.closing = true;
            s.stop();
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
    let test = test.map(str::to_owned);
    let mode = test.clone();
    let settings = Pending::run(move || session_settings(mode.as_deref()));
    let (ui, window, started) = (ui.clone(), win.clone(), timer.clone());
    let screen = Box::new(move |opened: Opened| {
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
        show_screen(parts, opened, test.as_deref(), preview)
    });
    let native = win.native_window().cast::<naui_winui3::IWindowNative>()?;
    // SAFETY: the window made above lives.
    let owner = unsafe { native.WindowHandle()? };
    STARTING.with(|slot| {
        slot.replace(Some(Starting {
            startup: Startup::Settings(settings),
            closing: false,
            owner,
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

fn show_screen(parts: Parts, opened: Opened, test: Option<&str>, preview: bool) -> Result<()> {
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
        root,
        canvas,
        settings: opened.session.config.repeat(),
        sim: opened.session,
        view: 0,
        timer,
        test: test.map(|_| 0),
        begin: Instant::now(),
        closing: false,
        pending: None,
        opening: None,
        jobs: Vec::new(),
        signals,
        detail,
        told: Default::default(),
        layer_help: Default::default(),
        scale: (0., 0.02),
        // USART2, the line to Linux.
        bus: Row::all()
            .iter()
            .position(|row| *row == Row::Peripheral(1))
            .unwrap_or_default(),
        cursor: Default::default(),
        lanes: Vec::new(),
        setup: Default::default(),
        setup_options: Default::default(),
        setup_house: Default::default(),
        history: u64::MAX,
        scene_view: SceneView::opening(),
        map_windows: Default::default(),
        compare_legend,
        scene_canvas: Default::default(),
        refresh: Instant::now(),
        shown_run: Default::default(),
        frames: 0,
        stage: Default::default(),
        drag: None,
        shown: 0,
        script: match test {
            Some("bench") => Some(Script::new(Test::Bench)),
            Some("echo") => Some(Script::new(Test::Echo)),
            Some("board") => Some(Script::new(Test::Board)),
            _ => None,
        },
        preview: Default::default(),
        last: Instant::now(),
        problem: String::new(),
        failed: None,
        kept: Default::default(),
        loaded_preferences: false,
        followed: [crate::dock::Followed::START; 2],
        compare,
    };
    screen.scene_canvas.load(opened.mesh);
    screen.load_preferences();
    screen.drive_sliders()?;
    screen.select_view()?;
    if preview {
        screen.sim.key('A');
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
    refresh_now()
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
            let now = (s.view != 1)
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
            let canvas = &mut scene_canvas::Fluent(p, s.dark());
            // MCU Focus has the scene here; every other view the robot.
            if s.view == 1 {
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
            s.scope(p);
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
                    &mut scene_canvas::Fluent(p, dark),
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
                &mut scene_canvas::Fluent(p, dark),
                &s.sim,
                w,
                h,
            );
            Ok(())
        });
    });
    Ok(legend)
}

/// The session the window opens with.
fn session_settings(test: Option<&str>) -> sweepersim_gui_shared::Result<Settings> {
    Ok(match test {
        Some("board") => {
            let location = std::env::var_os("SWEEPERSIM_BOARD_TEST_PROFILE")
                .ok_or_else(s::error_choose_preset)?;
            let mut cfg = Settings::load(std::path::Path::new(&location))?;
            cfg.record = std::env::var_os("SWEEPERSIM_BOARD_TEST_OUTPUT")
                .ok_or_else(s::error_new_recording)?
                .into();
            cfg.power = true;
            cfg
        }
        Some(mode) => sweepersim_gui_shared::settings::fixture(mode)?,
        // `--profile FILE` starts with saved board paths.
        None => match std::env::args_os().skip_while(|a| a != "--profile").nth(1) {
            Some(file) => Settings::load(std::path::Path::new(&file))?,
            None => Settings::default_scene(),
        },
    })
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
    // Windows has no command for the column's toggle or for a main menu.
    use sweepersim_gui_shared::shortcuts as keys;
    let listed = keys::listed(&[
        keys::ROBOT_SIDEBAR,
        keys::MAIN_MENU,
        keys::SHORTCUTS,
        keys::QUIT,
    ]);
    let listed: Vec<String> = listed
        .into_iter()
        .map(|(key, what)| format!("{key}    {what}"))
        .collect();
    get::<TextBlock>(root, "Shortcuts")?.SetText(&HSTRING::from(listed.join("\n")))?;
    let icon =
        include_bytes!("../../GTK4/icons/hicolor/128x128/apps/org.iot_liberator.SweeperSim.png");
    // SAFETY: the PNG bytes are static and the stream lives through decoding.
    if let Some(bytes) = unsafe { SHCreateMemStream(Some(icon)) } {
        let stream: IRandomAccessStream =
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
