// SPDX-License-Identifier: Apache-2.0
//! What the keyboard, the buttons and the pointer do.

use crate::panels;
use crate::window::refresh_now;
use crate::{access, get};
use naui_windows::Canvas;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::PasswordBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextChangedEventHandler;
use naui_winui3::Microsoft::UI::Xaml::{FocusState, RoutedEventHandler};
use sweepersim_gui_shared::layers::Layer;
use sweepersim_gui_shared::shortcuts::Command;
use windows::Foundation::TypedEventHandler;
use windows_core::{Interface, Result};

/// The keyboard: the UART0 field and the window's shortcuts.
pub(crate) fn connect_keys(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::{Input::KeyEventHandler, UIElement, Visibility};
    // A bubbled key leaves text fields and focused controls in charge of their input.
    get::<TextBox>(root, "Input")?.KeyDown(&KeyEventHandler::new(|_, args| {
        if let Some(key) = args.as_ref() {
            use windows::Win32::UI::Input::KeyboardAndMouse::VK_RETURN;
            if key.Key()?.0 == i32::from(VK_RETURN.0) && !key.KeyStatus()?.WasKeyDown {
                access(|s| s.click("Send"))?;
                refresh_now()?;
                key.SetHandled(true)?;
            }
        }
        Ok(())
    }))?;
    root.KeyDown(&KeyEventHandler::new(|_, args| {
        let Some(key) = args.as_ref() else {
            return Ok(());
        };
        use windows::Win32::UI::Input::KeyboardAndMouse::{
            GetKeyState, VIRTUAL_KEY, VK_CONTROL, VK_ESCAPE, VK_MENU, VK_SHIFT,
        };
        // SAFETY: reads the state of a key; no pointer.
        let held = |key: VIRTUAL_KEY| unsafe { GetKeyState(key.0 as i32) } < 0;
        let vk = key.Key()?.0 as u16;
        if vk == VK_ESCAPE.0 && !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? == Visibility::Visible {
                    let confirmation = get::<UIElement>(&s.root, "ConfirmRemoval")?.Visibility()?
                        == Visibility::Visible;
                    s.click(if confirmation { "Keep" } else { "Cancel" })?;
                    key.SetHandled(true)?;
                }
                Ok(())
            })?;
            return refresh_now();
        }
        let pressed = key_name(vk).and_then(|name| {
            Command::of_press(&name, held(VK_CONTROL), held(VK_SHIFT), held(VK_MENU))
        });
        let Some(pressed) = pressed else {
            return Ok(());
        };
        let source = key.OriginalSource()?;
        // Space is typed or presses what has the focus before it runs or pauses,
        // and the step key moves the cursor of a text field.
        if pressed == Command::RunPause && wants_space(&source)
            || pressed == Command::Step && source.cast::<TextBox>().is_ok()
        {
            return Ok(());
        }
        if !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? != Visibility::Visible {
                    let Some(button) = button_of(pressed, s.view) else {
                        return Ok(());
                    };
                    // A step is not offered in every run.
                    if pressed == Command::Step && !get::<Control>(&s.root, button)?.IsEnabled()? {
                        return Ok(());
                    }
                    s.click(button)?;
                    key.SetHandled(true)?;
                    // The focus may have been on the page that left.
                    if panels::VIEWS.contains(&button) {
                        get::<Control>(&s.root, "Play")?.Focus(FocusState::Programmatic)?;
                    }
                }
                Ok(())
            })?;
            refresh_now()?;
        }
        Ok(())
    }))?;
    Ok(())
}

/// The shortcuts' name of a key.
fn key_name(vk: u16) -> Option<String> {
    use windows::Win32::UI::Input::KeyboardAndMouse::{
        VK_ADD, VK_NUMPAD0, VK_OEM_COMMA, VK_OEM_MINUS, VK_OEM_PERIOD, VK_OEM_PLUS, VK_RIGHT,
        VK_SPACE, VK_SUBTRACT,
    };
    let named = [
        (VK_SPACE, "space"),
        (VK_RIGHT, "right"),
        (VK_OEM_PERIOD, "period"),
        (VK_OEM_COMMA, "comma"),
        (VK_OEM_PLUS, "plus"),
        (VK_ADD, "numpad_plus"),
        (VK_OEM_MINUS, "minus"),
        (VK_SUBTRACT, "numpad_minus"),
        (VK_NUMPAD0, "numpad_0"),
    ];
    if let Some((_, name)) = named.iter().find(|(key, _)| key.0 == vk) {
        return Some((*name).to_owned());
    }
    // The codes of the digits and letters are their characters.
    let c = char::from(u8::try_from(vk).ok()?);
    c.is_ascii_alphanumeric()
        .then(|| c.to_ascii_lowercase().to_string())
}

/// The button that a shortcut presses. The others have an accelerator in the
/// markup, and zoom is that of the screen in front, where it has one.
fn button_of(command: Command, view: usize) -> Option<&'static str> {
    let zoom = |scene, model| match view {
        0 => Some(scene),
        panels::MODEL => Some(model),
        _ => None,
    };
    Some(match command {
        Command::RunPause => "Play",
        Command::Step => "Step",
        Command::Stop => "Stop",
        Command::Simulation => panels::VIEWS[0],
        Command::McuFocus => panels::VIEWS[1],
        Command::Model => panels::VIEWS[panels::MODEL],
        Command::Physics => panels::VIEWS[panels::PHYSICS],
        Command::OpenScene => "OpenFile",
        Command::SessionSettings => "Settings",
        Command::AnalyzerWindow => "AnalyzerWindow",
        Command::ZoomIn => return zoom("Plus", "ModelPlus"),
        Command::ZoomOut => return zoom("Minus", "ModelMinus"),
        Command::ZoomFit => return zoom("FitScene", "Fit"),
        _ => return None,
    })
}

/// Text fields, buttons and pickers use Space themselves.
fn wants_space(source: &windows_core::IInspectable) -> bool {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::{ButtonBase, Selector};
    source.cast::<TextBox>().is_ok()
        || source.cast::<ButtonBase>().is_ok()
        || source.cast::<Selector>().is_ok()
}

/// Every button sends its name to the screen.
pub(crate) fn connect_buttons(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ButtonBase;
    for name in [
        "Settings",
        "Cancel",
        "LoadBoard",
        "Back",
        "Keep",
        "RemovePreset",
        "SaveBoard",
        "Forget",
        "Apply",
        "InspectWindow",
        "AnalyzerWindow",
        "PickScene",
        "PickRobot",
        "PickWhole",
        "PickMcu",
        "PickNav",
        "PickFlash",
        "PickBoot",
        "PickKernel",
        "PickLinuxImage",
        "PickRecord",
        "ExportScan",
        "ExportEvents",
        "Previous",
        "Next",
        "LinuxFollow",
        "McuFollow",
        "LogFile",
        "Minus",
        "Plus",
        "Options",
        "CloseOptions",
        "CompareOpen",
        "CompareClose",
        "CollapseMap",
        "MapWindow",
        "LidarScope",
        "TurnLeft",
        "TurnRight",
        "OpenScene",
        "Viewer",
        "Guide",
        "Notices",
        "StandingOpen",
        "StandingRobot",
        "BackWhole",
        "BackMcu",
        "BackNav",
        "BackFlash",
        "BackBoot",
        "BackKernel",
        "BackLinuxImage",
        "FullCpu",
        "FitScene",
        "Send",
        "Live",
        "PlotLive",
        "Drive",
        "Brake",
        "Pose",
        "Place",
        "DismissPose",
        "UntilReply",
        "UntilImu",
        "Play",
        "Stop",
        "Restart",
        "Step",
        "KeyStart",
        "KeyDock",
        "KeySpot",
        "PartBin",
        "PartCloth",
        "PartTank",
        "Top",
        "Under",
        "Fit",
        "Label",
        "ModelInspect",
        "RotateLeft",
        "RotateRight",
        "TiltUp",
        "TiltDown",
        "ModelMinus",
        "ModelPlus",
    ] {
        get::<ButtonBase>(root, name)?.Click(&RoutedEventHandler::new(move |_, _| {
            access(|s| s.click(name))?;
            refresh_now()
        }))?;
    }
    Ok(())
}

/// Every switch, picker and slider the panels follow shows its effect at once.
pub(crate) fn connect_choices(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::ButtonBase;
    use naui_winui3::Microsoft::UI::Xaml::Controls::{
        NavigationView, NavigationViewSelectionChangedEventArgs,
    };
    for name in Layer::all().map(Layer::key).chain([
        "SidebarToggle",
        "Iso",
        "Overhead",
        "Follow",
        "MainRoll",
        "SideRoll",
        "SlowRoll",
        "LogicTab",
        "BytesTab",
        "McuDomain",
        "LinuxDomain",
        "WholeRobot",
        "MapSaving",
        "LibraryBoard",
    ]) {
        get::<ButtonBase>(root, name)?.Click(&RoutedEventHandler::new(|_, _| refresh_now()))?;
    }
    connect_speed(root)?;
    for name in [
        "Bus",
        "Models",
        "MapMode",
        "DockPage",
        "Span",
        "House",
        "Robot",
        "McuKind",
        "ApKind",
        "CpuEngine",
        "Power",
        "PlotSpan",
        "Channel",
        "Appearance",
    ] {
        connect_picker(root, name)?;
    }
    for name in ["Seek", "Review"] {
        connect_slider(root, name)?;
    }
    // What the settings page says of a file follows what is typed.
    for name in [
        "ScenePath",
        "WholePath",
        "McuPath",
        "NavPath",
        "FlashPath",
        "BootPath",
        "KernelPath",
        "LinuxImagePath",
        "RecordPath",
    ] {
        get::<TextBox>(root, name)?
            .TextChanged(&TextChangedEventHandler::new(|_, _| refresh_now()))?;
    }
    get::<PasswordBox>(root, "ChipId")?.PasswordChanged(&RoutedEventHandler::new(|_, _| {
        access(|s| s.chip_id_typed())?;
        refresh_now()
    }))?;
    get::<NavigationView>(root, "Nav")?.SelectionChanged(&TypedEventHandler::<
        NavigationView,
        NavigationViewSelectionChangedEventArgs,
    >::new(|_, _| refresh_now()))?;
    Ok(())
}

/// The speed the reader picks holds for this run and those that follow. A box
/// set while the screen is shown needs nothing back.
fn connect_speed(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::Selector;
    use naui_winui3::Microsoft::UI::Xaml::Controls::SelectionChangedEventHandler;
    get::<Selector>(root, "Speed")?.SelectionChanged(&SelectionChangedEventHandler::new(
        |_, _| {
            access(|s| {
                // Where the run takes no speed the box shows 1×, not a choice.
                if s.sim.controls.pace {
                    let index = s.pick("Speed")?;
                    s.host.set_speed(index, Some(&mut s.sim));
                }
                Ok(())
            })?;
            refresh_now()
        },
    ))?;
    Ok(())
}

pub(crate) fn connect_picker(root: &Grid, name: &str) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::Selector;
    use naui_winui3::Microsoft::UI::Xaml::Controls::SelectionChangedEventHandler;
    get::<Selector>(root, name)?
        .SelectionChanged(&SelectionChangedEventHandler::new(|_, _| refresh_now()))?;
    Ok(())
}

pub(crate) fn connect_slider(root: &Grid, name: &str) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::Controls::Primitives::{
        RangeBase, RangeBaseValueChangedEventHandler,
    };
    get::<RangeBase>(root, name)?.ValueChanged(&RangeBaseValueChangedEventHandler::new(
        |_, _| refresh_now(),
    ))?;
    Ok(())
}

/// Drawing, dragging and the wheel on the main canvas.
pub(crate) fn connect_pointer(canvas: &Canvas) {
    canvas.on_draw(|p| {
        let _ = access(|s| {
            s.draw(p);
            Ok(())
        });
    });
    canvas.on_pointer(|e| {
        use naui_core::PointerPhase;
        let _ = access(|s| {
            match e.phase {
                PointerPhase::Down => s.drag = Some(e.point),
                PointerPhase::Move if s.drag.is_some() => {
                    let old = s.drag.replace(e.point).unwrap();
                    if s.view == panels::MODEL {
                        s.stage.camera.orbit(e.point.x - old.x, e.point.y - old.y);
                    } else if s.view == panels::SIM {
                        s.scene_view.pan.0 += e.point.x - old.x;
                        s.scene_view.pan.1 += e.point.y - old.y;
                    }
                }
                _ => s.drag = None,
            }
            Ok(())
        });
    });
    canvas.on_wheel(|e| {
        let _ = access(|s| {
            let scale = if e.wheel_y < 0. { 1.12 } else { 1. / 1.12 };
            if s.view == panels::MODEL {
                s.stage.camera.scale(scale);
            } else if s.view == panels::SIM {
                s.scene_view.zoom = sweepersim_gui_shared::choices::zoom(s.scene_view.zoom * scale);
            }
            Ok(())
        });
        naui_core::EventResponse::Handled
    });
}
