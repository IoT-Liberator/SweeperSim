// SPDX-License-Identifier: Apache-2.0
//! What the keyboard, the buttons and the pointer do.

use crate::panels;
use crate::window::refresh_now;
use crate::{access, get};
use naui_windows::Canvas;
use naui_winui3::Microsoft::UI::Xaml::Controls::Control;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use naui_winui3::Microsoft::UI::Xaml::{FocusState, RoutedEventHandler};
use sweepersim_gui_shared::layers::Layer;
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
            GetKeyState, VK_1, VK_4, VK_CONTROL, VK_ESCAPE, VK_OEM_COMMA, VK_OEM_PERIOD, VK_SPACE,
        };
        let ctrl = unsafe { GetKeyState(VK_CONTROL.0 as i32) } < 0;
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
        let command = if ctrl && (VK_1.0..=VK_4.0).contains(&vk) {
            panels::VIEWS[usize::from(vk - VK_1.0)]
        } else if vk == VK_SPACE.0 && !ctrl {
            "Play"
        } else if vk == VK_OEM_PERIOD.0 && ctrl {
            "Stop"
        } else if vk == VK_OEM_COMMA.0 && ctrl {
            "Settings"
        } else if vk == u16::from(b'O') && ctrl {
            "OpenFile"
        } else {
            return Ok(());
        };
        // Space is typed or presses what has the focus before it runs or pauses.
        if command == "Play" && wants_space(&key.OriginalSource()?) {
            return Ok(());
        }
        if !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? != Visibility::Visible {
                    s.click(command)?;
                    key.SetHandled(true)?;
                    // The focus may have been on the page that left.
                    if panels::VIEWS.contains(&command) {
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
    for name in [
        "Speed",
        "Bus",
        "Models",
        "MapMode",
        "DockPage",
        "Span",
        "House",
        "Robot",
        "McuKind",
        "ApKind",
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
    get::<NavigationView>(root, "Nav")?.SelectionChanged(&TypedEventHandler::<
        NavigationView,
        NavigationViewSelectionChangedEventArgs,
    >::new(|_, _| refresh_now()))?;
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
