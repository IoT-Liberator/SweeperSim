// SPDX-License-Identifier: Apache-2.0
//! What the keyboard, the buttons and the pointer do.

use crate::panels;
use crate::{access, get};
use naui_windows::Canvas;
use naui_winui3::Microsoft::UI::Xaml::Controls::Grid;
use naui_winui3::Microsoft::UI::Xaml::Controls::TextBox;
use naui_winui3::Microsoft::UI::Xaml::RoutedEventHandler;
use windows_core::Result;

/// The keyboard: the UART0 field and the window's shortcuts.
pub(crate) fn connect_keys(root: &Grid) -> Result<()> {
    use naui_winui3::Microsoft::UI::Xaml::{Input::KeyEventHandler, UIElement, Visibility};
    // A bubbled key leaves text fields and focused controls in charge of their input.
    get::<TextBox>(root, "Input")?.KeyDown(&KeyEventHandler::new(|_, args| {
        if let Some(key) = args.as_ref() {
            if key.Key()?.0 == 13 && !key.KeyStatus()?.WasKeyDown {
                access(|s| s.click("Send"))?;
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
            GetKeyState, VK_CONTROL, VK_OEM_PERIOD, VK_SPACE,
        };
        let ctrl = unsafe { GetKeyState(VK_CONTROL.0 as i32) } < 0;
        let vk = key.Key()?.0 as u16;
        if vk == 27 && !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? == Visibility::Visible {
                    let confirmation = get::<UIElement>(&s.root, "ConfirmRemoval")?.Visibility()?
                        == Visibility::Visible;
                    s.click(if confirmation { "Keep" } else { "Cancel" })?;
                    key.SetHandled(true)?;
                }
                Ok(())
            })?;
            return Ok(());
        }
        let command = if ctrl && (49..=51).contains(&vk) {
            panels::VIEWS[(vk - 49) as usize]
        } else if vk == VK_SPACE.0 && !ctrl {
            "Play"
        } else if vk == VK_OEM_PERIOD.0 && ctrl {
            "Stop"
        } else {
            return Ok(());
        };
        if !key.Handled()? && !key.KeyStatus()?.WasKeyDown {
            access(|s| {
                if get::<UIElement>(&s.root, "Setup")?.Visibility()? != Visibility::Visible {
                    s.click(command)?;
                    key.SetHandled(true)?;
                }
                Ok(())
            })?;
        }
        Ok(())
    }))?;
    Ok(())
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
        "ScopeWindow",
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
        "Minus",
        "Plus",
        "Options",
        "CloseOptions",
        "CompareOpen",
        "CompareClose",
        "TurnLeft",
        "TurnRight",
        "OpenScene",
        "FullCpu",
        "MechInspector",
        "FitScene",
        "Send",
        "Live",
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
        "Start",
        "Home",
        "Spot",
        "Top",
        "Under",
        "Fit",
        "Label",
    ] {
        get::<ButtonBase>(root, name)?.Click(&RoutedEventHandler::new(move |_, _| {
            access(|s| s.click(name))
        }))?;
    }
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
                    if s.view == 2 {
                        s.stage.camera.orbit(e.point.x - old.x, e.point.y - old.y);
                    } else if s.view == 0 {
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
            if s.view == 2 {
                s.stage.camera.scale(scale);
            } else if s.view == 0 {
                s.scene_view.zoom = (s.scene_view.zoom * scale).clamp(0.25, 24.);
            }
            Ok(())
        });
        naui_core::EventResponse::Handled
    });
}
