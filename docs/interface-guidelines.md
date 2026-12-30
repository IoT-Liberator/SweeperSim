# Interface guidelines

Rules the three apps follow. What a user sees is described in the [user guide](user-guide.md).

## Where code goes

- macOS: `gui/SwiftUI`.
- Windows: `gui/WinUI3`. Fedora: `gui/GTK4`.
- Windows and Fedora share `gui/shared`: session, commands, derived texts and most 2D drawing. Put behaviour there, and keep widgets, gestures and windows in the front end.
- The Mac app runs on the same session through `gui/mac`, and asks it for the words of the robot column, the details window, MCU Focus, the status bar and the robot's map. Put behaviour and wording there, not in Swift.
- Use each platform's own controls, navigation, materials and dialogs.

## Screens and layout

Every app has **Simulation**, **MCU Focus**, **3D Model** and **Physics**, and session settings. A running session continues when you change screen or open the settings.

| | macOS | Windows | Fedora |
| --- | --- | --- | --- |
| Screen switch | Segmented control in the toolbar | `NavigationView` | `AdwViewSwitcher` |
| Session settings | Sheet | Page over the window | Dialog |
| Side column, on every screen but MCU Focus (joint values on 3D Model and Physics) | Inspector | Sidebar | Overlay sidebar |
| Consoles and analyzer (no analyzer where the run has none) | Dock, height adjustable | Dock of fixed height; in a small window it can be hidden | Resizable pane |
| Narrow window | Window at least 1100 × 700. The dock becomes tabs when it is under 880 wide or 190 high | Window at least 1100 × 700, less on a smaller screen. Below 1110 wide the sidebar moves under the scene; dock becomes pages, also below 735 high | Window at least 790 × 640. Below 1090 wide the sidebar folds, the switcher moves to the bottom and the dock becomes tabs |

## Values and states

- Never show a stale or invented value. Use "no signal" or "not modelled" (macOS), or "—" (Windows, Fedora).
- A control the engine cannot serve is disabled. On macOS its tooltip says why.
- An unrecorded span of MCU transfers is shown as a gap, and totals that span it are lower bounds or omitted.
- Starting a new session is explicit. Removing a saved preset asks first and leaves the files.

## Colours and fonts

- Controls, backgrounds, text and accent come from the platform: system colours and Liquid Glass on macOS, theme resources and Mica on Windows, libadwaita styles on Fedora.
- Light and dark follow the system. Fedora can force either.
- macOS adds three meaning colours (success, alert, Linux domain); the MCU domain uses the accent. They are in `gui/SwiftUI/panels/Chrome.swift`.
- Drawings shared by Windows and Fedora use the named colours in `gui/shared/src/drawing/ink.rs`, with a light and a dark value each. A test requires 4.5:1 for text colours and 3:1 for graphic colours on the data backgrounds. Add a colour there, not in a front end.
- Fonts are the system's: monospaced system font for values and consoles on macOS, Cascadia Mono with Consolas as fallback on Windows, Adwaita on Fedora.
- A toggle's state must be visible without colour (a check mark or the native control).

## Text

The interface is English. Every text of the three apps, and of the engine's refusals, is in `gui/strings/en.toml`; `crates/strings` turns it into each platform's form, and its tests fail on text written in the code.

## Accessibility that exists

| | What is done |
| --- | --- |
| macOS | Labels and values on the scene, telemetry tiles, sensor callouts, analyzer channels and diagram nodes; decorative drawings hidden; adjustable dock divider; "out of sync" is announced; sync state has a symbol as well as a colour; keyboard control of the physics timeline; buttons for orbit and zoom on 3D Model |
| Windows | Automation names on controls and drawing surfaces; a spoken sensor summary; access keys on the command bar; settings messages are a polite live region |
| Fedora | Accessible labels on drawing areas; a spoken sensor summary; tooltips; the 3D view takes arrows, `+`, `-` and Home; Escape closes the 3D Model selector |

What is missing is in [known limits](known-limits.md#apps).

## Keyboard shortcuts

The keys of the commands of the three apps are in [`gui/shared/data/shortcuts.json`](../gui/shared/data/shortcuts.json); no app names one in its code.

| Action | macOS | Windows and Fedora |
| --- | --- | --- |
| Run, pause, resume | Space | Space |
| Step | ⌘→ | Ctrl+Right |
| Stop | ⌘. | Ctrl+. |
| Reset: restart the session | ⌘R | Ctrl+R |
| Simulation, MCU Focus, 3D Model, Physics | ⌘1, ⌘2, ⌘3, ⌘4 | Ctrl+1, Ctrl+2, Ctrl+3, Ctrl+4 |
| Zoom the scene or the 3D model in, out, to fit | ⌘+, ⌘−, ⌘0 | Ctrl+plus, Ctrl+minus, Ctrl+0 |
| Open scene | ⌘O (while stopped) | Ctrl+O (restarts the session) |
| Session settings | ⇧⌘, | Ctrl+, |
| Show or hide the robot column | ⌥⌘I | Ctrl+I |
| Inspector window | ⇧⌘I | Ctrl+Shift+I |
| Analyzer window, for a robot with an analyzer | ⇧⌘L | Ctrl+Shift+L |
| The robot's keys A, B, C | ⌥⌘A, ⌥⌘B, ⌥⌘C | Alt+A, Alt+B, Alt+C |

Ctrl+plus is also the unshifted `=` key and the plus of the number pad. Zoom does nothing on MCU Focus and Physics.

While text is typed, Space and the step key belong to the field. A focused control handles its keys first; on Fedora the step key goes ahead of every control but a text field or a slider.

Each system adds its own:

| App | Keys | Action |
| --- | --- | --- |
| macOS | ⌘, | App settings |
| macOS | ⌘W | Close the window, which quits the app |
| macOS | ⌘Q, ⌘H | Quit, hide the app |
| macOS | Return, Esc | Confirm or close a sheet |
| macOS | ←, →, Return, Esc | Focused physics timeline: step, pin, leave |
| Windows | Alt+V | Speed |
| Windows | Enter | Send the UART0 command |
| Windows | Esc | Leave settings without applying |
| Windows | Alt+F4 | Close the window, which quits the app (provided by Windows) |
| Fedora | F10 | Main menu |
| Fedora | Ctrl+? | Shortcut list |
| Fedora | Ctrl+Q | Quit |

The Windows app lists its shortcuts in its settings, the Fedora app under Ctrl+?.

## Check a UI change

- Look at it in light and dark, in a wide and in a narrow window.
- Reach it with the keyboard. Give each icon-only or drawn control a tooltip and an accessible name.
- Check the states: nothing running, running, paused, stopped, MCU bench, firmware libraries, emulated board.
- A new or changed shortcut: change `shortcuts.json`, check it does not fire while typing, and update the table above.
- Change a text or a feature in all three apps, or say in the pull request which app differs.
- Run the checks: macOS in [CONTRIBUTING](../CONTRIBUTING.md), [Windows](build-windows.md#test), [Fedora](build-fedora.md#test).
