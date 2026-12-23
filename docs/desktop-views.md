# Rust desktop views

The Windows and GNOME clients use the same Rust presentation code. The original SwiftUI client, `gui/SwiftUI`, is a separate consumer of the runtime and canonical assets. The MSI ships the Rust WinUI 3 front end. The Flatpak ships the Rust GTK4 front end. Both offer a Layers menu with independent checkboxes and keep the session actions separate from preset management.

## Ownership

| Component | Responsibility |
| --- | --- |
| Simulator runtime | Simulation clock, physics history, joints, brush paths, floor deformation, SLAM, trace decoding, recording data, live POSE trail and scanner bins |
| gui/shared | Portable session and commands, bench response handling, current presentation state, inspection and history queries |
| gui/shared/src/dashboard.rs | Sensor and telemetry text, register and peripheral summaries, time and speed controls |
| gui/shared/src/diagrams.rs | SDF callouts, plan, trail and map projection, MCU signal diagram, analyzer and data palette |
| gui/shared/src/model.rs | Canonical indexed models, framing, articulated rig and independent preview controls |
| gui/GTK4 and gui/WinUI3 | Native windows, navigation, controls, gestures, accessibility properties and drawing adapters for Cairo/OpenGL and WinUI/Direct3D |

Both clients load the simulator in process. Only the Allwinner R16 worker loads Unicorn. The two clients use the same command methods and never write protocol strings to the engine. A preview of a different model has its own brush controls. A live model gets brush time from the runtime.

## Visual review

Compare the Simulation and MCU Focus windows in the two themes against the Windows and GNOME screens described in [the UI specification](ui-spec/README.md). The two workspaces keep the session running when switched. Mechanics remains available as a third page for the three robot and dock models and the history plots. Native widgets determine chrome and font metrics.

The public native example has a small room and no R16 firmware map, console or traffic. Its empty states and reduced channel list are intentional. The UART echo test uses a separate synthetic board session. The inspector only shows registers or peripheral values supplied by the active mode.

Both clients implement the optional peripheral highlighting, time review and hex/ASCII view. GTK uses split panes. WinUI uses a fixed dock with a page selector in small windows. The scene and map share a vector surface. The map inset has no independent collapse button. The title bar and command overflow on Windows use native behavior. The WinUI test preview supports both themes. GTK uses the system theme with a dark override available to the native test.

## Verification

- Run `cargo test --release --locked --offline --manifest-path gui/shared/Cargo.toml --lib` after building the matching runtime. The tests cover the SDF callout order and anchors, stream ordering and sweeps, event history and CSV, and data palette contrast.
- For each port run the native, STM32 bench and synthetic UART echo probes from [Windows](winui-rust.md) and [Fedora](gtk.md). The X11 pointer probe also opens the Mechanics selector and picks a model ten times.
- The palette check covers six foreground colors and three graphical colors against four data backgrounds in both modes. It checks logical RGB values. It cannot certify text rasterization, native controls, custom system colors or display calibration.
- Keep manual acceptance open for Windows 11 materials, the complete scale and high-contrast matrix, increased system text, keyboard and screen reader behavior, and final comparison against the boards. Custom vector labels use logical units and the sensor group has a combined accessible description. Individual vector elements are not native focus targets.
