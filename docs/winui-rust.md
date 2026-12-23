# Rust desktop for Windows x64

The native implementation lives in `Desktop.WinUI`. It loads WinUI 3 XAML
from an embedded resource. Rust uses Windows Runtime bindings from
`windows` and `naui-winui3`. The latter projects the Windows App SDK types.
`naui-windows` provides application startup, window management and the
drawing surface. The in-process Direct3D 11 renderer in
`Desktop.WinUI/src/gpu.rs` uses windows-rs and the embedded `stage.hlsl`
shader. It uses hardware when available and WARP as a fallback.

`Desktop.Shared` handles session lifecycle, recordings, model assets, command
and channel state, camera framing and presentation data for both Rust clients.
The shared runtime decodes the live stream, processes event history and CSV,
and supplies the POSE trail. Both clients use the same event mask.
`sim-core` supplies the runtime, physics history, joints, floor deformation,
brush coverage, SLAM, reference scan and telemetry parsing. The ARM worker is
the only process that loads Unicorn. The desktop executable uses the runtime
in-process and needs no separately installed .NET desktop runtime.

## Build from PowerShell

Use stable x64 Rust for MSVC, VS 2022 Build Tools with the Windows SDK, C++
and CMake. Install the .NET 10 SDK for WiX 5.0.2 to generate an MSI. A first online build downloads pinned crates and the Windows App SDK
components. Allow enough memory for one Rust compiler. The script runs a
single Cargo job. Keep a second toolchain or emulator idle on small hosts.

```powershell
.\tools\build-winui-rust.ps1 -Test
.\tools\build-winui-rust.ps1 -Offline -UiOnly -Run
.\tools\build-winui-rust.ps1 -Offline -Test -Package -PackageVersion 0.1.5
```

`-UiOnly` reuses a matching runtime, example firmware and worker in
`target/release`, and the private worker libraries
in `.work/r16/win-x64`. Rebuild them after changing the ABI. Source-tree runs
use `target/winui/SweeperSim.exe`. The MSI is staged separately under
`target/dist/rust` and includes the public example, canonical scene assets,
the SDK runtime, worker libraries and notices. Local paths, profiles, test
recordings and firmware images are excluded. `tools/build-windows.ps1` calls the same Rust build. The installer retains
the product family for upgrades from previous versions. Use `-Extended` for
workspace tests in addition to the desktop probes.

## Tests

`-Test` launches real WinUI windows using the public example, an STM32
test program and an ARM UART echo program. The native test checks the
ten repeated preview selections, rendered frames for three models, the label,
the dock, floor geometry at two resolutions, separate panels, settings, movement, pause, resume, stop and the TLM1 index.
The bench exercises 1 ms and 1 µs single steps, scene placement,
drive and brake acknowledgments. The echo test checks
USART1, UART0, pause, resume, the TLM2 index and that Unicorn stays out of
the UI process. The probes run independently with `--self-test`,
`--bench-test` and `--echo-test`.

Use Space for run/pause, F10 to step, Ctrl+. to stop, Ctrl+R to restart,
Ctrl+O for session settings and Ctrl+1 through Ctrl+3 for the workspaces.
Controls such as text inputs handle their own keys first. The inspector
moves below the scene in a narrow window. Use the dock selector to switch
between consoles and the analyzer, or hide the dock. **Scan CSV** exports
the current scan. The analyzer exports the selected channels up to its cursor.

Use Ctrl+Shift+I for a separate inspector and Ctrl+Shift+L for a separate
analyzer. Each has its own cursor. Both share the running session and close
with the main window. The desktop executable uses the Windows GUI subsystem.
The two serial consoles are inside the application.

Full parity with the other desktops remains under review. Keyboard and
accessibility coverage, scaling, and Windows 11 require further checks.
The installer is unsigned. Validate installation and upgrade on a separate
test profile before using this build as the default Windows client.

## Drive profiles

The S50 native profile uses separate MCU and navigation roles, which can use the same local `sweepersim_fw_s50.dll`. `-Test` verifies the built firmware binaries and runs the WinUI probes.

The optional `--board-test` is separate from all synthetic tests. It requires a local board settings file named by `SWEEPERSIM_BOARD_TEST_PROFILE` and a new recording path in `SWEEPERSIM_BOARD_TEST_OUTPUT`. It exercises a 3D room and live board, checks both compasses and does not capture the desktop.

## Reviewing the layout

The robot button and NavigationView settings entry open the session form.
The top bar controls the session. The title shows state, time and tick.
Ctrl+1, Ctrl+2 and Ctrl+3 select Simulation, MCU Focus and Mechanics.
In settings, choose a preset and press **Load** to review its paths. Press
**Start session** to replace the current session. **Back**, **Cancel** or
Esc return without applying the form. Removing a saved preset requires
confirmation and leaves the board files intact.

In Simulation, use **Layers** for the trail, LiDAR rays, contacts, zones
and brush coverage. Open the three-dot menu for the map mode, follow
camera, rotation and scan export. Enter sends a UART0 command. The timeline starts at 20 ms.
The MCU and Linux checkboxes are independent. In Mechanics select a different
model to enable its preview brushes and slow playback.

Use `SweeperSim.exe --preview` to open a running public example for a visual
check. Add `--settings` or `--focus` to select the view and `--dark` for dark mode. Close
the preview window to stop the session. The preview does not load a saved
board. See [shared Rust presentation](desktop-views.md) for the rendering
boundary, evidence and outstanding acceptance checks.
