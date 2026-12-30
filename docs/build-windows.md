# Build on Windows x64

The app is in `gui/WinUI3` (Rust, WinUI 3, Direct3D 11 with a WARP fallback).

## Prerequisites

- Rust for `x86_64-pc-windows-msvc`, through [rustup](https://rustup.rs): it takes the version in [`rust-toolchain.toml`](../rust-toolchain.toml).
- Visual Studio 2022 Build Tools (17.x) with the x64 C++ tools, a Windows SDK and CMake. A newer Visual Studio alone is not enough: the script looks for 17.x.
- Git, used to patch Unicorn.
- A .NET SDK, only to build the MSI (CI uses .NET 10; WiX 5.0.2 comes from NuGet).
- Network access for the first build: Cargo crates, the Windows App SDK parts, the Unicorn 2.1.4 source and the WiX packages.

## Build

Run from the checkout in PowerShell:

```powershell
.\tools\build-windows.ps1 -Run
```

If Windows refuses to run local scripts, start it as
`powershell -ExecutionPolicy Bypass -File .\tools\build-windows.ps1 -Run`.

| Switch | Effect |
| --- | --- |
| `-Run` | Start the app after the build |
| `-Test` | Run the checks below |
| `-Extended` | Like `-Test`, with the tests of the whole Rust workspace |
| `-Package` | Build the MSI |
| `-Offline` | Use only what an earlier build downloaded |
| `-UiOnly` | Rebuild only the app, the engine in it; reuses the firmware examples and worker in `target\release` and the Unicorn libraries in `.work\unicorn\win-x64` |

The app is `target\winui\SweeperSim.exe`. A first build with `-Test` takes about 10 minutes and 3 GB of disk. The build uses one Cargo job. `-UiOnly` after a change between the engine and the worker or the example libraries gives a mismatched app: build without it.

## Package

`-Package` writes `SweeperSim-X.Y.Z-win-x64.msi` (the version in [`VERSION`](../VERSION)) and its `.sha256` to `target\dist\rust`. The MSI:

- installs for the current user in `%LOCALAPPDATA%\Programs\SweeperSim`;
- requires 64-bit Windows 10 build 19041 or newer;
- contains the app, the default house, the robot models, the demo libraries, the telemetry viewer, the worker, its sources and the licences (see [NOTICE](../NOTICE));
- is not signed.

## Test

`-Test` needs a desktop session: it opens real windows. It runs a three-second headless run, the worker and shared-code tests and three probes of the app:

| Probe | What it drives |
| --- | --- |
| `--self-test` | The native example: movement, pause and stop, the three screens, detached windows, settings, recording |
| `--bench-test` | A small STM32 program: single steps, placement, drive and brake |
| `--echo-test` | An STM32 program and a UART echo program on the emulated R16: both consoles, recording, Unicorn stays out of the app process |

To check an installer on an account with no SweeperSim installed (it installs, runs the three probes and uninstalls; `-PreviousMsi` also tests the upgrade):

```powershell
.\tools\package\windows\test-msi.ps1 -Msi "target\dist\rust\SweeperSim-$(Get-Content VERSION)-win-x64.msi"
```

The `--board-test` probe needs your own images. Set `SWEEPERSIM_BOARD_TEST_PROFILE` to a saved preset file and `SWEEPERSIM_BOARD_TEST_OUTPUT` to a new recording path.
