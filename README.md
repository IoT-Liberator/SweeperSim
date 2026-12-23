![SweeperSim by IoT Liberator · Real firmware. Simulated house.](docs/images/sweepersim-banner.svg)

[![License · Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-5B3560?style=flat-square)](LICENSE)
[![Sponsor d3vi1](https://img.shields.io/badge/%E2%99%A5_Sponsor-d3vi1-D8452F?style=flat-square)](https://github.com/sponsors/d3vi1)
[![Discussions](https://img.shields.io/badge/Ask_a_question-Discussions-7A2450?style=flat-square)](https://github.com/IoT-Liberator/SweeperSim/discussions)

**Develop, observe and test robot-vacuum firmware without a robot on the floor.** SweeperSim runs a robot vacuum's MCU firmware, and with a prepared image its Linux system, in step against a simulated house with physics, a lidar and the robot's sensors. It is for firmware developers, reverse engineers and anyone who wants to test changes to a robot before they reach the hardware.

**You bring the firmware.** The repository contains no vendor firmware. The demo runs open example controllers. See [Use your own firmware](#use-your-own-firmware).

## What it does

- Drives a robot through a simulated house: physics, bumper, cliff sensors, wheel encoders, IMU and lidar come from the robot's model.
- Runs open example firmware natively, with no emulator and no vendor image.
- Includes [a complete demo firmware](examples/sweep/) that maps, cleans room by room, returns to its dock and charges, with its own test client.
- Boots [a stock Linux kernel](examples/linux-allwinner-r16/) on the emulated Allwinner R16.
- Gives firmware developers and agents a test bench over [MCP](docs/mcp.md) and [a software-in-the-loop interface](docs/firmware-interface.md).
- Runs your own STM32F103 firmware on an emulated Cortex-M3, and with a prepared Linux directory the Allwinner R16 beside it.
- Shows the MCU's UART, SPI and GPIO traffic, lets you press the robot's buttons, pause and step.
- Records runs as [telemetry](docs/telemetry.md) you can open in a browser or export.

## What it does not do

- It contains no vendor firmware and no tool to dump it from a robot.
- It does not include the tool that prepares a vendor Linux system for emulation. Without your own prepared directory, or a flash image given to the command line or MCP (`--flash`), the Allwinner R16 is not emulated.
- It does not connect to, flash or control a real robot.
- It is not a calibrated model. Many physical values in `robots/` are estimates and are marked as such in the files.
- It is not a sandbox for untrusted firmware or plugins. See [SECURITY.md](SECURITY.md).

## Quick start

The demo uses the default house in [`scenes/default`](scenes/default/) and the example controllers in [`firmware/`](firmware/). It needs no image from any robot. The first build downloads Rust crates and the Unicorn source archive and takes several minutes.

### macOS (Apple silicon, macOS 26 or later)

Install Xcode, then `brew install rust xcodegen cmake ninja pkg-config`.

```sh
tools/build-macos.sh
open dist/SweeperSim.app
```

Press **A · Start / Clean**.

To run the same demo without the window:

```sh
source ./env.sh
cargo build --release --locked -p sim-core --lib --bin sweepersim
cargo build --release --locked --manifest-path firmware/Cargo.toml -p sweepersim-fw-s50 --lib
fw=target/release/libsweepersim_fw_s50.dylib
target/release/sweepersim run --scene scenes/default/house.json \
  --mcu-library "$fw" --navigation-library "$fw" \
  --for 20s --press-start-at 200ms --pace max --output demo.ndjson
```

The last line of `demo.ndjson` is the run's summary.

### Windows x64

Install the prerequisites in the [Windows build guide](docs/winui-rust.md), then in PowerShell run `./tools/build-windows.ps1 -Run` and press **A · Start / Clean**.

### Fedora x86_64

Install the packages in the [GTK4 guide](docs/gtk.md), then run `bash tools/build-linux.sh --native-only --run`.

## Use your own firmware

Dump images only from a device you own, and keep them outside the checkout. None are included, and none may be added.

- **STM32F103 flash image of an S50.** In the macOS app, open **Session settings** (the robot name in the window title), set **MCU · STM32F103 (Cortex-M3)** to **Emulated Cortex-M3, from a flash image** and browse to your image. Set **Linux processor · Allwinner R16 (Cortex-A7)** to **Native navigation library**, which keeps the bundled Allwinner R16 example, or to **Not simulated (MCU bench)**. Then choose **Start session**. With the last choice the window runs the STM32 alone and opens **MCU Focus**: registers, peripherals, Step, Reset, Next reply and Next IMU; the drive setpoints and the starting pose are in the inspector on the Simulation page. Without the window, `sweepersim-bench --firmware FILE` runs it on the MCU bench (`cargo run --release -p sim-core --bin sweepersim-bench -- --help`).
- **Linux on the Allwinner R16 too.** Set `SWEEPERSIM_FIRMWARE` to your MCU image and `SWEEPERSIM_LINUX_DIR` to a prepared directory that holds `Image`, `params`, `fex.bin`, `flat.cpio` and `app/start`, then build. The paths are recorded in your local app bundle. The tool that prepares this directory is not part of this release.
- **Your own controller.** A native library that implements the [firmware interface](docs/firmware-interface.md) replaces the demo. Start from [`examples/sweep`](examples/sweep/) or the minimal [`examples/v2-firmware`](examples/v2-firmware/).
- **Your own Linux.** [`examples/linux-allwinner-r16`](examples/linux-allwinner-r16/) builds a mainline kernel and a one-program user space for the emulated Allwinner R16. SweeperSim ships neither.

## Supported robots

| Robot | MCU | Application processor | Status |
| --- | --- | --- | --- |
| Roborock S50 | STM32F103 (Cortex-M3) | Allwinner R16 (Linux) | Emulated and demo |
| Roborock S6 Pure | STM32F103 | Allwinner R16 | Model and mesh only |
| Xiaomi Mi Robot Vacuum-Mop Essential | ESP32 | AM308S | Model and mesh only; planned |

Each robot has its own directory in [`robots/`](robots/README.md): the SDF description, the meshes and, for the S50, the dock description. See [Adding a robot](CONTRIBUTING.md#adding-a-robot).

## How it works

The desktop app uses SwiftUI on macOS, WinUI 3 on Windows x64 and GTK4 with libadwaita on Fedora. The engine is written in Rust. [CortexSim](docs/cortexsim.md) runs the S50's Cortex-M3. Linux runs in the Unicorn ARM emulator, in a separate process. Rapier simulates the physics. The emulators and the physics advance on one virtual clock, so the same inputs give the same run on the same build and platform. Floating-point results can differ between platforms.

The interface is specified in [`docs/ui-spec/`](docs/ui-spec/README.md).

More detail: the [module map](docs/architecture.md), [brush and fan dynamics](docs/cleaning-drives.md), [the S50 panel and diagnostic input](docs/panel-service.md) and [the common Mechanics pose](docs/shared-mechanics.md).

## Licensing

| Part | Licence |
| --- | --- |
| Application, engine, example firmware, models and scenes | Apache-2.0 ([LICENSE](LICENSE)) |
| `crates/cortexsim-core` (MCU emulator, derived from work by `danish9661`) | MIT |
| `crates/sim-ipc-proto`, `crates/allwinner-r16`, `crates/rockchip-rk3308` | MIT OR Apache-2.0 |
| Unicorn 2.1.4, `unicorn-worker` and its shims in `tools/unicorn/shims` | GPL-2.0-only |

The GPL code runs only in the separate worker process, which the application talks to over shared memory and pipes. See [NOTICE](NOTICE) and [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt).

Roborock, Xiaomi, Allwinner, STM32 and other names are trademarks of their owners and are used only to describe hardware. SweeperSim is not affiliated with or endorsed by these companies.

## Contribute and sponsor

Read [CONTRIBUTING.md](CONTRIBUTING.md), the [code of conduct](CODE_OF_CONDUCT.md) and the [security policy](SECURITY.md). You can [report a problem](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose) or [join a discussion](https://github.com/IoT-Liberator/SweeperSim/discussions).

[**♡ Sponsor @d3vi1**](https://github.com/sponsors/d3vi1) to help fund test robots, new robot models and documentation.
