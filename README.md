![SweeperSim by IoT Liberator · Real firmware. Simulated house.](docs/images/sweepersim-banner.svg)

[![License · Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-5B3560?style=flat-square)](LICENSE)
[![Sponsor d3vi1](https://img.shields.io/badge/%E2%99%A5_Sponsor-d3vi1-D8452F?style=flat-square)](https://github.com/sponsors/d3vi1)
[![Discussions](https://img.shields.io/badge/Ask_a_question-Discussions-7A2450?style=flat-square)](https://github.com/IoT-Liberator/SweeperSim/discussions)

**Develop, observe and test robot-vacuum firmware without a robot on the floor.** SweeperSim runs a robot vacuum's MCU firmware, and with a prepared image its Linux system, in step against a simulated house with physics, a lidar and the robot's sensors. It is for firmware developers, reverse engineers and anyone who wants to test changes to a robot before they reach the hardware.

**You bring the firmware.** The repository contains no vendor firmware. The demo runs open example controllers. See [Use your own firmware](#use-your-own-firmware).

## What it does

- Drives a robot through a simulated house: physics, bumper, cliff sensors, wheel encoders, IMU and lidar come from the robot's model.
- Runs open example firmware natively, with no emulator and no vendor image.
- Includes [a complete demo firmware](examples/sweep-s50/) that maps, cleans room by room, returns to its dock and charges, with its own test client.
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

```sh
git clone https://github.com/IoT-Liberator/SweeperSim.git
cd SweeperSim
```

The demo uses the default house in [`scenes/default`](scenes/default/) and the example controllers in [`firmware/`](firmware/). It needs no image from any robot. The first build downloads Rust crates and the Unicorn source archive and takes several minutes.

### macOS (Apple silicon, macOS 26 or later)

Install Xcode, then `brew install rust xcodegen cmake ninja pkg-config`.

```sh
tools/build-macos.sh
open dist/SweeperSim.app
```

Choose **Run**, then press **A · Start / Clean**.

To run the same demo without the window:

```sh
source ./env.sh
cargo build --release --locked -p sweepersim-engine --lib --bin sweepersim
cargo build --release --locked --manifest-path firmware/Cargo.toml -p sweepersim-fw-s50 --lib
fw=target/release/libsweepersim_fw_s50.dylib
target/release/sweepersim run --scene scenes/default/house.json \
  --mcu-library "$fw" --navigation-library "$fw" \
  --for 20s --press-start-at 200ms --pace max --output demo.ndjson
```

The last line of `demo.ndjson` is the run's summary. The same run works on Linux with `libsweepersim_fw_s50.so` and on Windows with `target\release\sweepersim.exe` and `sweepersim_fw_s50.dll`.

### Windows x64

Follow [Build on Windows](docs/build-windows.md). A session is running when the app opens: press **A · Start / Clean**.

### Fedora x86_64

Follow [Build on Fedora](docs/build-fedora.md). The [user guide](docs/user-guide.md) describes all three apps.

## Use your own firmware

Dump images only from a device you own, and keep them outside the checkout. None are included, and none may be added. The [user guide](docs/user-guide.md#use-your-own-firmware-and-images) says how to give the apps your STM32 image, a prepared Linux directory or your own controller library.

To write a controller, start from one of these:

| Start from | For |
| --- | --- |
| [`examples/sweep-s50`](examples/sweep-s50/) | A complete cleaning robot on the firmware interface, with tests |
| [`examples/v2-firmware`](examples/v2-firmware/src/lib.rs) | The smallest version 2 library for both processors |
| [`examples/native-firmware`](examples/native-firmware/) | Version 1: wall following with the lidar |
| [`examples/dock-firmware`](examples/dock-firmware/src/lib.rs) | Finding the station and charging |
| [`firmware/`](firmware/README.md) | S50 controllers for the processor slots and for a real Linux |
| `firmware_template` in [MCP](docs/mcp.md) | A new crate of your own, written for you |

## Supported robots

| Robot | Native firmware libraries | Emulated MCU | Emulated Linux |
| --- | --- | --- | --- |
| Roborock S50 | Yes | Yes | Yes |
| Roborock S6 Pure | Yes | No | No |
| Xiaomi Mijia G1 | Yes | No | No |

Each robot has its own directory in [`robots/`](robots/README.md): description, meshes, processors and how to add one.

## How it works

The desktop app uses SwiftUI on macOS, WinUI 3 on Windows x64 and GTK4 with libadwaita on Fedora. The engine is written in Rust. [CortexSim](crates/cortexsim-core/UPSTREAM.md) runs the S50's Cortex-M3. Linux runs in the Unicorn ARM emulator, in a separate process. Rapier simulates the physics. The emulators and the physics advance on one virtual clock, so the same inputs give the same run on the same build and platform. Floating-point results can differ between platforms.

## Documentation

| To | Read |
| --- | --- |
| Use the apps | [User guide](docs/user-guide.md) |
| Write firmware | [Firmware interface](docs/firmware-interface.md), [examples](examples/sweep-s50/), [firmware builds](firmware/README.md) |
| Test with an MCP client | [MCP server](docs/mcp.md) |
| Boot your own Linux | [Linux boot](docs/linux-boot.md) |
| Describe a house or a robot | [Scene format](docs/scene-format.md), [physics models](docs/physics-models.md), [robots](robots/README.md) |
| Read recordings | [Telemetry](docs/telemetry.md) |
| Change the code | [Contributing](CONTRIBUTING.md), [module map](docs/architecture.md), [planned design](docs/design.md), [interface guidelines](docs/interface-guidelines.md) |

## Licensing

The application, engine, example firmware, models and scenes are Apache-2.0 ([LICENSE](LICENSE)). Some crates have other licences, and Unicorn with its worker process is GPL-2.0-only: it runs only as a separate process. [NOTICE](NOTICE) lists each part; see also [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt).

Roborock, Xiaomi, Allwinner, STM32 and other names are trademarks of their owners and are used only to describe hardware. SweeperSim is not affiliated with or endorsed by these companies.

## Contribute and sponsor

Read [CONTRIBUTING.md](CONTRIBUTING.md), the [code of conduct](CODE_OF_CONDUCT.md) and the [security policy](SECURITY.md). You can [report a problem](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose) or [join a discussion](https://github.com/IoT-Liberator/SweeperSim/discussions).

[**♡ Sponsor @d3vi1**](https://github.com/sponsors/d3vi1) to help fund test robots, new robot models and documentation.
