![SweeperSim by IoT Liberator · Real firmware. Simulated house.](docs/images/sweepersim-banner.svg)

[![License · Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-5B3560?style=flat-square)](LICENSE)
[![Sponsor d3vi1](https://img.shields.io/badge/%E2%99%A5_Sponsor-d3vi1-D8452F?style=flat-square)](https://github.com/sponsors/d3vi1)
[![Discussions](https://img.shields.io/badge/Ask_a_question-Discussions-7A2450?style=flat-square)](https://github.com/IoT-Liberator/SweeperSim/discussions)

**Develop, observe and test robot-vacuum firmware without a robot on the floor.** SweeperSim is a robot vacuum simulator: firmware runs against simulated hardware in a simulated house with physics, a lidar and the robot's sensors. The firmware is your own, built for your computer, or a robot's original image on an emulated or virtualised chip. It is for firmware developers, reverse engineers and anyone who wants to test changes to a robot before they reach the hardware.

**You bring the original firmware.** The repository contains none. The demo runs open example controllers, so a first run needs no robot. See [Use your own firmware](#use-your-own-firmware).

## What it looks like

![A SwitchBot K10+ tilts as it drives over a 7 mm sill, its side brush turning and its lidar's rays mirrored in the shower's glass](docs/images/sill.webp)

A K10+ drives over the sill of the shower, at about a third of real speed, steered by a small test library. It tilts as each wheel climbs and drops. The lines in magenta are rays that the glass has mirrored.

![Isometric view of a living room: the robot's lanes over a rug, and lines of lidar points across the parquet](docs/images/lidar-rug.webp)

**Point cloud** keeps every place the lidar has seen since the start of a run. The lines across the parquet are rays that met the floor while the robot climbed on and off the rug. Firmware that does not know it is tilted takes them for walls.

| | |
| --- | --- |
| ![A bathroom with its lidar's rays and points, some of them in magenta](docs/images/lidar-mirrors.webp) | ![The same bathroom with the floor covered by brush marks](docs/images/brushes.webp) |
| Rays and points in magenta came back by way of the shower's glass. | The main brush's band and one arc for each blade of the side brush. |

![Three maps side by side: the house with the true path, the robot's map with the path it believes, and both together](docs/images/robot-map.webp)

The robot's own map beside the truth: after 33 minutes in the house the K10+ believes itself 3.3 cm from where it is (RMS), 8.2 cm at the worst. In the living room and the maps, the robot runs its original programs from the owner's flash image; in the sill and bathroom pictures, a test library or the demo firmware.

## What it does

- Drives a robot through a simulated house: physics, bumper, cliff sensors, wheel encoders, IMU and lidar come from the robot's model.
- Runs open example firmware natively, as libraries built for your computer, with no emulator and no vendor image.
- Includes [a complete demo firmware](examples/sweep/) that maps, cleans room by room, returns to its dock and charges, with its own test client.
- Boots [a stock Linux kernel](examples/linux-s50/) on the emulated Allwinner R16.
- Gives firmware developers and agents a test bench over [MCP](docs/mcp.md) and [one firmware interface](docs/firmware-interface.md).
- Runs your own STM32F103 firmware on an emulated Cortex-M3, and with a prepared Linux directory or a flash image the Allwinner R16 beside it.
- Runs a SwitchBot K10+'s programs from your own flash image, on a Mac with Apple silicon.
- Draws a robot you describe yourself, from its meshes or its collision shapes.
- Shows the MCU's UART, SPI and GPIO traffic, lets you press the robot's buttons, pause and step.
- Records runs as events, and in the desktop apps as [telemetry](docs/telemetry.md) you can open in a browser or export.

## What it does not do

- It contains no vendor firmware and no tool to dump it from a robot.
- It does not include the tool that prepares a vendor Linux system for emulation. The Allwinner R16 is emulated only with a prepared directory or a flash image of your own.
- It does not connect to, flash or control a real robot.
- It is not a calibrated model. Many physical values in `robots/` are estimates and are marked as such in the files.
- It is not a sandbox for untrusted firmware. See [SECURITY.md](SECURITY.md).

Where it differs from real robots or stops short: [known limits](docs/known-limits.md).

## Download

Packages for macOS, Windows and Linux are on the [releases page](https://github.com/IoT-Liberator/SweeperSim/releases). [Install](docs/user-guide.md#install) says which to take, how to check it and how to open it: they are not signed. Each package also holds `sweepersim`, the [command line and MCP server](docs/user-guide.md#the-command-line-in-the-packages). Then: [getting started](docs/getting-started.md). What changed in each version: [CHANGELOG](CHANGELOG.md).

## Quick start

To build and run from source:

```sh
git clone https://github.com/IoT-Liberator/SweeperSim.git
cd SweeperSim
```

The demo uses the default house in [`scenes/default`](scenes/default/) and runs the cleaning demo of [`examples/sweep`](examples/sweep/). It needs no image from any robot.

### Without a window

It needs [Rust](https://rustup.rs) and the linker Rust uses (on a Mac, `xcode-select --install`), and builds the engine, the `sweepersim` command line and the demo firmware. The first build downloads Rust crates.

On macOS or Linux, run these commands in Bash from the repository root.

```sh
source ./env.sh
cargo build --release --locked -p sweepersim-engine --lib --bin sweepersim
cargo build --release --locked --manifest-path examples/sweep/Cargo.toml -p sweep-s50 --target-dir target
case "$(uname -s)" in
  Darwin) fw=target/release/libsweep_s50.dylib ;;
  Linux)  fw=target/release/libsweep_s50.so ;;
esac
target/release/sweepersim run --scene scenes/default/house.json \
  --processor ap=library:$fw --processor mcu=library:$fw \
  --for 20s --press-start-at 200ms --pace max --output demo.ndjson
```

On Windows, run these commands in PowerShell from the repository root.

```powershell
cargo build --release --locked -p sweepersim-engine --lib --bin sweepersim
cargo build --release --locked --manifest-path examples/sweep/Cargo.toml -p sweep-s50 --target-dir target
$fw = (Resolve-Path .\target\release\sweep_s50.dll).Path
.\target\release\sweepersim.exe run --scene scenes/default/house.json `
  --processor "ap=library:$fw" --processor "mcu=library:$fw" `
  --for 20s --press-start-at 200ms --pace max --output demo.ndjson
```

The last line of `demo.ndjson` is the run's summary.

### macOS (Apple silicon, macOS 26 or later)

Install Xcode and [Homebrew](https://brew.sh), then `brew install rust xcodegen cmake ninja pkg-config`. The first build of the app downloads Rust crates and the Unicorn source archive and takes several minutes.

```sh
tools/build-macos.sh
open dist/SweeperSim.app
```

Choose **Run**, then press **A · Start / Clean**.

### Windows x64

You need Rust, Visual Studio 2022 Build Tools and Git. Follow [Build on Windows](docs/build-windows.md).

### Fedora x86_64

Install the packages listed in [Build on Fedora](docs/build-fedora.md), then run `bash tools/build-linux.sh` and `target/release/sweepersim-gtk`.

On Windows and Fedora a session is running when the app opens: press **A · Start / Clean**.

[Getting started](docs/getting-started.md) leads through a first cleaning, with pictures. The [user guide](docs/user-guide.md) describes all three apps in full.

## Use your own firmware

Dump images only from a device you own, and keep them outside the checkout. None are included, and none may be added. The [user guide](docs/user-guide.md#use-your-own-firmware-and-images) says how to give the apps your STM32 image, a prepared Linux directory, a flash image or your own controller library.

To write a controller, start from one of these:

| Start from | For |
| --- | --- |
| [`examples/minimal-universal`](examples/minimal-universal/) | The smallest firmware, in Rust and in C, for any robot: start here ([how](examples/README.md)) |
| [`examples/sweep`](examples/sweep/) | A complete cleaning robot, for the S50's two processors and the K10+'s one, with tests |
| [`examples/linux-s50`](examples/linux-s50/) | Your own Linux program on the S50's emulated application processor |
| [`examples/linux-k10plus`](examples/linux-k10plus/) | A minimal Linux guest on a generic virtual ARM64 board |
| `firmware_template` in [MCP](docs/mcp.md) | A new crate of your own, written for you |

Firmware written for SweeperSim 0.1: [moving it to 0.2.0](docs/moving-older-firmware.md).

## Supported robots

| Robot | Native firmware libraries | Emulated motor MCU | Linux processor |
| --- | --- | --- | --- |
| Roborock S50 | Yes | Yes | Allwinner R16 emulation |
| Roborock S6 Pure | Yes | No | No processor emulation |
| Xiaomi Mijia G1 | Yes | No | No processor emulation |
| SwitchBot K10+ | Yes | No separate motor MCU | RK3308 from your flash image: virtualised on a Mac with Apple silicon, or emulated, slowly, from the command line |

Each robot has its own directory in [`robots/`](robots/README.md): description, meshes, processors and how to add one.

## How it works

The desktop app uses SwiftUI on macOS, WinUI 3 on Windows x64 and GTK4 with libadwaita on Fedora. The engine is written in Rust. [CortexSim](crates/cortexsim-core/UPSTREAM.md) runs the S50's Cortex-M3. The S50's Linux runs in the Unicorn ARM emulator and the K10+'s on the computer's own cores or in Unicorn, each in a separate process. Rapier simulates the physics. The emulators and the physics advance on one virtual clock, so the same inputs give the same run on the same build and platform. Floating-point results can differ between platforms, and a virtualised processor follows the real clock: its runs differ from one another.

## Documentation

| To | Read |
| --- | --- |
| Take the first steps, with pictures | [Getting started](docs/getting-started.md) |
| Find a quick answer | [Questions](docs/faq.md) |
| Make a room of your own | [Add a scene](docs/add-a-scene.md) |
| Use the apps | [User guide](docs/user-guide.md) |
| Write firmware | [Firmware interface](docs/firmware-interface.md), [examples](examples/README.md) |
| Test with an MCP client | [MCP server](docs/mcp.md) |
| Boot your own Linux | [Linux boot](docs/linux-boot.md) |
| Describe a house or a robot | [Scene format](docs/scene-format.md), [physics models](docs/physics-models.md), [robots](robots/README.md) |
| Know where a robot's figures come from | [S50 physics](robots/s50/physics.md), [K10+ physics](robots/k10-plus/physics.md) |
| Calibrate a robot, yours or a new one | [Calibrating a robot](docs/calibration.md) |
| Read recordings | [Telemetry](docs/telemetry.md) |
| Drive the engine from your own program | [C interface](docs/c-interface.md) |
| Add a processor in a process of its own | [Worker protocol](docs/worker-protocol.md) |
| Change the code | [Contributing](CONTRIBUTING.md), [architecture](docs/architecture.md), [interface guidelines](docs/interface-guidelines.md) |
| See what differs from real robots | [Known limits](docs/known-limits.md) |
| See what may come next | [Roadmap](docs/roadmap.md) |

## Licensing

The application, engine, example firmware, models and scenes are Apache-2.0 ([LICENSE](LICENSE)). Some crates have other licences, and Unicorn with its worker process is GPL-2.0-only: it runs only as a separate process. [NOTICE](NOTICE) lists each part; see also [THIRD-PARTY-NOTICES.txt](THIRD-PARTY-NOTICES.txt).

Roborock, Xiaomi, SwitchBot, Allwinner, Rockchip, STM32 and other names are trademarks of their owners and are used only to describe hardware. SweeperSim is not affiliated with or endorsed by these companies.

## Contribute and sponsor

Read [CONTRIBUTING.md](CONTRIBUTING.md), the [code of conduct](CODE_OF_CONDUCT.md) and the [security policy](SECURITY.md). You can [report a problem](https://github.com/IoT-Liberator/SweeperSim/issues/new/choose) or [join a discussion](https://github.com/IoT-Liberator/SweeperSim/discussions).

[**♡ Sponsor @d3vi1**](https://github.com/sponsors/d3vi1) to help fund test robots, new robot models and documentation.
