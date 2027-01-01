# Architecture

## How a robot is put together

Each robot model is a class. It loads its description (the SDF file), puts the robot's body in a room, starts what runs the firmware, and carries values between firmware and body. The body knows wheels, volts and contacts, but no chip. A chip knows pins and bytes, but no wheel. Only the class, or the library runner it calls, knows both. Every program reaches a robot through the same session.

```mermaid
flowchart LR
  A["Mac, GTK, WinUI, command line, MCP"] <--> S[Session] <--> R["Robot class"]
  D["Description (SDF)"] --> R
  R <-->|"duty, volts, contacts"| W["World: physics and parts"]
  R <-->|"pins, bytes"| P["Processor: emulated or virtualised chip"]
  R <-->|"duty, sensor values"| L["LibraryRunner: firmware built for this computer"]
```

- **Description** (`description/`) loads the model's mechanical parts, sensors, processor roles and board wiring from the SDF.
- **World** (`world/`) is the body in its room. It works in values, so a run without chips builds no chip.
- **Processor** (`processor/`) is one chip: it runs up to a moment, takes and shows values at named points and talks over serial ports. A circuit that must answer the firmware at once lives beside the chip and publishes points too.
- **LibraryRunner** (`library_runner/`) calls firmware libraries every millisecond. It is an engine, not a robot.
- **Robot** (`robot_classes/`) is what a class does: go on to a moment, take an input, say what happened. The order in which it serves chips and parts decides the result, so it is code.

The session picks the class by the board that the description names (`sim:board`), never by the robot's name. A description whose board no class knows runs firmware libraries. Data is in the SDF file; start-up, order of service, one vendor's firmware facts, a stand-in for an absent processor and the chip engines are code.

Time inside the engine counts 1/72,000,000 s, the clock of the S50's microcontroller. Other chips convert at their own border; everything outside sees nanoseconds.

The C interface of the apps is [`session.h`](../crates/engine/src/abi/session.h). The three apps run on the session of `gui/shared`, which the GTK and WinUI apps use from Rust. The Mac app loads one library, `gui/mac`: in [`app.h`](../gui/mac/app.h), that session behind one handle, asked for rows and for finished words; in [`words.h`](../gui/mac/words.h), the two answers that need no run; and the functions of `session.h`, of which the app uses the row layouts and the robot catalog. The MCP server keeps one process for each session, to contain a crash. What is derived from a run is worked out once, in `derived/`.

## Threads

| Thread | Does |
| --- | --- |
| The app's main thread | Draws and answers input |
| `sweepersim-control` | Commands the engine for the app, one command at a time |
| `sweepersim-read` | Waits for what a run publishes and takes it |
| `sweepersim-robot` | Owns a session's robot and drives it; on an emulated S50 it runs the Linux half |
| `sweepersim-stm32` | Beside an emulated Linux: the S50's microcontroller and the body |
| `sweepersim-physics` | Rigid and soft bodies, scanner rays |
| `k10-map` | Beside an emulated K10+: reads the robot's map and pose out of the guest's memory |
| `sweepersim-loader`, `sweepersim-library` | Load a firmware library under a time limit; make its next copies ready |
| `sweepersim-events`, `sweepersim-telemetry` | Write a run's log of events and its telemetry |

The emulated Allwinner R16 runs in the process `sweepersim-unicorn-worker`. An RK3308 runs in `sweepersim-hypervisor-worker`, virtualised, or in `sweepersim-unicorn-a64-worker`, emulated: one protocol and one machine, so that the engine only picks a program.

The rule for every app: **a window never waits for the engine, a file or a library.** The thread that draws only draws and answers input. Commands, loading a scene, a robot description or meshes, and anything else that can wait run on other threads, and the window takes the finished value. Reading what the engine has already published is allowed. A simulation that cannot keep up slows its own clock, not the window.

The two halves of an emulated S50 exchange one report for each interval, and only the session thread publishes, so the order of events is a matter of virtual time, never of which thread was faster.

The [worker client](../crates/engine/src/processor/worker_client.rs) uses the [IPC endpoint](../crates/worker-link/src/endpoint.rs) to talk to the [Unicorn worker](../crates/unicorn-worker/src/main.rs) the [hypervisor worker](../crates/hypervisor-worker/src/main.rs) or the [AArch64 Unicorn worker](../crates/unicorn-a64/src/main.rs).

The robot map is drawn by [SwiftUI](../gui/SwiftUI/map/RobotMapDrawing.swift) on macOS and by the [shared renderer](../gui/shared/src/drawing/robot_map.rs) on Windows and Linux.

## Crates

| Crate | What it is |
| --- | --- |
| `crates/engine` | The engine: library `sweepersim_engine` and the programs `sweepersim` (command line and MCP) and `sweepersim-slam-replay`. |
| `crates/error` | `sweepersim-error`: the error of the other crates, a sentence for people and what a caller can do about it. |
| `crates/firmware` | The firmware interface: the C headers, their types, a safe Rust layer, the recording format and the register library's types. The engine and firmware are both built against it. |
| `crates/cortexsim-core` | Vendored Cortex-M interpreter and peripheral models for the STM32F103. See [upstream and local changes](../crates/cortexsim-core/UPSTREAM.md). |
| `crates/gic` | The GICv2 interrupt controller that both application processors have. |
| `crates/chip-allwinner-r16` | The application processor's peripherals. |
| `crates/chip-rockchip-rk3308` | The peripherals of another application processor, the RK3308. |
| `crates/rockchip-nand` | Raw NAND images of a logical disk, as the RK3308's flash translation layer keeps them (`nand-image`). |
| `crates/unicorn-worker` | The process that runs the ARM Linux guest on Unicorn. GPL-2.0-only; a separate program on purpose. |
| `crates/unicorn-a64` | The process that emulates an ARM64 processor on Unicorn, around the hypervisor worker's machine. GPL-2.0-only. |
| `crates/worker-link` | The shared-memory protocol and endpoints between the engine and its worker processes, and the workers' command loop. |
| `crates/cpu` | What a board needs from its CPU, and the choice between emulation and virtualisation. |
| `crates/hypervisor-worker` | Runs an ARM guest on the host's hypervisor ([README](../crates/hypervisor-worker/README.md)): the K10+'s processor in a session. |
| `crates/parts` | The parts on the boards that answer in physical values: sensors, chargers, scanners. They know no chip. |
| `crates/robot-catalog` | The list of built-in robots, generated from `robots/registry.tsv`. |
| `crates/s50-serial-link` | `sweepersim-s50-serial-link`: the serial protocol between the two processors. |
| `crates/mutated-input` | `sweepersim-mutated-input`: for tests only; feeds the readers of a user's files changed inputs. |
| `crates/strings` | Turns `gui/strings/en.toml` into each app's and the engine's form. |
| `crates/licences` | Writes a package's licence folder, with the worker's sources. |
| `crates/compare-runs` | Compares what two builds record on the reference runs ([CONTRIBUTING](../CONTRIBUTING.md#same-recordings-before-and-after)). |

Outside `crates`: `robots/` (SDF models), `examples/` (firmware for the interface and programs for the emulated chips) and `gui/` (the desktop apps): `SwiftUI/`, `GTK4/` and `WinUI3/` are the apps (the Mac one has [its folders listed](../gui/SwiftUI/README.md)); `shared/` is the Rust that the GTK and WinUI apps share, whose values and texts also reach the Mac app through `mac/`, the Mac app's library; `strings/` holds the text of all three apps and of the engine, which the program in `crates/strings` turns into each one's form.

## Folders of `crates/engine/src`

| Folder | Contents |
| --- | --- |
| `abi/` | The C interface: the robots, the sessions of `session.h` for other programs, `soft_preview.rs`, a scene's soft bodies before a run, `view/` presentation state, where the marks of the brushes are worked out among it. |
| `bin/` | The command line in `sweepersim/`, the MCP server in `sweepersim/mcp/`, `run_evaluation.rs` and `scene.rs`, with which `repeat` and the server score a run alike, and the `sweepersim-slam-replay.rs` entry point to `slam_replay/`. |
| `processor/` | The `Processor` interface covers time, named points, serial ports, registers and memory. `stm32f103/` and `allwinner_r16/` serve the S50's MCU and Linux processor. `rk3308/` serves the K10+'s processor, emulated or virtualised. `worker_client.rs` talks to a chip running in a separate process. |
| `derived/` | What is worked out from a run's published data, the same for every caller: distance, speed, slip, floor swept, map and odometry error, docking error. |
| `dock/` | The charging station: contacts, charger, infrared and its paths. |
| `host/` | Runs sessions on their own threads, behind the contract of `session/`; `session_loop.rs` drives a robot class. `event_file.rs` writes a run's `.jsonl` log of events, for the apps and the command line; nothing here reads it back. |
| `robot_classes/` | One class for each robot model, opened by the board its description names and driven through `RunningRobot`; `custom.rs` is the one for a board no class knows; It also names the channels of the pin rows and, where both processors of its board are emulated, says what their sessions implement. A class that needs the wiring of its board has it in a folder of its own (`roborock_s50/wiring/`). |
| `observe/` | Read-only outputs of a run: true pose, latest inputs and outputs, physics history. `telemetry.rs` writes the `.tlm` file of [telemetry](telemetry.md), which the program does not read back: the tools in `tools/telemetry/` do. |
| `physics/` | The physics thread: `dynamics/` (rigid bodies, drive motors, contacts), soft bodies, disturbances, duty replay. Where the travel of the bumper and the floor under a sensor open and close their switches is here (`worker.rs`, `step_events.rs`). |
| `encoding.rs` | Base64 and FNV-1a 64, for the engine and its programs. |
| `pins.rs` | Step measurements and the S50 board values that the firmware library runner reads and drives. |
| `world/` | The robot's body in its room and the parts no chip holds (keys and contacts, battery, motor sense), in values: what the electronics drive goes in, what changed comes out. |
| `description/` | Robot descriptions read from SDF, and which one is selected. |
| `scene/` | The static world: grid walls, meshes, floor relief, scene files. |
| `sensors/` | What the board senses at its pins: scanner, IMU, encoders, buttons, battery, motor read-back. |
| `session/` | The contract of a session: types and traits, no backend. |
| `library_runner/` | Firmware libraries as a robot's processors with no emulated chip (`engine.rs`), the link, register libraries. `recording.rs` keeps what goes into and out of the libraries, step by step, in a file that `sweepersim replay` reads. |
| `slam/` | The simulator's own odometry, scan matching and mapping. |
| `tick.rs` | Conversion between the engine's 72 MHz clock, nanoseconds and processor cycles. |
| `warmup.rs` | The desktop session switch for preparing the next physics worker and firmware library copies. |

## How a step advances

Each robot class coordinates firmware and the shared world on the session timeline.

1. The processor runs to the next scheduling point. The S50 class coordinates the MCU and the Linux processor. The K10+ class runs its RK3308 guest in one of its two workers. The library runner calls each firmware library every 1 ms.
2. The world advances with the actuator settings. For each 2.5 ms span the physics worker steps rigid and soft bodies against the scene and dock. It is given a span's duty a little before the span begins ([the delay](physics-models.md#from-a-duty-written-to-a-wheels-torque)), so that it computes while the processor runs, and at the boundary it timestamps the sensor changes within the span.
3. The world returns measurements and changes, including encoder edges, LiDAR rays, IMU samples and the bumper, cliff and dock states. The robot class applies pin changes at their ticks (the K10+ class hands those that are settled to the worker ahead, each with its moment) or supplies measurements at the library's next call. The `observe` modules publish state for viewers and telemetry.

Wall time can delay a virtual step. A virtualised RK3308 guest follows the host clock, so its steps can vary between runs; an emulated one counts the instructions it executes, and they do not.
