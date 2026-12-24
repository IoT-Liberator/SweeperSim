# Module map

[How a robot is put together](design.md) is the design the engine is being moved to.

## Crates

| Crate | What it is |
| --- | --- |
| `crates/engine` | The engine: library `sweepersim_engine` and the programs `sweepersim-bench`, `sweepersim` (command line and MCP) and `sweepersim-slam-replay`. |
| `crates/firmware` | The firmware interface: the C headers, their types, a safe Rust layer, the recording format and the register library's types. The engine and firmware are both built against it. |
| `crates/cortexsim-core` | Vendored Cortex-M emulator (STM32F103), changed [upstream](../crates/cortexsim-core/UPSTREAM.md). |
| `crates/chip-allwinner-r16` | The application processor's peripherals. |
| `crates/chip-rockchip-rk3308` | The peripherals of another application processor, for virtualised guests. |
| `crates/rockchip-nand` | Raw NAND images of a logical disk, as the RK3308's flash translation layer keeps them (`nand-image`). |
| `crates/unicorn-worker` | The process that runs the ARM Linux guest on Unicorn. GPL-2.0-only; a separate program on purpose. |
| `crates/worker-link` | The messages between the engine and that process. |
| `crates/cpu` | What a board needs from its CPU, and the choice between emulation and virtualisation. |
| `crates/hypervisor-worker` | Runs an ARM guest on the host's hypervisor ([README](../crates/hypervisor-worker/README.md)): the K10+'s processor in a session. |
| `crates/robots` | The list of built-in robots, generated from `robots/registry.tsv`. |
| `crates/s50-serial-link` | `sweepersim-s50-serial-link`: the serial protocol between the two processors. |

Outside `crates`: `robots/` (SDF models), `examples/` (firmware for the interface and programs for the emulated chips), `gui/` (the desktop apps), `crates/compare-runs` (the program that compares two builds on the reference runs, see [CONTRIBUTING](../CONTRIBUTING.md#same-recordings-before-and-after)).

## Folders of `crates/engine/src`

| Folder | Contents |
| --- | --- |
| `abi/` | The C interface of the desktop apps: the robots, a session through five functions (`session.h`), `native/` readers of a run and the board's command line, `view/` presentation state. |
| `processor/` | Emulated chips behind one interface, `Processor`: time, named points, serial ports, registers and memory; `stm32f103/` is the S50's motor MCU, `allwinner_r16/` its Linux chip, emulated or stood in for by a firmware library; `rk3308/` the K10+'s, virtualised; `worker.rs` the client of a chip that runs in its own process. |
| `bench/` | The line protocol of the S50's MCU alone and what `sweepersim-bench` calls. |
| `derived/` | What is worked out from a run's published data, the same for every caller: distance, speed, slip, floor swept, map and odometry error, docking error. |
| `dock/` | The charging station: contacts, charger, infrared and its paths. |
| `host/` | Sessions on the `session` contract, run on their own threads; `session_loop.rs` drives a robot class. |
| `robot_classes/` | One class for each robot model, opened by the board its description names and driven through `Robot`. |
| `observe/` | Read-only outputs of a run: true pose, latest inputs and outputs, physics history, telemetry. |
| `physics/` | The physics thread: `dynamics/` (rigid bodies, drive motors, contacts), soft bodies, disturbances, duty replay. |
| `world/` | The robot's body in its room and the parts no chip holds (switches, battery, motor sense), in values: what the electronics drive goes in, what changed comes out. |
| `robot/` | Robot models read from SDF, and which one is selected. |
| `scene/` | The static world: grid walls, meshes, floor relief, scene files. |
| `sensors/` | What the board senses at its pins: scanner, IMU, encoders, buttons, battery, motor read-back. |
| `session/` | The engine contract: types and traits, no backend. |
| `library_runner/` | Firmware libraries as a robot's processors with no emulated chip (`engine.rs`), the link, recording and replay; register libraries. |
| `slam/` | The simulator's own odometry, scan matching and mapping. |

## One simulated step

Virtual time is the only clock. The world advances in the same way for every kind of processor:

1. The processor side runs up to the next step boundary: the emulated MCU (`robot_classes/roborock_s50/mcu/`, clocked by `cortexsim-core`), the S50's Linux half (`robot_classes/roborock_s50/linux/`, around the R16 that `sweepersim-unicorn-worker` emulates) with the MCU half beside it, or one 1 ms call into each firmware library (`library_runner`).
2. The world is asked to run to that moment (`world::World`, which reads what the electronics drive) and sends the physics thread the time and the wheel duties (`physics::PhysicsHandle`).
3. The physics thread applies the drive motors, steps the rigid and soft bodies against the `scene` and the `dock`, and samples the scanner and IMU (`physics`, `sensors`).
4. The reply carries plain data: encoder edges, scanner returns, IMU samples, bumper, cliff and dock state.
5. The processor side commits them to its pins (`sensors`) at their own ticks, and `observe` publishes what a viewer may see.

Wall time can delay a step, never change its result, except with a processor that runs on the computer's own cores (`rk3308/`): it follows the real clock, and its runs differ from one another.
