<!-- SPDX-License-Identifier: Apache-2.0 -->
# sweep: a demo firmware for a two-processor robot vacuum

A small sweeping firmware to read, run and break. It shows how a firmware
author uses the simulator: software in the loop (interface version 2), a strict
session, a framed link between the two processors, faults, recording and
replay. It is an example to start from, not a product.

It runs as the simulator's `roborock_s50`: an application processor (AP) with
the lidar, and a motor controller (MCU) with everything else.

## From a fresh clone to a robot that cleans and docks

You need a Rust toolchain and what the simulator itself needs to build (see the
[top-level README](../../README.md); the first build downloads crates and
takes several minutes). In the root of the clone:

```sh
cargo build --release -p sim-core --bin sweepersim --features mcp
cargo build --release --manifest-path examples/sweep/Cargo.toml --target-dir target
target/release/sweep-client quickstart
```

`quickstart` starts the server, loads the firmware, leaves the dock, cleans for
a minute, presses Dock and waits until the robot charges. Then:

```sh
target/release/sweep-client tour                          # break things, one at a time
target/release/sweep-client run --for 900 --dock-at 660   # 15 virtual minutes in the default house
```

On Windows the program is `target\release\sweep-client.exe`. Pictures and
recordings go to `target/release/sweep-demo/out/`. The client talks to the
simulator only through its MCP server (`sweepersim mcp`); it expects the server
and the firmware library beside itself (`--server`, `--library` and
`--workspace` say otherwise). The server is started with `--allow-code`: it
runs your library with your rights.

A run in the default house (900 virtual seconds, Dock pressed at 660):

| Where it went | What it mapped |
|---|---|
| ![coverage](images/house_coverage.png) | ![map](images/house_map.png) |

## What is where

| Path | What |
|---|---|
| `core/` | the firmware: `no_std`, no clock, no I/O, no allocation |
| `core/src/mcu.rs` | motor half: wheel loop, reflexes, motor faults, link watchdog, charger |
| `core/src/proto.rs` | the protocol between the two halves |
| `core/src/nav/` | navigation half: `mod` (state machine), `motion`, `cleaning`, `docking`, `safety`, `recover` |
| `core/src/{map,plan,slam,dock}.rs` | grid, paths and rooms, scan matching, station infrared |
| `sil/` | the only code that knows the simulator: one library for both processors |
| `client/` | `sweep-client`, a small MCP client |

Read `core/src/io.rs` and `proto.rs` first, then `mcu.rs` (short), then
`nav/mod.rs`.

**The two halves share only bytes.** The session is *strict*: the AP gets the
time, the lidar and the link; the MCU gets everything else and no ground truth
(not even signed wheel speeds: it derives them from the encoder pulses). The
MCU sends a status every 10 ms, the AP a command every 10 ms. Messages have a
sequence number, an acknowledgement and a CRC, and are a byte stream, so the
same code would work over a UART. They carry counters and states, not events,
so a lost message needs no retransmission.

**Dimensions come from the simulator**, in the configuration passed at create
(`sil/src/lib.rs`, `body`). The battery thresholds and the voltage divider in
`mcu.rs` are those of the simulator's S50 model, not measurements of a robot.

## When it stops

| What happens | Who notices | What it does | Ends when |
|---|---|---|---|
| Open motor winding | MCU: driven, no pulses, no current | stops | Start |
| Lost encoder or clamped wheel | MCU: driven, no pulses, current | backs off twice, then stops | Start |
| Lidar returns nothing | AP | stops | it sees again, or Start |
| Bumper closed for 4 s | AP | stops, never drives on without a bumper | it opens, or Start |
| Commands stop for 100 ms | MCU | motors, brushes and fan off | commands return |
| Status or acknowledgements stop for 200-300 ms | AP | commands "stand still" | the link returns |
| Cliff or bumper | MCU | no forward motion | it clears |

It goes home when nothing is left to clean, on the Dock key, or when the
battery is low (about 30 %). After a low-battery return it charges and resumes
once.

## Change the core

Edit, build, run again; the server reads the library anew for every session.

```sh
cargo test  --release --manifest-path examples/sweep/Cargo.toml --target-dir target
cargo build --release --manifest-path examples/sweep/Cargo.toml --target-dir target
target/release/sweep-client run --scene room --for 60
```

The unit tests run both halves on the desk, without the simulator
(`core/src/nav/tests.rs`). With the server built, this also runs the two
end-to-end tests (`client/tests/demo.rs`), as CI does:

```sh
cargo test --release --manifest-path examples/sweep/Cargo.toml --target-dir target -- --include-ignored
```

## Inject faults

`--fault AT_S,FAULT,TARGET[,FOR_S]`, repeatable; without `FOR_S` the fault stays.

```sh
target/release/sweep-client run --scene room --for 60 --fault 15,wheel_free,wheel_left
target/release/sweep-client run --scene room --for 60 --fault 15,sensor_blocked,lidar,10
target/release/sweep-client run --scene room --for 60 --fault 15,link_silence,link_both,5
target/release/sweep-client run --scene room --for 60 --fault 15,processor_halt,mcu,5
```

The names are those of the server's `input_send` (see [MCP](../../docs/mcp.md)
and the [firmware interface](../../docs/firmware-interface.md)). Faults with
values, such as `link_drop` with a `probability`, are in `tour`
(`client/src/demos.rs`).

## Record a failing run and replay it in a test

Record what the library was given and what it answered, from the start:

```sh
target/release/sweep-client run --scene room --for 40 --fault 15,wheel_free,wheel_left --record 25 --name fail
```

Feed the recording to the current build, without the simulator:

```sh
SWEEP_RECORDING="$PWD/target/release/sweep-demo/out/fail.rec" \
  cargo test --release --manifest-path examples/sweep/Cargo.toml --target-dir target \
  -p sweep-sil --test replay -- --nocapture
```

An unchanged build answers bit for bit. After a change the test names the first
step and processor whose output differs; step through `sweep_sil::replay::replay`
in a debugger from there. Replay is open loop: the world does not react, so only
the first difference means anything, and a change for the better differs too.
Recordings take roughly 0.2 MB per virtual second.

## What it does not do

- It cleans slowly and incompletely. Room splitting and wall following are
  weak; a house is not finished in a quarter of an hour.
- Nothing is kept in persistent storage: map and dock position are forgotten
  at a restart. Spot and the dust bin are ignored; the wall sensor is not used.
- A clamped wheel and a lost encoder look the same to it. Only a completely
  blind lidar is detected, not a partly covered one.
- The direction of a wheel is taken from the motor command.
- Resuming after a charge is tested on the desk only: charging takes hours of
  virtual time.
- It was never run on a real robot, and is not meant to be. Only the S50 model
  has been run; one-processor robots are not supported.
