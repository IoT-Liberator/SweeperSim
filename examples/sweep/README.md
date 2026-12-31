<!-- SPDX-License-Identifier: Apache-2.0 -->
# sweep: a demo firmware for robot vacuums

A small sweeping firmware to read, run and break: the
[firmware interface](../../crates/firmware/include/sweepersim_firmware.h), a
serial port between two processors, faults, recording and replay.

It is one core with a target for each robot:

| Target | Robot | How it is put together |
|---|---|---|
| `targets/s50` | Roborock S50 | one library for both: application processor (AP) with the lidar and a motor controller (MCU) with everything else, joined by a serial line |
| `targets/k10-plus` | SwitchBot K10+ | one Linux processor does everything, so one library is the whole robot |

## From a fresh clone to a robot that cleans and docks

You need a Rust toolchain and what the simulator itself needs to build (see the
[top-level README](../../README.md); the first build downloads crates and
takes several minutes). Build both targets from the repository root:

```sh
cargo build --release --locked -p sweepersim-engine --bin sweepersim
cargo build --release --locked --manifest-path examples/sweep/Cargo.toml --target-dir target
```

### Roborock S50 with the MCP client

Run `target/release/sweep-client quickstart` on macOS or Linux, or
`.\target\release\sweep-client.exe quickstart` in PowerShell.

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

Pictures of a run in the default house:

| Where it went | What it mapped |
|---|---|
| ![coverage](images/house_coverage.png) | ![map](images/house_map.png) |

### SwitchBot K10+ with the command line

Use the libraries built above. `--press-start-at` presses the robot's Start
button. The console events in `k10.ndjson` show what the firmware is doing.

Run this in Bash on macOS or Linux:

```sh
case "$(uname -s)" in
  Darwin) fw=target/release/libsweep_k10plus.dylib ;;
  Linux)  fw=target/release/libsweep_k10plus.so ;;
esac
target/release/sweepersim run --robot switchbot_k10_plus --scene scenes/default/house.json \
  --processor "all=library:$fw" --press-start-at 1s --for 600s --output k10.ndjson
```

On Windows, run this in PowerShell:

```powershell
$fw = (Resolve-Path .\target\release\sweep_k10plus.dll).Path
.\target\release\sweepersim.exe run --robot switchbot_k10_plus --scene scenes/default/house.json `
  --processor "all=library:$fw" --press-start-at 1s --for 600s --output k10.ndjson
```

## What is where

| Path | What |
|---|---|
| `core/` | the firmware, which knows no robot: `no_std`, no clock, no I/O, no allocation |
| `core/src/mcu.rs` | motor half: wheel loop, reflexes, motor faults, link watchdog, charger |
| `core/src/proto.rs` | the protocol between the two halves |
| `core/src/nav/` | navigation half: `mod` (state machine), `motion`, `cleaning`, `docking`, `safety`, `recover` |
| `core/src/{map,plan,slam,dock}.rs` | grid, paths and rooms, scan matching, station infrared |
| `interface/` | the only code that knows the simulator: the two halves on the firmware interface |
| `targets/` | one firmware for each robot: what it is made of and what is only its own |
| `client/` | `sweep-client`, a small MCP client |

Read `core/src/io.rs` and `proto.rs` first, then `mcu.rs` (short), then
`nav/mod.rs`.

**To add a robot**, here called `myrobot`, you need its description (an SDF
file like those in [`robots/`](../../robots/README.md)):

1. Copy `targets/s50` to `targets/myrobot` if its two halves are two processors,
   which its description must call `ap` and `mcu`, or `targets/k10-plus` if one
   processor does everything.
2. In `targets/myrobot/Cargo.toml` change `name` to `sweep-myrobot` and the
   description. In `examples/sweep/Cargo.toml` add `"targets/myrobot"` to
   `members`.
3. If there is a `tests/replay.rs`, write `sweep_myrobot` where it says
   `sweep_s50`.
4. In `targets/myrobot/src/lib.rs` set `boards` to the `sim:board` of your
   description, and `WHEEL` and `PACK` to your motors and battery. A copy of
   `targets/k10-plus` also holds the K10+'s station: `leave_forward`, for a
   robot that stands on its station with its rear to it, and `station_codes`,
   the codes its beams send. Give your station's values or remove the calls.
5. Build, and run it with Start pressed (`.so` on Linux, `sweep_myrobot.dll` on
   Windows):

```sh
cargo build --release --manifest-path examples/sweep/Cargo.toml --target-dir target
# one processor
target/release/sweepersim run --robot myrobot.sdf --scene scenes/bathroom/bathroom.json \
  --processor all=library:target/release/libsweep_myrobot.dylib \
  --press-start-at 1s --for 120s --output myrobot.ndjson
# two processors
target/release/sweepersim run --robot myrobot.sdf --scene scenes/bathroom/bathroom.json \
  --processor ap=library:target/release/libsweep_myrobot.dylib \
  --processor mcu=library:target/release/libsweep_myrobot.dylib \
  --link baud=115200 --press-start-at 1s --for 120s --output myrobot.ndjson
```

Everything else comes from the names and figures the simulator lists for the
robot (`target/release/sweepersim names --robot myrobot.sdf`); what a robot does
not list, such as a dock or a battery voltage, it does without. `sweep-client`
runs only the S50.

**The two halves share only bytes.** Each gets only what its processor has on
the board, so the MCU derives wheel speeds from the encoder pulses. The MCU
sends a status every 10 ms, the AP a command every 10 ms. Messages have a
sequence number, an acknowledgement and a CRC, and are a byte stream, so the
same code would work over a UART. They carry counters and states, not events,
so a lost message needs no retransmission.

**Dimensions come from the simulator**, in the figures and places of the robot
given at start (`interface/src/lib.rs`, `body`); the clearance from walls, the
distance between cleaning lanes and the other distances about the body follow
its size and where it sits on the axle. The simulator lists no figures of
battery or wheel motors: each target states its own, and none is a measurement
of a robot.

## When it stops

| What happens | Who notices | What it does | Ends when |
|---|---|---|---|
| Open motor winding | MCU: driven, no pulses, no current | stops | Start |
| Lost encoder or clamped wheel | MCU: driven, no pulses, current | backs off twice, then stops | Start |
| Lidar returns nothing | AP | stops | it sees again, or Start |
| Bumper closed for 4 s while moving | AP | stops, never drives on without a bumper | it opens, or Start |
| Commands stop for 100 ms | MCU | motors, brushes and fan off | commands return |
| Status or acknowledgements stop for 200-300 ms | AP | commands "stand still" | the link returns |
| Cliff or bumper | MCU | no forward motion | it clears |
| Four routes in a row fail and it has not moved, or it gets nowhere for a minute | AP | backs out the way it came; from the same place a second time, turns the other way | |
| Two such escapes do not lead away | AP | says `stuck` and heads home; on the way home, stops | Start |
| Ten minutes of cleaning add less than a quarter of a square metre of new floor | AP | ends the clean and heads home | |
| Floor it knows, more than 1 m² of it, has no way leading to it | AP | forgets the obstacles it marked by touch, up to three times a job; if that opens no way, says `stuck` and that floor (m²) instead of "done", and heads home | |
| No way home, four times over | AP | says `stuck` and stops | Start |

It goes home when nothing is left to clean, on the Dock key, or when the
battery is low (below 13.5 V on the S50). After a low-battery return it charges and resumes
once.

A robot with its charging contacts in front drives onto its station on the
beacon. One with them at the rear, such as the K10+, comes up to the station
nose first, steers onto its axis by the two inner beams, turns round just
before the seat and backs in; its target tells the core so, with where its station's
beams part (`leave_forward`), and which codes its station sends
(`station_codes`).

## Change the core

Edit, build, run again; the server reads the library anew for every session.

```sh
cargo test  --release --manifest-path examples/sweep/Cargo.toml --target-dir target
cargo build --release --manifest-path examples/sweep/Cargo.toml --target-dir target
target/release/sweep-client run --scene bathroom --for 60
```

The unit tests run both halves on the desk, without the simulator
(`core/src/nav/tests.rs`). With the server built, this also runs the
end-to-end tests in `client/tests`, as CI does: the demo on the S50, an S50
shut in by a fence, and the whole-robot library of `targets/k10-plus` on a
synthetic one-processor robot:

```sh
cargo test --release --manifest-path examples/sweep/Cargo.toml --target-dir target -- --include-ignored
```

## Inject faults

`--fault AT_S,FAULT,TARGET[,FOR_S]`, repeatable; without `FOR_S` the fault stays.

```sh
target/release/sweep-client run --scene bathroom --for 60 --fault 15,wheel_free,wheel.left
target/release/sweep-client run --scene bathroom --for 60 --fault 15,sensor_blocked,lidar,10
target/release/sweep-client run --scene bathroom --for 60 --fault 15,link_silence,link_both,5
target/release/sweep-client run --scene bathroom --for 60 --fault 15,processor_halt,mcu,5
```

The names are those of the server's `input_send` (see
[MCP](../../docs/mcp.md)). Faults with
values, such as `link_drop` with a `probability`, are in `tour`
(`client/src/demos.rs`).

## Record a failing run and replay it in a test

Record what the library was given and what it answered, from the start:

```sh
target/release/sweep-client run --scene bathroom --for 40 --fault 15,wheel_free,wheel.left --record 25 --name fail
```

Feed the recording to the current build, without the simulator:

```sh
SWEEP_RECORDING="$PWD/target/release/sweep-demo/out/fail.rec" \
  cargo test --release --manifest-path examples/sweep/Cargo.toml --target-dir target \
  -p sweep-s50 --test replay -- --nocapture
```

The test names the first step, processor and output that differ. The world does
not react to what a changed build drives, so only the first difference means
something.

## What it does not do

It was never run on a real robot, and is not meant to be. What it does badly is
in [known limits](../../docs/known-limits.md#demo-firmware-examplessweep).
