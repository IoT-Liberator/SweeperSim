# Firmware interface

Firmware is a dynamic library. SweeperSim runs it as one processor of a robot,
or as the whole robot, and calls it every millisecond of simulated time. No chip
is emulated. The contract is the C header
[`sweepersim_firmware.h`](../crates/firmware/include/sweepersim_firmware.h);
the crate [`sweepersim-firmware`](../crates/firmware/src/lib.rs) is the same in
safe Rust, with no dependencies. Every name a robot can list, with unit, sign
and range, is in [firmware-names.md](firmware-names.md).

To drive an emulated chip's registers instead, in place of its firmware, there
is the [register library](#register-libraries).

Over MCP this page is `sweepersim://firmware-interface`.

**The idea: the robot lists what a processor has, and firmware looks it up by
name.** The lists come from the robot's description. A new robot or sensor is a
new line in a list, never a new field. What a robot lacks is not in the list.

## Start here

[`examples/minimal-universal`](../examples/minimal-universal/) is the smallest
useful firmware, in Rust and in C, for any robot;
[`examples/README.md`](../examples/README.md) builds and runs it.
[`examples/sweep`](../examples/sweep/) is a complete cleaning robot: one core,
and a target each for the S50's two processors and the K10+'s one.

A library exports one function, `sweepersim_firmware` (Rust: the `firmware!`
macro), which says what the library is and gives its `start`, `step` and `stop`.
In `start` it looks up the names it needs; with one missing the robot does not
start and the sentence says which. In `step` it reads inputs and sets outputs.

## What a library says about itself

The interface version, its name, the boards it is for (`sim:board` of the
description, so a renamed copy of a robot still fits; none means any) and the
processors it can be, by their names in the description. `all` is one library
with every input and output of the robot.

A processor gets only what it has on the real board: the motion processor
everything but the lidar, the navigating one the lidar and its motor. Figures,
the fixed numbers of the robot's body, every processor gets. True position and
speed are never given. Every processor has the port `console`, and two
processors have a port to each other, named after the other one.

## Robots and processors

| Robot | Processors | With libraries in |
| --- | --- | --- |
| `roborock_s50`, `roborock_s6_pure`, `xiaomi_mijia_g1_mjstg1` | `ap`, `mcu` | both, or one in `all` |
| a robot whose one application processor drives the wheels | one | that one |

A description of your own states its processors in `sim:processors`; see
[robots](../robots/README.md). Its slot names are the ones you give.

## Running it

```sh
sweepersim run --robot roborock_s50 --processor all=library:FILE
sweepersim run --robot roborock_s50 --processor ap=library:FILE --processor mcu=library:FILE
```

In the apps choose the library in the robot's processor rows, or one library for
the whole robot. Over MCP (`sweepersim mcp --robot roborock_s50 --workspace DIR
--allow-code`) register it with `firmware_register {"id":"mine",
"kind":"firmware_library","path":"target/release/libmy_firmware.dylib"}` (`.so`
on Linux, `.dll` without `lib` on Windows) and create the session with
`"slots":{"all":"mine"}` or one id for each processor. The server's own build of
the examples is offered too; [mcp.md](mcp.md) has the tools. `sweepersim mcp
--processor SLOT=library:FILE` offers the owner's libraries.

## Time, order and rules

- **Time** is in nanoseconds from the start, exact at every step of 1 ms.
- **Order.** Inputs are those at the start of the step, rays and timed changes
  those since the last one. Outputs hold until changed, like a register. The
  motors are driven over each 2.5 ms span of the physics with the mean duty of
  the span before it: a duty acts from the next boundary of that grid, by the
  share of the span it stood. The navigating processor is called first.
- **Time stands still inside a step, so never wait there.** `delay` or a loop on
  the clock never ends: return, and look again in the next step.
- **One thread.** All calls of a session's libraries come from one thread and
  never overlap.
- **Ownership.** The engine owns all memory. The robot's data and storage are
  valid from `start` to `stop`, the step's input and output only during the call.
- **Statics start fresh** at every start and are not shared between processors:
  the engine loads a private copy of the file. So the library must be one
  complete file; only the system's own libraries are found.
- **Errors** are one sentence from the firmware, shown behind the processor's
  name; a Rust panic too, unless built with `panic = "abort"`. An output outside
  its range ends the run and is named. A crash ends the run's process; a call
  that does not return is ended by the MCP server's watchdog
  (`--hang-timeout-s`).

Runs are deterministic: the same libraries, robot, scene, inputs and link
settings give the same bytes, if the firmware uses no wall time, unseeded
randomness or other outside state.

## Units, frames and signs

SI units. Robot frame: +X forward, +Y left, +Z up; angles in radians,
counterclockwise positive seen from above. Positive wheel duty drives forward.
An input holds what stands at the pin or in the register, such as a converter
code; `sweepersim_read` (Rust: `step.read`) gives it in the unit of
[firmware-names.md](firmware-names.md). The lidar's rays carry the beam's real
direction; the header has the formula from a ray to the point it hit.

## Ports and the processor link

What a processor sends to one port in one step is one burst. It arrives byte by
byte at the port's speed (8N1), in later steps; bursts never mix and never come
faster than the line carries them. A port to another processor takes what is
left of 16 KiB on the way (`capacity`); `console` takes 1 MiB in every step. As
on a real serial line, frame your messages yourself and check them.

The link between two processors is 115200 baud unless the session says
otherwise: `"link":{"baud":115200,"latency_us":0,"jitter_us":0,"seed":0,
"faults":[]}` in `session_create`, or `sweepersim run --link
baud=115200,latency=2ms,jitter=500us,seed=7`. A burst arrives after its wire
time, the latency and a uniform draw from `0..=jitter`; jitter never reorders.

Faults act on whole bursts:

| Fault | Effect |
| --- | --- |
| `drop` | takes its wire time and never arrives: loss |
| `silence` | the same, counted `silenced`: a cut line |
| `duplicate` | a second copy, one wire time later |
| `reorder` | held `delay_ms` (default 10); bursts sent after it may overtake it |
| `corrupt` | one random bit flipped, without any mark |
| `delay` | held `delay_ms` (default 10); later bursts queue behind it |

Declare them with the link (`faults`: `kind`, `direction` `ap_to_mcu` or
`mcu_to_ap` (default both), `probability` (default 1), `from_ms`, `to_ms`,
`delay_ms`; command line `--link-fault
drop,dir=ap_to_mcu,p=0.1,from=1s,to=2s,delay=5ms`), or switch them while running:
`input_send` or a batch fault `link_<kind>`, target `link_ap_to_mcu`,
`link_mcu_to_ap` or `link_both`, values `probability` and `delay_ms`, with
`at_ms` and `for_ms`. Where several apply, the highest probability and delay
count. Draws come from the link's `seed`, a fixed number for each burst.

Every burst is an event of kind `link` (in `sweepersim run` a `LINK {...}` log
line): direction, `n` (bursts in that direction, from 1), length, send and
arrival time, outcome, what was done to it and its first 32 bytes. Counters for
each direction (`sent`, `payload_bytes`, `delivered`, `dropped`, `silenced`,
`corrupted`, `duplicated`, `reordered`, `delayed`, `latency_max_us`, `missed`)
are in `robot_state` layer `link`, in `run_evaluate` metrics `link` and as
`link.*` signals.

**A halted processor** (fault `processor_halt`, target its slot, for `for_ms`)
is not called, its outputs are 0 and arriving bytes are lost. Afterwards its
memory and held outputs are back; it is not a reboot. With one library for the
whole robot, halting either processor holds it.

## Storage

65536 bytes for each processor, the flash of the simulated chip
(`robot->storage`). Zero in a new session, it **survives `session_reset`** and
is gone at `session_close`. `session_replay` starts from what its source started
with. On the command line `--storage DIR` keeps `DIR/SLOT.bin` between runs.

## Console and evaluation

Bytes sent to the port `console` are stored with the processor and simulated
time; standard error works too, without either. The evaluation reads these
lines. All are optional. Coordinates are in your own odometry frame: origin at
the start pose, x forward, y left, radians counterclockwise. Print them a few
times a second at most.

- `@pose X Y YAW`: your pose estimate; its error is reported.
- `@map WIDTH HEIGHT CELL_M X0 Y0 CELLS`: your map; the last one counts.
  `CELLS` holds WIDTH×HEIGHT characters, rows from y = Y0 upwards: `#`
  occupied, `.` free, `?` unknown. (X0, Y0) is the corner of the first cell; the
  cell size is 0.005..1 m.
- `@phase NAME`: a phase of your behaviour begins; time and distance are
  reported for each.

## Input recording and replay

An input recording (`.rec`) holds what each library was given and answered.
Make one with `session_create` `"record_inputs":{"path":"run.rec","from_ms":0,
"to_ms":60000,"max_mb":256}`, with `sweepersim run --record-inputs run.rec
[--record-from D] [--record-to D] [--record-max-mb N]`, or from a kept run:
`run_export {"run":"run3","what":"steps","path":"run3.rec"}`. Inputs are written
before the call, so the step that crashed a firmware is in the file. Recording
stops at the first step boundary past the size limit.

Replay into new builds:

```sh
sweepersim replay run.rec --processor ap=library:ap.so --processor mcu=library:mcu.so
```

or `firmware_replay {"recording":"run.rec","slots":{"ap":"mine","mcu":"mine"}}`,
or in a unit test (`sweepersim_firmware::recording`):

```rust,ignore
let recording = Recording::open("run.rec")?;
let replay = recording.replay_into::<MyFirmware>("mcu")?;
assert_eq!(replay.difference, None);
```

The recording holds the robot's lists as each processor got them, so it replays
into any later library of this interface version, also after new names appear.
The first answer that differs is reported with step, processor and output; exit
codes 0 same, 1 differs, 3 not replayable. It is open loop: the world does not
react, so only the first difference means something. A recording that starts
mid-run only fits firmware without memory of earlier steps. The format is at the
top of [`recording.rs`](../crates/firmware/src/recording.rs).

## Register libraries

A register library takes the place of one processor's firmware on an emulated
chip and reads and writes its registers, so it is the way to test I2C or SPI
drivers: [`sweepersim_registers.h`](../crates/firmware/include/sweepersim_registers.h)
(Rust: `sweepersim_firmware::registers`). It is given with `--processor
SLOT=registers:FILE` or MCP kind `register_library`; [mcp.md](mcp.md) has the
board sessions it belongs to. The two stand-ins of the S50's processors in
[`crates/engine/tests/registers`](../crates/engine/tests/registers/) show one.

## Versions

The interface is version 1. It grows without breaking a library: a new sensor,
motor, figure, port or robot is a new name in the lists; a better model of a
sensor is a new name, and a published name never changes meaning or unit; more
facts about a signal, a robot or a step are new fields at the end of their
structure (`SWEEPERSIM_HAS` asks whether they are there). A true break would be
version 2, refused with a sentence.

## Moving older firmware

SweeperSim has one firmware interface. It no longer loads libraries that export `s50_sil_v1_*`, `s50_sil_io_v1_step` or `sweepersim_sil_v2_*`. Your control code stays; the layer that talks to the simulator changes.

### Steps for everyone

1. Depend on `crates/firmware` instead of `sweepersim-sil`, or include `sweepersim_firmware.h` instead of `sil.h`.
2. Export one function, `sweepersim_firmware` (Rust: `firmware!`). `create`, `step`, `destroy` become `start`, `step`, `stop`. Keep state where you had it.
3. Replace `role` and `sweepersim_fw_profile_v1` by what the library says about itself: `boards: "s50_mainboard"`, `processors: "ap mcu"`. In `start`, `robot.processor` says which one you are.
4. Look up names in `start` with the `need` functions and the table below; use the indices in `step`. docs/firmware-names.md has units and signs.
5. **Set outputs back to 0 yourself.** They were zero at the start of every step; now they keep their value. Code that stops a motor by not setting it will not stop.
6. Start it with `--processor ap=library:FILE --processor mcu=library:FILE`, or `--processor all=library:FILE`. In MCP the kind is `firmware_library`.
7. Never wait inside `step`, and link everything but system libraries into the one file.
8. Record your input recordings again.

| Before | Now |
|---|---|
| `tick` (72 MHz), `dt` | `time_ns`; `robot.step_ns` |
| `pulses[i]`, `wheel_current_a[i]`, wheel drop flags | `wheel.left.pulses`, `.current`, `.hanging`, and `right` |
| `wheels[i]` (signed speed) | gone, no robot has it: change of pulses × 2π × `wheel.radius` / `wheel.pulses_per_turn`, with the sign of the duty you set |
| `raw_gyro`, `raw_accel` | the values of `imu.gyro.*`, `imu.accel.*` |
| `gyro`, `accel` | the same inputs through `sweepersim_read` (Rust: `step.read`), now with the sensor's resolution |
| `bumper`, `cliff`, `keys` bits | `bumper.left`…, `cliff_front_left.drop`…, `key.start`, `key.dock`, `key.spot` |
| `lds_bumper`, `CAP_PRESSED` | `cap.pressed`, true for either |
| `cliff_adc`, `wall_adc`, `battery_adc` | `cliff_*.code`, `wall_follow.code`, the values of `battery.*` |
| `battery_v`, `battery_a`, `battery_c`, `battery_soc` | gone: the simulator's own figures. `sweepersim_read` of `battery.voltage` gives volts |
| `ir_levels`, `ir_edges` | `dock_ir.*.level`; `changes`, no longer at most 8 |
| `rays[8]` | `rays`, any number. `angle` now includes the scanner's own correction, up to 1.3° on the S50: do not correct it again |
| `DOCK_*`, `CHARGING`, `BIN_REMOVED` | `dock.present`, `dock.pilot`, `charger.charging`, `bin.removed` |
| `CHARGE_GATE` | gone: it is what you set in `charger.gate` |
| `BATTERY_CUT` | gone: `battery.voltage` is 0 |
| `BATTERY`, `NO_*` | the name is not in the list |
| `duty`, brushes, `fan`, `scanner`, `led` | `wheel.*.duty`, `main_brush.duty`, `side_brush.duty`, `fan.duty`, `lidar.duty`, `led.*` |
| `CHARGE_ENABLE`, `charge_current_a` | `charger.gate`, `charger.current` |
| `config` fields | figures such as `wheel.track`; the places of sensors are in `pose` |

### From v1 (`s50_sil_v1_*`)

- The navigation library's `linear` and `angular` no longer reach the motor library. **Quickest:** build one library with `processors: "all"` and call your navigation function, then your motor function, inside one `step`; the wanted speed arrives in the same millisecond, as before. **Like the robot:** two libraries that send bytes through the ports `mcu` and `ap`.
- Set `lidar.duty` to about 0.7, or the lidar stands still. It used to turn by itself.
- Motors now run from the battery through their electrical model, and pulses are counted at the motor. v1 had neither, so speeds and distances change a little: tune again.

### From v1 with board pins (`s50_sil_io_v1_step`)

As above, except that you already drive the lidar and run from the battery.

### From v2 (`sweepersim_sil_v2_*`)

- Every session is now what `strict` was; the option is gone. A navigation library without `strict` also saw keys, bumper and IMU: send them from the motor processor, or use `all`.
- Frames are now bytes. Put `payload` into the port and give what arrives to your decoder: pieces may be split or joined, as on a serial line. Check length and checksum yourself. `seq`, `sent_tick` and `tx_free` are gone; `capacity` says what still fits. Link faults now act on what you send in one step.
- `storage` is no function any more: `robot.storage`, always there.
- Return 1 with a sentence in `error` instead of printing the reason.
