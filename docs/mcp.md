# SweeperSim as an MCP server: a test bench for robot firmware

`sweepersim mcp` lets an AI agent, or any MCP client, develop firmware for the
Roborock S50 with nothing but this server and a compiler: discover the robot,
build and load libraries, drive simulated time, observe what the firmware
sees, judge the result against ground truth, and keep a regression suite.
It runs headless on the same simulation engine as `sweepersim run` and the app.
Further robots the owner names at launch, the AP-to-MCU link, input recording
and replay, and every input and output are specified in
[firmware-interface.md](firmware-interface.md) (resource
`sweepersim://firmware-interface`).

Over MCP this page is resource `sweepersim://guide`.

## Start the server (the owner's part)

```sh
cargo build --locked --offline --release -p sim-core --bin sweepersim --features mcp
cargo build --locked --offline --release --manifest-path firmware/Cargo.toml --target-dir target -p sweepersim-fw-s50 -p sweepersim-node-s50-ap
cargo build --locked --offline --release -p native-firmware-example
target/release/sweepersim mcp --robot roborock_s50 --workspace /path/to/firmware-project --allow-code
```

The second and third commands are optional; they provide the built-in demo
libraries, which the server finds beside its executable.

| Option | Effect |
| --- | --- |
| `--robot roborock_s50` or `--robot FILE.sdf` (at least one; repeatable) | `roborock_s50` stands for the built-in models; a file is your own robot, offered under its model name. Alone: built-in demo artifacts and scenes only. No file access, no client code. |
| `--workspace DIR` | The only directory a client can read or write (scenes, pictures, exports, artifacts). Paths on the wire are relative to it. |
| `--allow-code` | The client may register and run its own builds from the workspace. |
| `--navigation-library F --mcu-library F` | The owner's libraries, offered as `owner_ap` and `owner_mcu`. |
| `--unicorn-library F --shim-dir D [--unicorn-worker F]` | Enables emulated Linux. |
| `--own-mcu-image FILE` | An MCU image the owner declares to be their own (repeatable), offered as `owner_mcu_image`. Only such an image can be read back with `mcu_inspect`. |
| `--hang-timeout-s N` | Real seconds without progress before a firmware is killed (default 10; boards get six times that). |

`--allow-code` runs the client's code with the owner's user rights. Each
session runs in its own process, so a crash or hang cannot take the server
down, but that process is **not a sandbox**: it can read and write whatever
the owner can. Enable it only for code you would run yourself. The server
opens no network listener and speaks only over standard input and output.

## The loop

1. `sim_catalog`, then read `sweepersim://robot/roborock_s50/io` and
   `sweepersim://abi/sil.h` (`resource_read` if the client has no resources).
2. `firmware_template {"directory":"fw"}` writes a starter crate. Build it
   with `cargo build --release`.
3. `firmware_register {"id":"mine","kind":"sil_library","path":"fw/target/release/libmy_firmware.dylib"}`
   (`.so` on Linux, `my_firmware.dll` on Windows).
4. `session_create {"model":"roborock_s50","scene":"room","slots":{"ap":"mine","mcu":"mine"}}`.
5. `input_send {..., "kind":"button","button":"start","hold":"200ms"}`.
6. `sim_run {..., "for_ms":60000, "until":[{"type":"contact"}]}`.
7. `robot_state`, `console_read`, `events_read`, `telemetry_query`, `render`,
   `run_evaluate`.
8. Change the code, rebuild, `session_reset` (same session, new build) or
   `session_replay` (same inputs; tells you whether behaviour changed).
9. Keep the checks in a `batch_run` call.

Tool calls that change a session take `session` and `generation`, both from
the session's replies. Times are virtual: `clock.committed_ns` is a decimal
string. True yaw is not wrapped to one turn. Runs are deterministic: the same artifacts, scene and calls give the
same bytes, and `session_status` returns a `digest` of the trajectory to
check it.

## Tools

| Tool | Purpose |
| --- | --- |
| `sim_catalog` | Robot, sensors, what is not modelled, scenes, artifacts, limits, permissions. |
| `resource_read` | Read a built-in document. |
| `firmware_template` | Write a starter crate into the workspace (`drive`, `dock` or `v2`). |
| `firmware_register` | Register a build under an id. |
| `scene_register` | Add a world: a floor plan and what stands and lies on it. |
| `session_create`, `session_start`, `session_status`, `session_reset`, `session_replay`, `session_close` | The one open robot and its recordings. |
| `sim_step`, `sim_run`, `sim_pause` | Advance virtual time: by ticks, by duration or until a condition; stop an asynchronous run. |
| `input_send` | Panel buttons, turret cap switch, UART bytes into a board, or a fault or world change. |
| `mcu_inspect` | Registers and memory of your own MCU image on a paused board. |
| `robot_state` | Sensors as the firmware sees them, commands, and separately ground truth. |
| `events_read`, `console_read`, `telemetry_query` | Paged events, printed lines, decimated samples. |
| `render` | Top view, coverage, lidar scan or the firmware's map as PNG or SVG. |
| `run_evaluate`, `run_compare`, `run_export` | Metrics and assertions, two runs side by side, a run as a file. |
| `batch_run` | Scenarios with assertions and a pass/fail table. |
| `firmware_replay` | Feed an input recording to new builds; first step and field that differ. |

`tools/list` gives the exact schemas. Every argument outside a schema is an
error (JSON-RPC -32602 with the reason in the message), and so is one the
schema knows but this call does not use (`invalid_argument`): `for_ms` on a
button, `duration_ms` or `sync` in software in the loop, `max_px` for an SVG.
 An operation that is
refused or fails returns `isError` with
`{"error":{"code","message","hint"?,"details"?}}`.

| Code | Meaning |
| --- | --- |
| `invalid_argument` | A value names nothing or is out of range; the hint lists what exists. |
| `invalid_state` | Not possible now (not started, run in progress, failed session). |
| `unsupported` | This kind of session or this server cannot do it. |
| `limit_exceeded` | See the limits below. |
| `permission_denied` | Needs a launch option, or a path leaves the workspace. |
| `unknown_session`, `unknown_ticket`, `unknown_run`, `stale`, `not_found` | The handle is gone or wrong. |
| `firmware_error` | The library was rejected at load, returned non-zero or wrote an invalid command. |
| `firmware_crashed` | The process running it died. `details` holds the signal, the last virtual time and the console tail. |
| `firmware_hung` | A call did not return within the watchdog time. |
| `backend_failure`, `io_error` | The server could not do its part. |

After a crash or hang the session is `failed`: its recording stays readable,
and `session_reset` loads the current build again.

## Firmware

**Software in the loop** (`sil_library`): a dynamic library with
`s50_sil_v1_create/step/destroy`, called once per 1 ms with sensor frames; no
processor is emulated. The same file may serve both slots. A library that also
exports `s50_sil_io_v1_step` gets the board: dock infrared, battery and
charging, wall and cliff codes, motor currents, wheel drop and bin, and drives
brushes, fan, scanner, LEDs and the charger. There is no magnetometer.
`firmware_template {"variant":"dock"}` is a library that finds the station and
charges.
Standard error is the console; `@pose`, `@map` and `@phase` lines feed the
evaluation (see `sweepersim://robot/roborock_s50/io`).

**Board** (each processor chosen on its own):

| Slot | Kinds |
| --- | --- |
| `ap` | `node_library` (native code on the Allwinner R16 register bus), `linux_boot` (your Linux on the emulated R16) |
| `mcu` | `node_library` (on the F103 register bus), `mcu_image` (raw flash image, emulated Cortex-M3) |

A board session is created with `duration_ms` (default 60000). `sim_run`
without `for_ms` runs to that end; with `for_ms`, or `sim_step`, the board
pauses at the first processor slice at or after that time. It stops early on
console text, `charging`, `docked` or `battery_soc` (checked every 100 ms) or
`sim_pause` (wherever it happens to be). `input_send` with `kind:"uart"`
writes into the application processor's serial console. Board sessions
publish the true pose, bus bytes, console lines and the board's sensor view
(`robot_state` layer `board`, refreshed about every 50 ms), not sensor frames.

**Reading an emulated processor.** `mcu_inspect` returns the registers, or up
to 4096 bytes of flash, SRAM or peripheral registers, of a paused board. It
works only for an image named by `--own-mcu-image` at launch; every other
image, a client's copy included, is refused. There are no breakpoints or
instruction steps.

**Linux** (`linux_boot`): a workspace directory holding `params`, `fex.bin`,
`flat.cpio` (the initramfs, your root file system) and `app/start`, plus
`kernel`, your ARM `zImage` or `Image`. With a device tree as `params` a stock
mainline kernel runs; [`examples/linux-allwinner-r16`](../examples/linux-allwinner-r16/README.md)
builds one with a static PID 1. Only your own images are
accepted: no vendor boot directory, and no `sid16.bin`. It needs the
emulation options at launch. One emulated Linux runs at a time.
Read [linux-boot.md](linux-boot.md) (resource `sweepersim://linux-boot`) first:
it lists the devices that exist.

`sim_run`, `sim_step`, `session_replay`, `batch_run` (and each of its rows),
step exports and `firmware_replay` report `wall_ms`, the host time, and
`wall_rate`, virtual seconds per host second. A run started with `wait=false`
reports them in `session_status` once it has stopped. These are the only
figures that differ between equal runs.

## Models

`roborock_s50` is the reference: boards, the built-in demo libraries and the
dock are its own. `roborock_s6_pure` and `xiaomi_mijia_g1_mjstg1` run your
`sil_library` artifacts; their geometry is in `sweepersim://robot/<id>.sdf`.
A non-zero `seed` re-draws the IMU noise (off in the shipped robots) and
reaches v2 libraries in their config; nothing else is random.

## Faults and world changes

`input_send {"kind":"fault","fault":F,"target":T}`, with `values`, `at_ms`
(virtual time, default now), `for_ms` (then it ends) and `active:false` (end
it now). All act where the real cause would: at a joint, a sensor's optics or
a pin. They are deterministic, replayed by `session_replay`, available in
`batch_run` scenarios (`faults`, or `inputs` of kind `fault`) and recorded as `disturbance` events.

| Fault | Targets | Effect |
| --- | --- | --- |
| `lift` | `robot` | A hand holds the robot 0.12 m up: wheels hang and spin, floor sensors see nothing |
| `place` | `robot` | Put down, or move (kidnap), to `x`, `y`, `yaw` of the scene |
| `push` | `robot` | `force_x`, `force_y` newtons in the scene frame, at most 100 |
| `bin_removed` | `bin` | The bin switch (board view only) |
| `cap_pressed` | `lidar_cap` | The turret cap switch |
| `wheel_stall` | `wheel_left`, `wheel_right` | Gearbox clamped: stall current, no rotation |
| `wheel_free` | same | Motor winding open: no torque, no current |
| `encoder_disconnected` | same | No pulses |
| `bumper_stuck` | `bumper_left`, `bumper_right` | Reads `closed` (default 1) or 0 |
| `sensor_dark`, `sensor_blocked` | `cliff_0`..`cliff_3`, `wall`, `dock_ir_left`, `dock_ir_top`, `dock_ir_right`, `lidar` | Nothing received, or something at point-blank range (infrared receivers and lidar: nothing either way) |
| `imu_bias` | `imu` | `gyro_x..z` rad/s, `accel_x..z` m/s^2 added |
| `imu_noise` | `imu` | White noise `gyro_rms`, `accel_rms` from `seed` |

`session_create` takes `battery_soc` (0..1) for the charge at time 0; batch
scenarios too. On a board `lift`, `place`, `push` and the sensor faults act on
the same physics and pins. Faults on the lidar, IMU and floor sensors also
reach plain v1 libraries. A session with a processor link also takes
`link_drop`, `link_duplicate`, `link_reorder`, `link_corrupt`, `link_delay`
and `link_silence` on `link_ap_to_mcu`, `link_mcu_to_ap` or `link_both`, and
every software-in-the-loop session takes `processor_halt` on `ap` or `mcu`
([firmware-interface.md](firmware-interface.md)). Not offered: faults on the
supply rails or on the processor link of a board.

## Scenes

`room` (4 x 3 m), `dock_room` (5 x 5 m with a dock), `house` (the default
house), `house_dock`. Every scene, built-in or yours, can be read two ways:

- `sweepersim://scene/<id>`: a text drawing. `#` wall, `.` floor, `S` start,
  `D` dock, `c` carpet, `t` tile, `m` other floor material, `=` strip or
  threshold, `~` soft furniture, `v` drop, `n` overhang, `o` leg.
- `sweepersim://scene/<id>.json`: `{id, legend, note, scene}`, where `scene`
  has the form `scene_register` takes. Use it to find the rugs, strips, soft
  furniture and legs of the house and to drive at them on purpose.

For a built-in scene the data is a description, read from its own files. The
house's mesh is more detailed: `legs`, `overhangs` and `thresholds` are
bounding shapes of its parts, surface outlines that are not rectangles are cut
to 5 cm cells, parts inside a soft body (its frame) are left out, and registering
the data gives an approximation.

`scene_register {"id":"mine","scene":{...}}` takes either rectangles
(`width_m`, `height_m`, `cell_m`, `walls`; border walls are added) or a grid
(`width`, `height`, `cell`, `grid`), with `start_pose`, an optional `dock` and:

| Member | Items | Range and default |
| --- | --- | --- |
| `walls` (rectangle form) | `[x0,y0,x1,y1]` | 0.5 m high |
| `doors` | `[x0,y0,x1,y1]` | openings cut through walls, never the border; no door moves |
| `surfaces` | `{rect, material?, height_m?, bevel_m?}` | `material` `laminate_wood` (the floor elsewhere), `dry_tile`, `wet_tile_mop`, `low_pile_carpet` (default), `metal`, `concrete`; `height_m` 0..0.03 (0) raises it as a rug |
| `thresholds` | `{from, to, height_m, width_m?, bevel_m?, material?}` | height 0.001..0.05, width 0.035; the S50 model is rated for 0.02 |
| `legs` | `{at, radius_m, height_m?}` | radius 0.004..0.15, height 0.4 |
| `overhangs` | `{rect, clearance_m, thickness_m?}` | an S50 passes under a clearance above about 0.097 |
| `drops` | `{rect}` | no floor, 0.18 m deep |
| `soft` | `{kind, at, size_m?, yaw?}` | `kind` `sofa` or `beanbag`; material values are estimates ([soft.md](soft.md)) |

Anything else is an error: a member the engine has no use for is never
ignored. Surfaces change the drive wheels' friction, not what the sensors see.
A scene with any of surfaces, thresholds, legs, overhangs or drops is built as
a mesh ([surface.md](surface.md)); walls, a dock and soft bodies alone stay a
grid. A grid's single step edge (`drop`) cannot be mixed with these; give
`drops`. The robot's passing height (0.097 m) and the lidar plane (0.088 m)
are nominal estimates, used to decide what counts as reachable floor and as
a wall of the firmware's map.

## Evaluation

`run_evaluate` compares the true trajectory with the floor plan: swept
coverage of the reachable floor (a disc of radius 0.175 m by default, the
body, not the brush), distance, bumper and cliff events, odometry error of
`@pose`, the map of `@map`, pose relative to the dock, time per `@phase`.
These are estimates from the floor plan, not measurements of a real robot.
With the board I/O extension or on a board, `battery` reports the state of
charge, charging time and dock contact; the pack's figures are the model's,
not measured on a particular robot.

`map` has `occupied_precision`, `free_accuracy` and `wall_recall` (ratios) and
distances in metres: `wall_error_rms_m` and `wall_error_p95_m` are the root
mean square and 95th percentile distance from the centres of the map's `#`
cells to the nearest true wall face. `aligned` holds the same after the rigid
offset that fits best, and the offset itself: turn the map by `yaw_rad` about
the start position, then shift it by `dx_m`, `dy_m` (scene axes). It is
searched within 0.5 m and 15 degrees. A large error with a small aligned one
is a good map in a shifted frame. Both are null below 20 occupied cells. Cell
centres and the 5 cm floor plan limit the accuracy to a few centimetres.

`dock.distance_m` and `dock.heading_error_rad` (also `dock` in `robot_state`)
are against the pose of a seated S50, 0.232 m in front of the station facing
it: both are 0 when perfectly docked. `from_station_origin_m` and
`from_station_outward_heading_rad` are against the station's own origin.

### Assertions

`run_evaluate` and each `batch_run` scenario take `assert`, a list; each item
is one of these, and each result says what was `seen`.

| Item | Passes when |
| --- | --- |
| `{metric, op, value}` | a number of the metrics, by dotted name (`coverage.fraction`, `map.aligned.wall_error_rms_m`) |
| `{event, which?, op?, value?, from_ms?, to_ms?}` | the count of events of a kind (`bumper`, `cliff`, `key`, `board`, `disturbance`, ...), by default at least 1; a contact counts when it closes; `which` is a side, key, board switch or fault target |
| `{console, op?, value?, from_ms?, to_ms?}` | the count of printed lines holding the text, by default at least 1 |
| `{still_after_ms, tolerance_m?}` | from then to the end it moves at most 0.01 m and turns at most 0.05 rad; the run must go on past that time |
| `{pose_within: {x, y, radius_m, yaw?, yaw_tolerance_rad?}}` | it ends there |
| `{docked: true}`, `{charging: true}` | the dock contacts or the charger are so at the end; fails in a session without the board I/O extension |
| `{phase_order: [names]}` | the `@phase` lines appear in this order (others may lie between) |

### Batches

`batch_run` copies every artifact when it starts, so a rebuild during a batch
cannot mix builds; the reply's `artifacts` give the digests. `parallel` runs
that many scenarios at once: 1 by default, at most half the host's cores (and
at least 2); one emulated Linux only ever runs alone. The rows are in the
order of the scenarios and equal those of a sequential batch but for host
times. A scenario's `inputs` take every kind `input_send` does: buttons
`{at_ms, button, hold_ms}`, faults `{at_ms, kind:"fault", fault, target,
values, for_ms}` and, on a board, `{at_ms, kind:"uart", text}`. `until` stops
a scenario only after its last button press. A malformed scenario refuses the
whole batch before anything runs.

## Limits

One open session; 4 h of virtual time per session or batch; 1 h per
`sim_run`; conditions checked every 10 ms; 64 inputs (faults included) per session; 32 kept
runs, artifacts, scenes and batch scenarios; 16 MiB of console per session;
64 KiB per request line.

## Protocol

One UTF-8 JSON-RPC message per line. Both revisions are supported and pinned
in the [offline fixtures](../crates/sim-core/tests/mcp/contract.json):

- [2026-07-28](https://modelcontextprotocol.io/specification/2026-07-28/basic/versioning):
  send the metadata of the
  [discovery request](../crates/sim-core/tests/mcp/2026-07-28/discover.json)
  in every request.
- [2025-11-25](https://modelcontextprotocol.io/specification/2025-11-25/basic/lifecycle):
  send [initialize](../crates/sim-core/tests/mcp/2025-11-25/initialize.json),
  then `notifications/initialized`.

Methods: `ping`, `tools/list`, `tools/call`, `resources/list`,
`resources/templates/list`, `resources/read`, `prompts/list`, `prompts/get`.
A `tools/call` with `_meta.progressToken` receives progress notifications;
`notifications/cancelled` pauses the run in progress. Closing standard input
ends the server and its session.

## Tests

```sh
cargo test --locked --offline --release -p sim-core --features mcp --test mcp --test mcp_bench --test mcp_dream --test mcp_faults --test mcp_world --test sil_interface
```

Build the three artifacts above first, into the same target directory.
