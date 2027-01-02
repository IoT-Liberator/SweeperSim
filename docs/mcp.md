# SweeperSim as an MCP server: a test bench for robot firmware

`sweepersim mcp` lets an AI agent, or any MCP client, develop robot vacuum
firmware: build and load libraries, drive simulated time, read what the firmware
sees, judge the result against ground truth and keep a regression suite. It runs
headless on the same engine as `sweepersim run` and the apps. The contract of a
firmware library (inputs, outputs, timing, the link between processors,
recording and replay) is [firmware-interface.md](firmware-interface.md)
(resource `sweepersim://firmware-interface`).

Over MCP this page is resource `sweepersim://guide`.

## Start the server (the owner's part)

The server is `sweepersim mcp`, which every package holds; [the user guide](user-guide.md#the-command-line-in-the-packages) says where. An MCP client starts it itself. In the usual form of a client's configuration, with the paths made your own:

macOS:

```json
{"mcpServers": {"sweepersim": {
  "command": "/Applications/SweeperSim.app/Contents/Resources/bin/sweepersim",
  "args": ["mcp", "--robot", "roborock_s50", "--workspace", "/Users/you/firmware", "--allow-code"]}}}
```

Windows (name the program: many clients cannot start a `.cmd`):

```json
{"mcpServers": {"sweepersim": {
  "command": "C:\\Users\\you\\AppData\\Local\\Programs\\SweeperSim\\sweepersim-cli.exe",
  "args": ["mcp", "--robot", "roborock_s50", "--workspace", "C:\\Users\\you\\firmware", "--allow-code"]}}}
```

Linux, Flatpak:

```json
{"mcpServers": {"sweepersim": {
  "command": "flatpak",
  "args": ["run", "--filesystem=/home/you/firmware", "--command=sweepersim", "org.iot_liberator.SweeperSim",
           "mcp", "--robot", "roborock_s50", "--workspace", "/home/you/firmware", "--allow-code"]}}}
```

The sandbox shows the server only the folders `--filesystem` names, so the workspace, your libraries, images and robot files must lie in them. It has no compiler: the client builds outside and registers the result. A library that needs a newer C library than GNOME Platform 51 has does not load.

Linux, AppImage, with the link named `sweepersim`:

```json
{"mcpServers": {"sweepersim": {
  "command": "/home/you/.local/bin/sweepersim",
  "args": ["mcp", "--robot", "roborock_s50", "--workspace", "/home/you/firmware", "--allow-code"]}}}
```

### From source

```sh
cargo build --locked --release -p sweepersim-engine --bin sweepersim
cargo build --locked --release --manifest-path examples/sweep/Cargo.toml --target-dir target -p sweep-s50 -p sweep-k10plus
cargo build --locked --release -p minimal-universal
target/release/sweepersim mcp --robot roborock_s50 --workspace /path/to/firmware-project --allow-code
```

The second and third commands are optional. They build the demo libraries, which
the server finds beside its executable.

| Option | Effect |
| --- | --- |
| `--robot ID` or `--robot FILE.sdf` | At least one; repeatable. `ID` is one built-in robot (`roborock_s50`, `roborock_s6_pure`, `xiaomi_mijia_g1_mjstg1`, `switchbot_k10_plus`). A file is your own robot, offered under its model name. |
| `--workspace DIR` | The only directory a client can read or write. Paths in tool calls are relative to it. |
| `--allow-code` | With a workspace: the client may register and run its own builds. |
| `--processor SLOT=library:FILE` | The owner's firmware libraries, repeatable, offered as `owner_SLOT`. |
| `--unicorn-library F --shim-dir D [--unicorn-worker F]` | Enables emulated Linux. |
| `--own-mcu-image FILE` | An MCU image the owner declares their own (repeatable), offered as `owner_mcu_image`, `owner_mcu_image2`, ... Only these can be read back with `mcu_inspect`. |
| `--hang-timeout-s N` | Real seconds without progress before a firmware is killed, 1..600 (default 10; boards get six times that). A start gets 30 s more, the time a library may take to load. |

`--allow-code` runs the client's code with the owner's user rights. Each session
runs in its own process, with a cleared environment, so a crash or hang does not
take the server down. That process is **not a sandbox**: it can read and write
whatever the owner can. Enable it only for code you would run yourself. The
server speaks only over standard input and output and opens no network listener.

## The loop

1. `sim_catalog`, then read `sweepersim://firmware-names` and
   `sweepersim://abi/sweepersim_firmware.h` (`resource_read` if the client has no
   resources).
2. `firmware_template {"directory":"fw"}` writes a starter crate. Build it with
   `cargo build --release --manifest-path fw/Cargo.toml` from the workspace root.
3. `firmware_register {"id":"mine","kind":"firmware_library","path":"fw/target/release/libmy_firmware.dylib"}`
   (`.so` on Linux, `my_firmware.dll` on Windows).
4. `session_create {"model":"roborock_s50","scene":"bathroom","slots":{"all":"mine"}}`.
5. `input_send {..., "kind":"button","button":"start","hold":"200ms"}`.
6. `sim_run {..., "for_ms":60000, "until":[{"type":"contact"}]}`.
7. `robot_state`, `console_read`, `events_read`, `telemetry_query`, `render`,
   `run_evaluate`.
8. Change the code, rebuild, then `session_reset` (same session, new build) or
   `session_replay` (same inputs; says whether behaviour changed).
9. Keep the checks in a `batch_run` call.

Calls that act on a session take `session`, and most also `generation`, both
from the session's replies. Times are virtual: `clock.committed_ns` is a decimal
string. True yaw is not wrapped to one turn. Runs are deterministic: the same
artifacts, scene and calls give the same results, and `session_status` returns a
`digest` of the run to check it. A virtualised
processor (RK3308 on a Mac, under [Firmware](#firmware)) is the exception.

## Tools

`tools/list` gives the exact schemas. Below, `?` marks an optional argument.

| Tool | Arguments, defaults | Does |
| --- | --- | --- |
| `sim_catalog` | `model?` | Robots with their slots and the slots each packaged library fills, sensors, what is not modelled, faults, scenes, artifacts, limits, permissions. |
| `resource_read` | `uri`, `offset?`, `limit?` (characters; 24000, at most 32000) | Read a built-in document. |
| `firmware_template` | `directory` | Write a starter crate into the workspace. |
| `firmware_register` | `id`, `kind`, `path`, `kernel?` | Register a build. The file is read again at every new session. |
| `scene_register` | `id`, and `scene` or `path` | Add a world. |
| `session_create` | `model`, `scene`, `slots`, `start_now?` (true), `start_pose?`, `seed?` (0), `battery_soc?`, `link?`, `record_inputs?`; boards: `duration_ms?` (60000), `sync?` `parallel` (default) or `serial` | Open a session at time 0. By default it is initialized and paused. Set `start_now:false` to defer initialization. |
| `session_start` | `session`, `generation` | Initialize a session created with `start_now:false`. It remains paused at time 0. |
| `session_status` | `session?`, `input_tickets?`, `wait_ms?` (at most 60000) | The open session and kept runs; with `session`, its state, digest, last stop and failure. |
| `session_reset` | `session`, `generation` | Same session at time 0 with the current builds, as a new generation. Persistent storage survives. |
| `session_replay` | `session` or `run`, `upto_ms?` | The same inputs on a new session. A given `session` is closed and kept first. |
| `session_close` | `session`, `generation?` | Destroy the session; its recording is kept as a run. |
| `sim_step` | `session`, `generation`, `unit:"native_tick"`, `count?` (1, at most 10000) | Advance by steps of 1 ms. |
| `sim_run` | `session`, `generation`, `for_ms?`, `until?`, `wait?` (true) | Advance until the time passes or a condition holds. |
| `sim_pause` | `session` | Stop a run started with `wait:false`. |
| `input_send` | `session`, `generation`, `kind` `button`, `uart`, `drive`, `command` or `fault` | Press `start`, `dock`, `spot` or `cap` for `hold` (required, such as `200ms`, at most 1h); send `text` or `bytes_hex` (1..512 bytes) to a board, `port?` naming the input; ask the microcontroller alone to drive at `forward_m_s` and `yaw_rad_s`, held to the robot's own limits; give a `command` of the robot's phone app, an id of its `commands` in `sim_catalog` (the K10+'s `clean` and `dock`, in a session of its flash image); or a [fault](#faults-and-world-changes). `at_ms?` defaults to now. |
| `mcu_inspect` | `session`, `generation`, `what` `registers` or `memory`, `address?`, `bytes?` (at most 4096) | Read the MCU of a paused board. |
| `robot_state` | `session`, `layers?` of `truth`, `sensors`, `actuators`, `board`, `link` (all) | The latest state. Ground truth is separate from what the firmware sees. |
| `events_read` | `session` or `run`, `after?`, `limit?` (100, at most 500), `kinds?` | Paged events; pass `next` as `after`. |
| `console_read` | `session` or `run`, `after?`, `limit?` (50, at most 500), `contains?` | Printed lines; without `after`, the last ones. |
| `telemetry_query` | `session` or `run`, `fields?` (x, y, yaw, wheel.left.speed, wheel.right.speed, bumper), `from_ms?`, `to_ms?`, `max_points?` (100, at most 2000) | Decimated samples, one per 10 ms. Board sessions have only the true pose. |
| `render` | `session` or `run`, `view?` `top` (default), `coverage`, `scan`, `map`; `format?` `png` (default) or `svg`; `max_px?` (640; 64..1600, png only); `save_as?` | A picture. An SVG over 200000 bytes needs `save_as`. |
| `run_evaluate` | `session` or `run`, `radius_m?` (0.02..1), `assert?` | Metrics and pass or fail. |
| `run_compare` | `a`, `b` (run ids or the open session) | Metrics side by side and where the paths diverged. |
| `run_export` | `path`, `session` or `run`, `what?` `record` (default) or `steps` | Write a run as newline-delimited JSON. `steps` takes a kept `run` (with `slot?`, `from_ms?`, `to_ms?`), runs it again and writes every step's inputs and outputs. |
| `batch_run` | `slots`, `scenarios`, `model?`, `link?`, `parallel?` | Scenarios with assertions and a pass/fail table. |
| `firmware_replay` | `recording`, `slots` | Feed an input recording to new builds; the first step and field that differ. |

An argument outside a schema is JSON-RPC error -32602 with the reason. One that
the schema knows but this call does not use (`for_ms` on a button, `sync` in
a session of firmware libraries, `max_px` for an SVG) is `invalid_argument`. A refused or
failed operation returns `isError` with
`{"error":{"code","message","hint"?,"details"?}}`.

| Code | Meaning |
| --- | --- |
| `invalid_argument` | A value names nothing or is out of range; the hint lists what exists. |
| `invalid_state` | Not possible now (not started, run in progress, failed session). |
| `unsupported` | This kind of session, robot or server cannot do it. |
| `processor_slots`, `processor_missing`, `mixed_firmware_library`, `board_not_emulated`, `chip_not_emulated`, `tightly_coupled` | The robot does not run with this set of processors; the message says why. |
| `limit_exceeded` | See [limits](#limits). |
| `permission_denied` | Needs a launch option, or a path leaves the workspace. |
| `unknown_session`, `unknown_ticket`, `unknown_run`, `stale`, `not_found` | The handle is gone or wrong. |
| `firmware_error` | The library was rejected at load, returned non-zero or wrote an invalid command. |
| `firmware_crashed` | The process running it died. `details` holds the cause, the last virtual time and the console tail. |
| `firmware_hung` | No progress within the watchdog time. |
| `backend_failure`, `io_error` | The server could not do its part. |

After a crash, hang or firmware error the session is `failed`: its recording
stays readable, and `session_reset` loads the current build again.

## Resources

`resources/list` and `sim_catalog` name them all. Besides this guide they are:
`sweepersim://firmware-interface`; `sweepersim://firmware-names`, every name a
robot can list; `sweepersim://linux-boot`; the two C headers under
`sweepersim://abi/`; example libraries under `sweepersim://example/`; the robot
descriptions (`sweepersim://robot/<id>.sdf`); the dock
(`sweepersim://dock/roborock_s50.sdf`, `sweepersim://dock/switchbot_k10_plus.sdf`); and the [scenes](#scenes).

Prompts: `write_firmware`, `debug_crash`, `bringup_linux`.

## Firmware

Artifact kinds are `firmware_library`, `register_library`, `mcu_image` and
`linux_boot`. A session takes a `firmware_library` for each processor, or one
in the slot `all`, or a board. A library fills only the slots it says it can
be: `session_create` refuses another and says what to write.

**Firmware** (`firmware_library`): a dynamic library called once per 1 ms with
what its processor has on the robot; no processor is emulated. It exports
`sweepersim_firmware` ([firmware-interface.md](firmware-interface.md)). The
bytes it sends to the port `console` are the console; the `@pose`, `@map` and
`@phase` lines there feed the evaluation.

**Board** (`roborock_s50` only, each processor chosen on its own):

| Slot | Kinds |
| --- | --- |
| `ap` | `register_library` (a library on the Allwinner R16 register bus), `linux_boot` (your Linux on the emulated R16) |
| `mcu` | `register_library` (on the STM32F103 register bus), `mcu_image` (raw flash image, emulated Cortex-M3) |

`sim_run` without `for_ms` runs a board to its `duration_ms`; with `for_ms`, or
`sim_step`, it pauses at the first processor slice at or after that time. Board
sessions publish the true pose, bus bytes, console lines and the board's sensor
view (`robot_state` layer `board`, refreshed about every 50 ms), not sensor
frames. `uart` input goes to the application processor's serial console, or to
the `port` it names. A session of the `mcu` slot alone takes `port`
`mcu.usart1.rx` or `mcu.usart2.rx`, `drive`, and the faults `place`,
`bin_removed` and `cap_pressed`.
`mcu_inspect` works only for an image named by `--own-mcu-image`; a client's
copy is refused. There are no breakpoints or instruction steps.

**Linux** (`linux_boot`) needs the emulation options at launch. `path` is one of:

- A workspace directory holding `params`, `fex.bin`, `flat.cpio` (your root file
  system) and `app/start`, with `kernel` naming your ARM `zImage` or `Image`.
  With a device tree as `params` a stock mainline kernel runs;
  [`examples/linux-s50`](../examples/linux-s50/README.md)
  builds one.
- A whole-disk flash image file. It is not copied: **the emulated robot writes
  to it**, so keep a backup.

A robot whose one processor does both (chip RK3308) takes `linux_boot` in that
slot and needs no emulation options. It is virtualised where the computer can
(a Mac with Apple silicon), and two runs of one input then differ; elsewhere it
is emulated, several times slower, and repeats. `path` is a flash image file as above, or
your arm64 `Image`, with `tree` naming its device tree and optionally `initrd`.
On a Mac the `sweepersim-hypervisor-worker` beside `sweepersim` must be signed
once after each build, from the checkout:

```sh
codesign --force --sign - --entitlements crates/hypervisor-worker/entitlements.plist \
    target/release/sweepersim-hypervisor-worker
```

A `sid16.bin` in or beside it is refused. Read [linux-boot.md](linux-boot.md)
(resource `sweepersim://linux-boot`) first: it lists the devices that exist.

Calls that advance time report `wall_ms`, the host time, and `wall_rate`,
virtual seconds per host second (a `wait:false` run reports them in
`session_status` once stopped). Only these differ between equal runs.

## Conditions

`sim_run` and batch scenarios take `until`, at most 8 of:

`{type:contact}`, `{type:cliff}`, `{type:position,x,y,radius_m}`,
`{type:distance,meters}`, `{type:stationary,for_ms}`, `{type:console,text}`,
`{type:charging}`, `{type:docked}`, `{type:battery_soc,at_least|at_most}`.

The last three need a charging station or a board. A session of firmware
libraries runs 10000 ms without `for_ms` and checks every 10 ms. A board takes only
`console`, `charging`, `docked` and `battery_soc`, checked every 100 ms.

## Models

`roborock_s50` is the reference: boards, the demo libraries and the dock are its
own. `roborock_s6_pure` and `xiaomi_mijia_g1_mjstg1` run your `firmware_library`
artifacts. A robot with one processor, such as `switchbot_k10_plus`, takes that
slot only; `sim_catalog` lists what it does not model. A non-zero `seed`
re-draws the IMU noise and is told to the libraries.

An option the chosen robot does not use is refused by name: a non-zero `seed` on
an emulated S50, `sync: "serial"` on a K10+ or on an S50 whose microcontroller
runs alone.

## Faults and world changes

`input_send {"kind":"fault","fault":F,"target":T}`, with `values`, `at_ms`
(virtual time, default now), `for_ms` (then it ends) and `active:false` (end it
now). `session_replay` repeats them, batch scenarios take them (`faults`, or
`inputs` of kind `fault`), and they are recorded as `disturbance` events.

| Fault | Targets | Effect |
| --- | --- | --- |
| `lift` | `robot` | Held 0.12 m up: wheels hang and spin, floor sensors see nothing |
| `place` | `robot` | Put down, or moved (kidnap), to `x`, `y`, `yaw` of the scene |
| `push` | `robot` | `force_x`, `force_y` newtons in the scene frame, at most 100 |
| `bin_removed` | `bin` | The dust bin taken out |
| `cloth_fitted`, `tank_fitted` | `cloth`, `tank` | The mop cloth or the water tank put on, on a robot with a switch for it (`switchbot_k10_plus`); both are off when a run starts |
| `cap_pressed` | `cap` | The turret cap switch |
| `wheel_stall` | `wheel.left`, `wheel.right` | Gearbox clamped: stall current, no rotation |
| `wheel_free` | same | Motor winding open: no torque, no current |
| `encoder_disconnected` | same | No pulses |
| `bumper_stuck` | `bumper.left`, `bumper.right` | Reads `closed` (default 1) or 0 |
| `sensor_dark`, `sensor_blocked` | a floor sensor's name (such as `cliff_front_left`), `wall_follow`, `dock_ir.left`, `dock_ir.top`, `dock_ir.right`, `lidar` | Nothing received, or something at point-blank range (infrared receivers and lidar: nothing either way). On a K10+ `dock_ir.top` is the receiver on the right side |
| `imu_bias` | `imu` | `gyro_x..z` rad/s, `accel_x..z` m/s^2 added |
| `imu_noise` | `imu` | White noise `gyro_rms`, `accel_rms` from `seed` |
| `processor_halt` | `ap`, `mcu` | That library is not called (firmware libraries) |
| `link_drop`, `link_duplicate`, `link_reorder`, `link_corrupt`, `link_delay`, `link_silence` | `link_ap_to_mcu`, `link_mcu_to_ap`, `link_both` | Sessions with a processor link; `probability` (default 1), `delay_ms` |

On a board, `lift`, `place`, `push` and the sensor faults act on the same
physics and pins. There are no faults on the supply rails or on a board's
processor link.

## Scenes

`dock_room` (5 x 5 m with a dock), `house` (the default house), `house_dock`,
and every other [packaged scene](scene-format.md#packaged-scenes), such as
`bathroom`, under its file's name. Every scene can be read two ways:

- `sweepersim://scene/<id>`: a text drawing. `#` wall, `.` floor, `?` outside,
  `S` start, `D` dock, `c` carpet, `t` tile, `m` other floor material, `=` strip
  or threshold, `~` soft furniture, `v` drop, `n` overhang, `o` leg.
- `sweepersim://scene/<id>.json`: `{id, legend, note, scene}`, where `scene` has
  the form `scene_register` takes.

For a built-in scene the data only approximates the scene that runs: the house's
legs, overhangs and thresholds are bounding shapes, other outlines are cut to
the 5 cm cells, and parts inside a soft body are left out.

`scene_register {"id":"mine","scene":{...}}` takes rectangles (`width_m`,
`height_m` 0.5..50, `cell_m` 0.01..0.5, default 0.05, `walls`; border walls are
added) or a grid (`width`, `height`, `cell`, `grid`), with `start_pose`, an
optional `dock` and:

| Member | Items | Range and default |
| --- | --- | --- |
| `walls` (rectangle form) | `[x0,y0,x1,y1]` | 0.5 m high |
| `doors` | `[x0,y0,x1,y1]` | openings cut through walls, never the border; no door moves |
| `surfaces` | `{rect, material?, height_m?, bevel_m?}` | `material` `laminate_wood` (the floor elsewhere), `dry_tile`, `wet_tile_mop`, `low_pile_carpet` (default), `metal`, `concrete`; `height_m` 0..0.03 (0) raises it as a rug |
| `thresholds` | `{from, to, height_m, width_m?, bevel_m?, material?}` | height 0.001..0.05, width 0.035; the S50 model is rated for 0.02 |
| `legs` | `{at, radius_m, height_m?}` | radius 0.004..0.15, height 0.4 |
| `overhangs` | `{rect, clearance_m, thickness_m?}` | a robot passes under a clearance above its height, about 0.097 for the S50 |
| `drops` | `{rect}` | no floor, 0.18 m deep |
| `soft` | `{kind, at, size_m?, yaw?}` | `kind` `sofa` or `beanbag`; material values are estimates ([physics-models.md](physics-models.md)) |
| `glass` | `{from, to, bottom_m?, height_m?, width_m?}` | a pane: bottom 0, height 0.02..2.5 (0.5), width 0.003..0.1 (0.008); [what the scanner sees of it](physics-models.md#glass) |

Any other member is an error. A material sets the drive wheels' friction.
Surfaces, thresholds, legs, overhangs and drops make the scene a mesh
([scene-format.md](scene-format.md)). A grid's single step edge (`drop`) cannot
be mixed with them; give `drops`.

The robot's description decides what a registered scene means to it: the floor
it can reach (its shell's radius and height) and what counts as wall (the height
of its scanner). `scene_register` checks the scene with the server's first
`--robot`, and each session with its own.

## Evaluation

`run_evaluate` compares the true trajectory with the floor plan: swept coverage
of the reachable floor (a disc of the shell's radius unless `radius_m` is given:
the body, not the brush), distance, speed, seconds in which a drive wheel slipped
(`wheel_slip_s`), bumper and cliff events, odometry error of
`@pose`, the map of `@map`, pose relative to the dock, time per `@phase`. These
are estimates from the floor plan, not measurements of a real robot. On a robot
with a charging side or on a board, `battery` reports the state of charge,
charging time and dock contact; the pack's figures are the model's.

`map` has `occupied_precision`, `free_accuracy` and `wall_recall` (ratios) and
distances in metres: `wall_error_rms_m` and `wall_error_p95_m` are the RMS and
95th percentile distance from the centres of the map's `#` cells to the nearest
true wall face. `aligned` holds the same after the best rigid offset, and the
offset itself: turn the map by `yaw_rad` about the start position, then shift it
by `dx_m`, `dy_m` (scene axes). It is searched within 0.5 m and 15 degrees. A
large error with a small aligned one is a good map in a shifted frame. Both are
null below 20 occupied cells.

`dock.distance_m` and `dock.heading_error_rad` (also `dock` in `robot_state`)
are against the pose of the seated robot, facing the station with its charging
contacts on the station's: both are 0 when perfectly docked.
`from_station_origin_m` and `from_station_outward_heading_rad` are against the
station's own origin. `dock` is null without a station in the scene, and on a
robot whose description does not place its
charging contacts.

### Assertions

`run_evaluate` and each batch scenario take `assert`, a list. Each item is one
of these, and each result says what was `seen`.

| Item | Passes when |
| --- | --- |
| `{metric, op, value}` | a number of the metrics, by dotted name (`coverage.fraction`, `map.aligned.wall_error_rms_m`), compares true; `op` is `>=`, `<=`, `>`, `<` or `==` |
| `{event, which?, op?, value?, from_ms?, to_ms?}` | the count of events of a kind (`bumper`, `cliff`, `key`, `board`, `disturbance`, ...), by default at least 1; a contact counts when it closes; `which` is a side, key, board switch or fault target |
| `{console, op?, value?, from_ms?, to_ms?}` | the count of printed lines holding the text, by default at least 1 |
| `{still_after_ms, tolerance_m?}` | from then to the end it moves at most 0.01 m and turns at most 0.05 rad; the run must go on past that time |
| `{pose_within: {x, y, radius_m, yaw?, yaw_tolerance_rad?}}` | it ends there |
| `{docked: true}`, `{charging: true}` | the dock contacts or the charger are so at the end; fails on a robot without charging contacts of its own |
| `{phase_order: [names]}` | the `@phase` lines appear in this order (others may lie between) |

### Batches

A scenario is `{name?, scene, duration_ms, start_pose?, seed?, battery_soc?,
inputs?, faults?, until?, assert?}`. Its `inputs` are buttons
`{at_ms, button, hold_ms}` (200 ms by default), faults
`{at_ms, kind:"fault", fault, target, values, for_ms}` and, on a board,
`{at_ms, kind:"uart", text}`. `until` stops a scenario only after its last
button press. A malformed scenario refuses the whole batch before anything runs,
and no session may be open.

`batch_run` copies every artifact when it starts, so a rebuild during a batch
cannot mix builds; a flash image is not copied. The reply's `artifacts` give the
digests. `parallel` runs that many scenarios at once: 1 by default, at most half
the host's cores (and at least 2); emulated Linux only ever runs alone. Rows are
in the order of the scenarios and equal those of a sequential batch but for host
times.

## Limits

- One open session.
- 4 h of virtual time per session or batch; 1 h per `for_ms` or batch scenario.
- 64 inputs (faults included) per session.
- 32 batch scenarios; 32 each of kept runs, artifacts and scenes, the built-in
  ones included.
- 16 MiB of console per session; the last 20000 lines and the first 100000
  events are kept.
- 64 KiB per request line.

## Protocol

One UTF-8 JSON-RPC message per line. Two revisions are supported, with
[offline fixtures](../crates/engine/tests/mcp/contract.json):

- [2026-07-28](https://modelcontextprotocol.io/specification/2026-07-28/basic/versioning):
  send the metadata of the
  [discovery request](../crates/engine/tests/mcp/2026-07-28/discover.json)
  in every request.
- [2025-11-25](https://modelcontextprotocol.io/specification/2025-11-25/basic/lifecycle):
  send [initialize](../crates/engine/tests/mcp/2025-11-25/initialize.json),
  then `notifications/initialized`.

Methods: `ping`, `server/discover`, `tools/list`, `tools/call`,
`resources/list`, `resources/templates/list`, `resources/read`, `prompts/list`,
`prompts/get`. A `tools/call` with `_meta.progressToken` receives progress
notifications; `notifications/cancelled` pauses the run in progress. Closing
standard input ends the server and its session.

## Tests

```sh
cargo test --locked --release -p sweepersim-engine --test mcp --test mcp_bench --test mcp_firmware_job --test mcp_faults --test mcp_world --test firmware_sessions
```

Build the demo libraries above first, into the same target directory.
