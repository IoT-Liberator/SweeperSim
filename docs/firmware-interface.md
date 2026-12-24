# Firmware interface: software in the loop

The contract between a firmware built as a host library and the simulator
(SweeperSim). C: [sil.h](../crates/sweepersim-sil/include/sil.h). Rust: the crate
[sweepersim-sil](../crates/sweepersim-sil), which has no dependencies, holds
the headers too and is what the engine itself is built against; depend on it
instead of copying structs (`default-features = false` for a `no_std` build). Board sessions, where processors or their
registers are emulated, are a different interface
([node.h](../crates/sweepersim-sil/include/node.h), [mcp.md](mcp.md)).

Over MCP this page is `sweepersim://firmware-interface`.

## Robots and processors

| Robot | Processors | Libraries (slot: role) |
| --- | --- | --- |
| `roborock_s50`, `roborock_s6_pure`, `xiaomi_mijia_g1_mjstg1` | two | `ap`: 2 (navigation), `mcu`: 1 |
| a robot whose one application processor drives the wheels ("direct AP") | one | `ap`: 3 |

The owner names the robots at launch: `sweepersim mcp --robot roborock_s50`
(one built-in robot) and `--robot FILE.sdf` (repeatable) for their own. A
file states its processors in `sim:processors`; it is direct-AP when its one
processor has `role="both"`. A file without `sim:processors` is refused, with
the lines to add. The server does not hand out an owner's file;
`sim_catalog` states its lidar, body radius, floor sensors and what is not
modelled. On the command line it is `sweepersim run --robot FILE.sdf
--navigation-library LIB`, without `--mcu-library`.

## Quick start

`Cargo.toml` (adjust the path to your copy of the simulator's sources):

```toml
[package]
name = "my-firmware"
version = "0.1.0"
edition = "2021"
[lib]
crate-type = ["cdylib"]
[dependencies]
sweepersim-sil = { path = "../sweepersim/crates/sweepersim-sil" }
[workspace]
```

`src/lib.rs`, one library for every role:

```rust
use std::ffi::c_void;
use sweepersim_sil::{link, v2, DIRECT, DUTY, MCU, NAVIGATION, VELOCITY};

struct State { role: u32, sender: link::Sender, go: bool }

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_create(config: *const v2::Config) -> *mut c_void {
    let config = &*config;
    Box::into_raw(Box::new(State { role: config.role, sender: link::Sender::default(), go: false })).cast()
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_step(
    ctx: *mut c_void, input: *const v2::Input, output: *mut v2::Output,
) -> i32 {
    let (state, input, out) = (&mut *ctx.cast::<State>(), &*input, &mut *output);
    match state.role {
        NAVIGATION => {
            out.result.flags = VELOCITY;
            out.result.linear = 0.1;
            out.outputs.scanner = 0.7; // or the lidar stands still
            if input.flags & v2::LINK != 0 && input.sensors.tick % 1_440_000 == 0 {
                state.sender.send(input, out, b"go");
            }
        }
        MCU | DIRECT => {
            // The AP's request arrives in `request`, or over the link.
            state.go |= state.role == DIRECT
                || input.request.linear > 0.0
                || link::received(input).any(|f| f.payload() == b"go");
            out.result.flags = DUTY;
            out.result.duty = if state.go { [0.3, 0.3] } else { [0.0, 0.0] };
        }
        _ => return 1,
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_sil_v2_destroy(ctx: *mut c_void) {
    drop(Box::from_raw(ctx.cast::<State>()));
}
```

(A real MCU also stops when the last command is too old.) Build it with
`cargo build --release` inside a workspace directory. Build the server with
`cargo build --release -p sweepersim-engine --bin sweepersim` and start it
with `sweepersim mcp --robot roborock_s50 --workspace DIR --allow-code`. Then
call `firmware_register {"id":"mine","kind":"sil_library",
"path":"target/release/libmy_firmware.dylib"}` (`.so` on Linux, `.dll` without
`lib` on Windows) and `session_create
{"model":"roborock_s50","scene":"room","slots":{"ap":"mine","mcu":"mine"}}`.

## Lifecycle

Two interfaces; a library is driven through one of them.

**Version 2** (a library that exports `sweepersim_sil_v2_create`):

```c
void   *sweepersim_sil_v2_create(const SweeperSimSilConfig *config);
int32_t sweepersim_sil_v2_step(void *ctx, const SweeperSimSilInput *in, SweeperSimSilOutput *out);
void    sweepersim_sil_v2_destroy(void *ctx);
int32_t sweepersim_sil_v2_storage(void *ctx, uint8_t *bytes, uint32_t len);   /* optional */
```

**Version 1** (any other): `s50_sil_v1_create(abi=1, role)`,
`s50_sil_v1_step`, `s50_sil_v1_destroy`, and optionally
`s50_sil_io_v1_step`, which adds the board. v1 has no link, no config and no
storage.

Either may export `uint32_t sweepersim_fw_profile_v1(void)`, the robot the
library was built for (1 `roborock_s50`, 2 `roborock_s6_pure`,
4 `xiaomi_mijia_g1_mjstg1`; 3 is reserved for the SwitchBot K10+, which has no
built-in model); if exported it must equal the `sim:profile` of the session's
robot.

For each session, reset or replay:

1. The `ap` library is loaded and `create` called, then `mcu`. NULL refuses
   and fails the session.
2. `storage` is called once for a v2 library that exports it, `ap` first.
3. One or more steps.
4. `destroy` once per successful `create`, then the library is unloaded.

The same file may serve both slots, so keep state in the context. Do not rely
on static variables: `sweepersim run` loads such a file once and both slots see
them, the MCP server loads a separate copy for each slot.

A step that returns non-zero or writes an invalid output ends the run (MCP code
`firmware_error`). A crash kills the run's process, and a call that does not
return is killed by the MCP server's watchdog (`--hang-timeout-s`). Unwinding
across the boundary is not allowed.

### `SweeperSimSilConfig` (400 bytes)

Body frame: origin at the middle of the wheel axle. All figures come from the
robot file; they are the model's, not measurements of your unit.

| Field | Meaning |
| --- | --- |
| `role` | 1 MCU, 2 navigation (AP), 3 direct AP |
| `flags` | 1 strict, 2 link |
| `model[64]` | model name, zero-terminated |
| `track_m`, `wheel_radius_m` | between the wheels; effective tyre radius |
| `body_radius_m`, `shell_x_m` | shell radius (bumper released) and its centre ahead of the axle |
| `pulses_per_turn` | encoder pulses per wheel turn |
| `lidar_pose`, `lidar_bins`, `lidar_range_m`, `lidar_turns_per_s` | turret axis x (y and yaw are 0), bins per turn, range, turn rate; all 0 without a scanner |
| `lidar_lens_offset_m`, `lidar_lens_angle_rad` | the optical centre's offset from the axis; the angle is measured from the direction opposite to the beam |
| `cliff_count`, `cliff_pose[8]` | floor sensors, x, y, 0, in the order of the `cliff` bits |
| `max_rays`, `payload_max`, `frames_per_step`, `link_baud` | 8, 240, 4, the link's baud (0 without) |
| `seed` | the session's |

## Threading

In one session all calls of all its libraries, `create` to `destroy`, come
from one thread and never overlap. Separate sessions of one host process may
use separate threads. Do not create threads that outlive `destroy`, do not
keep any pointer passed to a call (the storage buffer excepted), and do not
write to standard output (standard error is the console).

## Time and order inside a step

Virtual time advances in steps of 1 ms. Step `N` covers `[N, N+1)` ms;
`sensors.tick = N * 72000` (72 MHz ticks) and `dt = 0.001`. There is no other
clock. A call takes no virtual time, so there is no deadline to miss.

Order in step `N`, two processors:

1. AP's step function, with the frames that have arrived for it. Its `tx`
   frames go on the wire.
2. MCU's step function: the AP's result is its `request` and the AP's outputs
   its `requested` (direct mode), or both are zero (link mode).
3. The physics advances to `N+1` ms under the duty of the MCU.

One processor: `ap`'s step function alone; its duty drives.

The physics integrates in spans of 2.5 ms. A duty returned in step `N` holds
for the spans that start after `N` ms and no later than `N+1` ms, so it
reaches the wheels within 2.5 ms. All sensor values of step `N` were measured
at or during step `N-1` (step 0: at time 0), except `keys` and `lds_bumper`,
which are those in force at `N` ms. Both processors get the same batch.

Runs are deterministic: the same libraries, robot, scene, inputs and link
settings give the same bytes, provided the firmware itself uses no wall time,
unseeded randomness or other outside state.

## Units, frames and signs

SI units. Robot frame: +X forward, +Y left, +Z up; angles in radians,
counterclockwise positive seen from above. Wheel arrays are `[left, right]`;
positive duty and positive rim speed drive forward. `angular` > 0 turns left.

No pose, map or other ground truth is ever passed to a library.

## Inputs

A v2 `SweeperSimSilInput` (1824 bytes) is `abi` 2, `size`, `flags` (1 strict,
2 link, 4 `board` present), `rx_count`, `tx_free`, `rx_waiting`, then
`sensors`, `board`, `request`, `requested` and `rx[4]`. A v1 library gets the
same structs as arguments.

### `SweeperSimSilSensors` (400 bytes)

| Field | Range and meaning | When there is nothing |
| --- | --- | --- |
| `abi`, `size` | 1, 400 | |
| `tick`, `dt` | see above | |
| `pulses[2]` | cumulative encoder pulses; unsigned, they do not tell direction. One pulse is one encoder pitch of rim travel (wheel circumference / `pulses_per_turn`). With the board (below) on a robot with a motor model they are counted from the motor's slot disc | unchanged while still, or with the fault `encoder_disconnected` |
| `wheels[2]` | **signed** rim speed, m/s, negative backwards. It is the simulator's wheel speed, not derived from the pulses | 0; for a wheel with the fault `encoder_disconnected`; always 0 in a strict session |
| `accel[3]` | specific force, m/s²; about +9.81 on z at rest | |
| `gyro[3]` | rad/s; `[2]` is yaw rate | 0 at rest |
| `raw_gyro[3]`, `raw_accel[3]` | the same as signed 16-bit words with the S50's IMU scales (accel 16384 LSB per 9.80665 m/s², gyro 0.00106591091 rad/s per LSB), for every robot | |
| `bumper` | bit 0 left half, bit 1 right half | 0 |
| `cliff` | one bit per floor sensor in the order of the robot file (S50: front left, front right, side left, side right), set when no floor is seen | 0 |
| `keys` | bit 0 Start, 1 Dock, 2 Spot, for as long as held. A press lands at a step boundary and lasts its duration rounded up to whole ms | 0 |
| `lds_bumper` | 1 while the turret-cap input is injected (`input_send` `lds_bumper`, fault `cap_pressed`). A physical touch of the cap shows only in `Board.flags` | 0 |
| `ray_count`, `rays[8]` | lidar samples acquired during the previous step | `ray_count` 0 (no scanner, stopped, or none due); entries past it are zero |

A ray: `tick` when it was sampled; `bin` 0 to bins−1 (360 on the S50; another
robot may differ: read the figure in `sim_catalog`); `metres` from the optical
centre, 0 when nothing came back (no echo, out of range, or the turret's own
posts); `angle = -98.4° − 2π·bin/bins` in radians, **not wrapped**, counted
counterclockwise from straight ahead, so bin 0 points right and bins go
clockwise. The 98.4° phase is an assumed value, used for every robot. `angle`
is the nominal bearing: it includes neither the lens offset (the range starts
at the optical centre, `lidar_lens_offset_m` from the turret axis) nor the
per-sector correction of up to a fraction of a bin that some scanner models
apply to the true beam. The turret axis is at `lidar_pose`, not on the wheel
axle. The lidar has no noise model.

`request` (`Actuation`): for the AP it is zero (flags 0), except when the
`sweepersim-bench --sil` runner's `drive` command sets a velocity request. For the MCU it
is the AP's whole result of this step (direct mode) or zero (link mode).

### `SweeperSimSilBoard` (240 bytes, I/O extension)

Given to a v2 library (in `Input.board`, flag 4) and to a v1 library that
exports `s50_sil_io_v1_step`, as soon as either slot is one of these; a plain
v1 library never gets it.

| Field | Meaning |
| --- | --- |
| `flags` | 1 battery fitted, 2 dock supply present, 4 dock pilot, 8 charge gate closed, 16 charging, 32 battery cut off, 64 dust bin removed, 128 turret cap pressed, 256/512 left/right wheel hanging; bits 16 and up: see below |
| `ir_levels`, `edge_count`, `ir_edges[8]` | dock infrared receivers (0 front left, 1 top, 2 front right): level now and the newest edges since the last step; 1 is idle, 0 while the carrier is received |
| `cliff_adc[4]` | floor receivers `cliff_front_left`, `cliff_front_right`, `cliff_side_left`, `cliff_side_right` of the robot file; about 2300 over floor, 300 over none, 0 for one the robot does not have |
| `wall_adc` | wall-follow receiver ADC code: 1023 when nothing is within 55 mm of the shell, higher is closer (the S50's curve is from analysis, not measured) |
| `battery_adc[3]`, `battery_v`, `battery_a` (positive: charging), `battery_c` | pack voltage, current, temperature |
| `battery_soc` | 0..1, the simulator's own figure; no pin carries it |
| `adapter_v`, `adapter_a` | the station's supply as the board sees it. On contact the S50's station shows its pilot first (about 4 V, `flags` 4), then its supply (`flags` 2); charging starts when the gate is closed |
| `wheel_current_a[2]`, `fan_tach_hz` | motor currents, fan tachometer |

The pack disconnects (`flags` 32, voltage 0) when it cannot hold the load or
its loaded voltage would fall to the robot file's cut-off (S50: 12.8 V); the
console says `BATTERY_CUTOFF`. It reconnects when a supply can carry the load.
The simulated processors keep running.

Without a battery model (`flags` bit 1 clear) the battery, adapter and
infrared fields are 0 and `ir_levels` is 7. The electrical figures are the
model's, not measurements of a robot.

**Direct-AP robots** have no S50 electronics. The host sets
`SWEEPERSIM_SIL_NO_*` bits (`1<<16` cliff ADC, `17` wall ADC, `18` dock IR,
`19` wheel currents, `20` fan tachometer, `21` bin switch, `22` cap switch,
`23` scanner motor) for what the robot does not provide. A value behind a set
bit is zero and means nothing. Cliffs are in `Sensors.cliff`; wheel drop and,
where the robot has one, the cap switch are in `flags`. Their brush, fan and
`scanner` outputs move nothing; the scanner turns at the rate of the robot
file.

## Outputs

A v2 `SweeperSimSilOutput` (1176 bytes) is `abi`, `size`, `tx_count`,
`reserved`, then `result`, `outputs` and `tx[4]`. It arrives zeroed with the
three `abi`/`size` pairs set; keep them.

| `Actuation` (48 bytes) | Range | Effect |
| --- | --- | --- |
| `flags` | 1 duty, 2 velocity; 0 none | unknown bits end the run |
| `duty[2]` | −1..1, always checked | MCU or direct AP with flag 1: motor duty. Without the flag the motors stop. A duty of the AP of a two-processor robot only reaches the MCU's `request` |
| `linear`, `angular` | m/s, rad/s; finite | only informs: the AP's request to the MCU. Never moves the robot by itself |

`reserved` must stay 0.

`SweeperSimSilOutputs` (88 bytes; ignored from a library that is not given the
board):

| Field | Range | Taken from |
| --- | --- | --- |
| `main_brush`, `side_brush` | −1..1, acts in steps of 0.001 | `mcu` |
| `fan` | 0..1, acts in steps of 0.001 | `mcu` |
| `scanner` | 0..1 | `ap`. **A v2 AP, or one with the I/O extension, must drive it or the lidar stands still** (about 300 rpm at 0.70, turns above 0.25, takes a second or two to spin up; the motor figures are estimates). A plain v1 AP leaves it spinning |
| `flags` 1, `charge_current_a` | 0..8 A | `mcu`: close the charge gate and set the charger. The charger stops if not programmed for 175 s; the simulator programs it while the flag is set |
| `led[4]` | 0..1 | recorded only |

## Strict sessions

`session_create` (or `batch_run`) `"strict":true`, `sweepersim run --strict`.
Each processor gets only what it has on the real board:

| | gets | zeroed |
| --- | --- | --- |
| AP (two processors) | `tick`, `dt`, rays, the link; drives `scanner` | every other sensor, the whole board (`ir_levels` 7), `request`, `requested` |
| MCU | everything but the laser | rays, `wheels`, `battery_soc`, `battery_v/a/c` (the ADC codes stay) |
| direct AP | everything | `wheels`, `battery_soc`, `battery_v/a/c` |

Two strict processors talk over the link only, so a strict session has one
(default settings unless given) and needs v2 libraries.

## Persistent storage

65536 bytes per slot, the flash of the simulated processor. It is zero in a
new session, **survives `session_reset`** (with the library rebuilt or not),
and is gone at `session_close`. `session_replay` starts from what its source
started with. On the command line `--storage DIR` keeps it in `DIR/ap.bin`
and `DIR/mcu.bin` between runs. It is written back when the library is
unloaded; a session whose process crashes keeps what it started with.

## The processor link

Off by default: the AP's result reaches the MCU within the same step. In link
mode nothing of the AP's `Actuation` or `Outputs` reaches the MCU (its
`scanner` output drives its own motor); the two libraries, which must both be
v2, talk in frames:

```c
typedef struct { uint32_t seq; uint16_t len, flags; uint64_t sent_tick; uint8_t data[240]; } SweeperSimSilFrame;
```

`in->rx[0..rx_count]` are the frames that arrived for this step; set
`out->tx[0..tx_count]` to send (at most 4 each way per step). `seq` is yours:
the host never changes it. It sets `sent_tick`. `flags` is 0. The payload is
your own protocol. In Rust: `link::Sender::send` and `link::received`.

Switch it on with `"link":{"baud":115200,"latency_us":0,"jitter_us":0,
"seed":0,"faults":[]}` or
`sweepersim run --link baud=115200,latency=2ms,jitter=500us,seed=7`.

Timing, in board ticks:

* A frame sent in step `N` starts on the wire at `N` ms, or when the frame
  before it has left. It occupies the wire for `max(len,1) * 10 / baud`
  seconds (8N1), rounded up to a tick. Only payload bytes are charged. Baud
  1200 to 10000000.
* It arrives `latency` later, plus a uniform draw from `0..=jitter`. Jitter
  never reorders frames.
* It is handed over at the first step whose tick is at or after the arrival,
  so never before the next step. `rx_waiting` counts arrived frames that did
  not fit the 4 entries.
* At most 64 frames are on the wire or waiting in one direction. Further sends
  are refused and counted `overflow`; `tx_free` says how many still fit.

### Faults

| Fault | Effect on a frame it hits |
| --- | --- |
| `drop` | takes its wire time, never arrives (`dropped`): loss |
| `silence` | the same, counted `silenced`: a cut line |
| `duplicate` | a second copy, one wire time later |
| `reorder` | held `delay_ms` (default 10); frames sent after it may overtake it |
| `corrupt` | one random bit of the payload flipped, without any mark |
| `delay` | held `delay_ms` (default 10); later frames queue behind it |

Declare them with the link (`faults`: `kind`, `direction` `ap_to_mcu` or
`mcu_to_ap` (default both), `probability` (default 1), `from_ms`, `to_ms`,
`delay_ms`; CLI `--link-fault drop,dir=ap_to_mcu,p=0.1,from=1s,to=2s,delay=5ms`),
or switch them while running: `input_send` or a batch fault `link_<kind>`,
target `link_ap_to_mcu`, `link_mcu_to_ap` or `link_both`, values
`probability`, `delay_ms` (`delay` and `reorder` only), with `at_ms` and `for_ms`. Where several apply, the
highest probability and delay count. Draws come from the link's `seed`, a
fixed number per frame, so turning one fault on does not change the others.

**A silent processor:** fault `processor_halt`, target `ap` or `mcu`, for
`for_ms`. Its library is not called: its outputs are nothing (an MCU drives no
motor, an AP no scanner) and frames arriving for it are lost (`missed`). It
then carries on with the same memory; it is not a reboot. It works with and
without the link.

Every frame sent is an event of kind `link` (`events_read`; in `sweepersim run`
a `LINK {...}` log line): direction, your `seq`, `n` (the host's count per
direction, from 1), length, send and arrival time, outcome (`queued`,
`dropped`, `silenced` or `overflow`), what was done to it, and the first 32
payload bytes. Counters per direction (`sent`,
`payload_bytes`, `delivered`, `dropped`, `silenced`, `corrupted`,
`duplicated`, `reordered`, `delayed`, `overflow`, `latency_max_us`, send to
arrival, `missed`) are in `robot_state` layer `link`, in `run_evaluate`
metrics `link` and as `link.*` signals.

### The link and a real UART

A board session has no link mode: the processors' own UART drivers talk through
the emulated peripherals and none of the faults above exist there. To keep one
code base, keep framing, checksum and sequence numbers in your own protocol and
give it a byte transport: a UART, or frame payloads (split above 240 bytes). Do
not build on `sent_tick` or frame boundaries: a UART has neither.

## Server inputs, seeds and the console

`input_send` takes `at_ms` for every kind (`button`, `fault`; `uart` on board
sessions only) and answers with the `at_ms` it will act at; a time in the past
or an argument that the kind does not take is an error.

The only random values are the link's (its own `seed`) and the IMU's noise and
vibration (robot file, off in the shipped robots; fault `imu_noise` with
`values.seed`). A non-zero session `seed` re-draws the IMU's. The lidar has no
noise model. `Config.seed` is the session's.

Console: standard error. `console_read` returns up to 16000 characters of a
line and marks a longer one `[cut: N more characters]`.

The evaluation reads these console lines. All are optional. Coordinates are in
your own odometry frame: origin at the start pose, x forward, y left, radians
counterclockwise. Print them a few times a second at most.

- `@pose X Y YAW`: your pose estimate; its error is reported.
- `@map WIDTH HEIGHT CELL_M X0 Y0 CELLS`: your map; the last one counts.
  `CELLS` holds WIDTH×HEIGHT characters, rows from y = Y0 upwards: `#`
  occupied, `.` free, `?` unknown. (X0, Y0) is the corner of the first cell;
  the cell size is 0.005..1 m.
- `@phase NAME`: a phase of your behaviour begins; time and distance are
  reported per phase.

## Recording and replay

A recording holds the exact bytes every library was given and returned, call
by call, whatever interface it uses. Make one with `session_create`
`"record_inputs":{"path":"run.rec","from_ms":0,"to_ms":60000,"max_mb":256}`
(a workspace path), with `sweepersim run --record-inputs run.rec
[--record-from D] [--record-to D] [--record-max-mb N]`, or afterwards from a
kept run: `run_export {"run":"run3","what":"steps","path":"run3.rec",
"slot":"ap","to_ms":45000}` (with no session open: the run is made again and
must come out the same). Inputs are written before the call, so the step that crashed a
firmware is in the file. `session_reset` overwrites a session's recording;
`session_replay` and `batch_run` do not record. Recording stops at the first
step boundary past the size limit (`max_mb`, default 256 MiB, at most 4096) and
the end record says so. Expect on the order of 0.1 to 0.4 MB per
virtual second.

Replay into new builds:

```sh
sweepersim replay run.rec --navigation-library ap.so --mcu-library mcu.so
```

or `firmware_replay {"recording":"run.rec","slots":{"ap":"mine","mcu":"mine"}}`.
Each library is created with the recorded config and storage and fed every
recorded input in order. The first output that differs, bit for bit, is
reported with step, slot and field. Exit codes: 0 same, 1 differs, 3 not
replayable.

### Format, version 1

Readers: [sil_tape.rs](../crates/sweepersim-sil/src/sil_tape.rs) (`sweepersim_sil::tape`,
standard library only) and
[sweepersim_tape.h](../crates/sweepersim-sil/include/sweepersim_tape.h) (C).

```text
"RSIMTAPE"  u32 version=1  u32 header_length  header: "key=value\n" lines
0x01 STEP   varint step                 (step N began at N ms)
0x02 CALL   u8 slot  u8 kind  varint length  varint encoded  bytes
0x00 END    varint steps  u8 truncated
```

Integers little-endian, varints LEB128, `slot` 0 `ap`, 1 `mcu`. Kinds: 1
config (`SweeperSimSilConfig`), 2 initial storage, 3 input
(`SweeperSimSilInput`), 4 output (`SweeperSimSilOutput`). Kinds 1 and 2 come
first. Then, per step, for each slot that was called: its input, then its
output (absent if the call failed; a halted processor has neither). A decoded
block is the struct itself with zero padding; frames past the count and data
past a frame's length are zero. A block is stored as the XOR with the previous
block of the same kind and slot (zeros at first), then `varint zeros, varint
n, n bytes` pairs until `length` is covered. A file without an END record
stopped with its process.

Header keys: `contract` (`sil=1 io=1 v2=2`), `engine`, `step_ns`,
`ticks_per_step`, `config_bytes`, `input_bytes`, `output_bytes`, `robot`,
`robot_id` (the profile number), `slots` (`ap:2,mcu:1`, role per slot),
`strict`, `link` (`off` or its baud, latency, jitter and seed; not its faults),
`from_step`, `library.ap`, `library.mcu`, `robot_sdf`, `scene` (the scene
file; files it points to are not hashed), `start`, `seed`, `battery_soc` (when
set). Hashes are FNV-1a 64: identities, not security.

In a unit test:

```rust
use sweepersim_sil::{recorded_input, recorded_output, tape::Reader};
let file = std::io::BufReader::new(std::fs::File::open("run.rec")?);
let mut reader = Reader::new(file)?;
let mut input = None;
while let Some(block) = reader.next()? {
    if block.slot != 1 { continue }
    if let Some(i) = recorded_input(&block) { input = Some(i) }
    if let (Some(_expected), Some(_input)) = (recorded_output(&block), &input) {
        // Call your core with `_input`, compare its result with `_expected`.
    }
}
```

### What replay cannot show

It is open loop. The world does not react: after the first difference the
later inputs are what the *old* firmware caused, so only the first difference
means something, and a change that is better, not wrong, also differs. It
does not check console output, run time, stack or memory use. Your libraries
start fresh, so a recording with `from_ms` above 0 only fits a core without
memory of earlier steps. It reproduces your code's answers only on the same
kind of host and without other inputs (files, clocks, uninitialised memory).

## Versions and stability

| Interface | Version |
| --- | --- |
| SIL v1 (`s50_sil_v1_*`) | 1 |
| Board I/O extension | 1 |
| SIL v2 (`sweepersim_sil_v2_*`, includes the link) | 2 |
| Recording format | 1 |

Within a version the struct layouts, symbol signatures and meanings above do
not change. What may be added: new optional symbols, new `Board.flags` bits,
new fault kinds, new header keys and event fields; ignore what you do not
know. A change that would break an existing library gets a new version number
and new symbol names. Physical models (dynamics, noise, electrical figures)
may be corrected between releases, so trajectories and recordings of two
engine versions need not match.
