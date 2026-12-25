# Moving older firmware to 0.2.0

SweeperSim 0.2.0 has one [firmware interface](firmware-interface.md). It does not load libraries that export `s50_sil_v1_*`, `s50_sil_io_v1_step` or `sweepersim_sil_v2_*`, and it does not replay their input recordings. Your control code stays; the layer that talks to the simulator changes.

## Steps for everyone

1. Depend on [`crates/firmware`](../crates/firmware/src/lib.rs) (`sweepersim-firmware`) instead of `sweepersim-sil`, or include [`sweepersim_firmware.h`](../crates/firmware/include/sweepersim_firmware.h) instead of `sil.h`.
2. Export one function, `sweepersim_firmware` (Rust: the `firmware!` macro). `create`, `step` and `destroy` become `start`, `step` and `stop`.
3. In place of `role` and `sweepersim_fw_profile_v1`, the library says which boards and processors it is for, as in [the skeletons](#skeletons). In `start`, `robot->processor` (Rust: `robot.processor()`) says which one it is.
4. Look up names in `start` with the `need` functions (C) or `robot.input`, `robot.output` and `robot.port` (Rust), and use what they return in `step`. [firmware-names.md](firmware-names.md) has units and signs.
5. **Set outputs back to 0 yourself.** An output keeps its value until you change it. Code that stops a motor by not setting it does not stop.
6. Start it with `--processor ap=library:FILE --processor mcu=library:FILE`, or `--processor all=library:FILE`. These replace `--navigation-library` and `--mcu-library`. In MCP the kind is `firmware_library` (it was `sil_library`).
7. Never wait inside `step`, and link everything but system libraries into the one file.
8. Record your input recordings again.

## Skeletons

One library for both processors of an S50, in C:

```c
#include <stdlib.h>
#include "sweepersim_firmware.h"

typedef struct {
    int motion;              /* 1 on the motor processor, 0 on the Linux one */
    uint32_t wheel[2], other; /* other: the port to the other processor */
} State;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    State *state = calloc(1, sizeof *state);
    if (state == NULL) return NULL;
    state->motion = strcmp(robot->processor, "mcu") == 0;
    state->other = sweepersim_need_port(robot, state->motion ? "ap" : "mcu", error);
    if (state->motion) {
        state->wheel[0] = sweepersim_need_output(robot, "wheel.left.duty", error);
        state->wheel[1] = sweepersim_need_output(robot, "wheel.right.duty", error);
    }
    return state;
}

static int32_t step(void *context, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    State *state = context;
    (void)in;
    (void)error;
    if (!state->motion) sweepersim_send(out, state->other, "go", 2);
    return 0;
}

static void stop(void *context) { free(context); }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "mine", "s50_mainboard", "ap mcu",
        start, step, stop};
    return &firmware;
}
```

The same in Rust:

```rust
use sweepersim_firmware::{firmware, Firmware, Output, Port, Refusal, Robot, Step};

struct Mine {
    wheels: Option<[Output; 2]>, // on the motor processor
    other: Port,                 // to the other processor
}

impl Firmware for Mine {
    fn start(robot: &Robot) -> Result<Self, Refusal> {
        let motion = robot.processor() == "mcu";
        let wheels = if motion {
            Some([
                robot.output("wheel.left.duty")?,
                robot.output("wheel.right.duty")?,
            ])
        } else {
            None
        };
        let other = robot.port(if motion { "ap" } else { "mcu" })?;
        Ok(Self { wheels, other })
    }

    fn step(&mut self, step: &mut Step) -> Result<(), Refusal> {
        if self.wheels.is_none() {
            step.send(self.other, b"go");
        }
        Ok(())
    }
}

firmware!(Mine, name: "mine", boards: "s50_mainboard", processors: "ap mcu");
```

A complete, working one is [`examples/minimal-universal`](../examples/minimal-universal/).

## Names

| Before | 0.2.0 |
| --- | --- |
| `tick` (72 MHz), `dt` | `time_ns`; `step_ns` of the robot |
| `pulses[i]`, `wheel_current_a[i]`, wheel drop flags | `wheel.left.pulses`, `.current`, `.hanging`, and the same for `right` |
| `wheels[i]` (signed speed) | none, as no robot has it: change of pulses × 2π × `wheel.radius` / `wheel.pulses_per_turn`, with the sign of the duty you set |
| `raw_gyro`, `raw_accel` | the values of `imu.gyro.*`, `imu.accel.*` |
| `gyro`, `accel` | the same inputs through `sweepersim_read` (Rust: `step.read`), with the sensor's resolution |
| `bumper`, `cliff`, `keys` bits | `bumper.left`, `bumper.right`; `cliff_front_left.drop` and so on; `key.start`, `key.dock`, `key.spot` |
| `lds_bumper`, the flag for a pressed turret cap | `cap.pressed`, true for either |
| `cliff_adc`, `wall_adc` | `cliff_*.code`, `wall_follow.code` |
| `battery_adc` | the values of `battery.voltage`, `battery.current`, `battery.temperature` |
| `battery_v` | `sweepersim_read` of `battery.voltage` |
| `battery_a`, `battery_c`, `battery_soc` | work them out from `battery.current` and `battery.temperature`; the state of charge is not given |
| `adapter_v`, `adapter_a`, `fan_tach_hz` | `adapter.voltage`, `adapter.current`, `fan.tach` |
| `ir_levels`, `ir_edges` | `dock_ir.left.level`, `.top`, `.right`; their changes are in `changes`, as many as there were |
| `rays[8]` | `rays`, any number. `angle` includes the scanner's own correction, up to 1.3° on the S50: do not correct it again |
| the `DOCK_*`, `CHARGING` and `BIN_REMOVED` flags | `dock.present`, `dock.pilot`, `charger.charging`, `bin.removed` |
| the charge gate flag | it is what you set in `charger.gate` |
| the battery cut-off flag | `battery.voltage` is 0 |
| the battery-fitted flag and the `SWEEPERSIM_SIL_NO_*` bits | the name is not in the robot's list |
| `duty`, brushes, `fan`, `scanner`, `led` | `wheel.left.duty`, `wheel.right.duty`, `main_brush.duty`, `side_brush.duty`, `fan.duty`, `lidar.duty`, `led.*` |
| the charge flag and `charge_current_a` | `charger.gate`, `charger.current` |
| `SweeperSimSilConfig` fields | figures such as `wheel.track`, `body.radius`, `lidar.lens_offset`, `port.ap.baud`; the places of sensors are in `pose` |

## From version 1 (`s50_sil_v1_*`)

- There is no velocity request from the navigation processor to the motor processor. **Quickest:** build one library with `processors` set to `"all"` and call your navigation function, then your motor function, inside one `step`; the wanted speed arrives in the same millisecond. **Like the robot:** two libraries that send bytes through the ports `mcu` and `ap`.
- Set `lidar.duty` to about 0.7, or the lidar stands still.
- Motors run from the battery through their electrical model, and pulses are counted at the motor, so speeds and distances differ a little: tune again.

A version 1 library with board pins (`s50_sil_io_v1_step`) already drives the lidar and runs from the battery; only the first point applies.

## From version 2 (`sweepersim_sil_v2_*`)

- Every session gives each processor only what it has on the real board: there is no `strict` option. A navigation library that read keys, bumper or IMU has to have them sent from the motor processor, or be built as `all`.
- Frames are bytes. Put your payload into the port and give what arrives to your decoder: pieces may be split or joined, as on a serial line. Check length and checksum yourself. There is no `seq`, `sent_tick` or `tx_free`; `capacity` says what still fits. Link faults act on what you send in one step.
- Storage is no function: it is `storage` of the robot, always there.
- To end a run, return 1 from `step` with a sentence in `error` instead of printing the reason.
