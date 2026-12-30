# SweeperSim telemetry

A desktop app can record a run to a binary `.tlm` file: true pose, physics,
wheels, IMU, contacts and, for a board, power and compass readings. The
simulation selects the records; window layout and redraw rate do not.
`sweepersim run` and `sweepersim mcp` do not write this format.

## What the apps write

The apps write a log of a run without being asked. The MCU bench writes none.

| App | For each run | Where | How long it stays |
| --- | --- | --- | --- |
| macOS | A recording, `linux-UUID.tlm` and `linux-UUID.jsonl`, unless you name one | `~/Library/Application Support/org.iot-liberator.sweepersim/recordings/` | The newest ten that the app named itself; older ones are deleted when a run starts |
| Linux | A log of events, `run-….jsonl`, unless you name a recording | `~/.local/share/sweepersim/recordings/` (under `$XDG_DATA_HOME` if that is set); the Flatpak: `~/.var/app/org.iot_liberator.SweeperSim/data/sweepersim/recordings/` | The newest ten; older ones are deleted when a run starts |
| Windows | The same as Linux | `%LOCALAPPDATA%\sweepersim\recordings\` | The newest ten, as on Linux |

A log holds the run's events, among them what the firmware prints on its
consoles and where the robot was. Treat logs and recordings as private: they can
hold data from your firmware and your home. To delete them, delete the files in
that folder.

A recording into a file that you name is never deleted by an app. To keep one
that an app named, copy it elsewhere or rename it. The deleting takes only files
with the names the app gives, in the folder above: on macOS `linux-UUID`, on
Linux and Windows `run-*.jsonl`. Do not give a recording of your own such a name
there.

Another folder: the variable `SWEEPERSIM_RECORDINGS_DIR` at launch, on every
system. On macOS also, after the variable and in this order,
`defaults write org.iot-liberator.sweepersim RecordingsDirectory /path/to/folder`
and `SWEEPERSIM_RECORDINGS_DIR` set while building the app.

## Record

| App | How to record | Electrical and compass channels (`RSimTLM2`) |
| --- | --- | --- |
| macOS | Automatic for board and firmware library runs, not for the STM32 bench, or into a new file named in **Session settings**. | Choose **Record electrical channels** there, or set `SWEEPERSIM_TELEMETRY_POWER=1` when starting the app. |
| Linux (GTK) | Name a new file in **Session settings**, or `--record FILE.tlm`. | Tick **Record power and both compasses · TLM2**, or add `--power`. |
| Windows | Name a **New telemetry file** in the session settings. | Choose **Include electrical channels**. |

The extra channels exist for board runs only; firmware library runs write
`RSimTLM1`. Linux and Windows ignore the environment variable.

A recording is two files:

- `NAME.tlm` holds sampled state: pose, physics, wheels, IMU words, digital
  levels, MCU resets and, with the extra channels, power and compass readings
  (see [File format](#file-format)). It holds no bytes of a serial or SPI bus.
- `NAME.jsonl` holds the run's events: what `sweepersim run --output` writes
  without `--trace`, among them state changes, console and engine lines, signals,
  poses, faults and inputs. It ends with a `summary` record; a file without one
  was cut off, and is good up to there. The file lacks what `events_skipped`
  counts there; `losses.recorder` counts events that only left the memory.

What `--trace` adds (bus transfers, and the lidar frames of firmware libraries)
is in neither file, whether or not an app's window shows it. To keep it, use
`sweepersim run --trace --output`.

On Linux and Windows a name without `.tlm` gets `.jsonl` added for the events.
Both files must be new.

```sh
SWEEPERSIM_TELEMETRY_POWER=1 dist/SweeperSim.app/Contents/MacOS/SweeperSim
```

## Open in the viewer

Open [`tools/telemetry/telemetry-view.html`](../tools/telemetry/telemetry-view.html)
in a desktop browser, with `telemetry-view.js` beside it, then choose a `.tlm`
file or drop it on the page. It reads the file locally: no server, upload or
installation. The Linux app opens it from **Recording viewer…**; the Windows
build has it in its `Viewer` folder.

- The first view spans up to 30 simulated seconds. Pick a channel group or
  toggle channels.
- Drag across a chart or type start and end seconds to zoom, use the arrows to
  pan, double-click for the whole run. The section menu jumps to a world epoch
  or an MCU restart. **Stream details** gives counts, rates and bytes.
- Each trace has its own vertical scale. A dense pixel shows minimum and
  maximum, so a single short pulse stays visible. A stepped trace holds a
  digital level. A gap means no valid reading. No line crosses a reset or an
  epoch change.

## Export

The Python reader prints a JSON summary (sizes, counts, coverage, mean rates,
sections) after checking every record and the index. With `--stream` it writes
CSV.

```sh
run="$HOME/Library/Application Support/org.iot-liberator.sweepersim/recordings/linux-UUID"
python3 tools/telemetry/telemetry.py "$run.tlm"
python3 tools/telemetry/telemetry.py --list-channels
python3 tools/telemetry/telemetry.py "$run.tlm" --start 5 --end 25 --stream sample \
  --channels truth.x,truth.y,truth.yaw,live.duty_l,physics.load_r --output motion.csv
python3 tools/telemetry/telemetry.py "$run.tlm" --start 5 --end 25 --stream imu \
  --channels gz,ax,ay --pixels 600 --output imu.csv
python3 tools/telemetry/telemetry.py "$run.tlm" --stream imu --imu-si --channels gz,az --output imu-si.csv
python3 tools/telemetry/telemetry.py "$run.tlm" --stream power --channels seated,gate,pack_v,soc --output power.csv
python3 tools/telemetry/telemetry.py "$run.tlm" --stream qmc0 --channels ap_tick,x_ut,y_ut,z_ut --output compass.csv
```

In PowerShell use `py -3` and write each command on one line.

Streams are `sample`, `imu`, `digital`, `reset`, `power`, `qmc0` and `qmc1`.
Intervals include the start and exclude the end. Several events may share one
tick: keep file order. `--pixels N` (with `--end`) reduces to minimum and
maximum per pixel; a reset or epoch change splits a pixel. `--output` must name
a new file.

## File format

All values are little-endian. The 16-byte header is `RSimTLM1` or `RSimTLM2`,
the tick rate (u32, 72000000 per simulated second) and the sample target (u32,
60 Hz). `RSimTLM2` adds kinds 5 to 7. Each record is kind (u16), payload length
(u16), world epoch (u32), tick (u64), then the payload.

The tick is the clock of the processor that records. In a firmware library run it
is the run's time. On the emulated S50 board it is the microcontroller's, which
has run its own 2.5 s start (180000000 ticks) when the run begins: its ticks are
that far ahead, to within a millisecond, of the times in `NAME.jsonl`. The Linux
and Windows inspectors mark such a time **MCU**.

| Kind | Stream | Payload | Record bytes | Rate | MiB per simulated hour |
| ---: | --- | --- | ---: | --- | ---: |
| 1 | sample | `PhysicsV1`, `TruthV1`, `RobotLiveV1` (232, 144, 184 bytes) | 576 | 60 Hz | 118.65 |
| 2 | imu | six signed 16-bit words: gyro XYZ, accelerometer XYZ | 28 | each data-ready on a board (9.61 at 100 Hz); 1 kHz with firmware libraries | 96.13 at 1 kHz |
| 3 | digital | changed mask (u32), levels (u32) | 24 | on change | 0.0824 per event/s |
| 4 | reset | none (MCU reset) | 16 | per reset | |
| 5 | power | flags (u32), 18 float32 | 92 | with board samples | 18.95 |
| 6, 7 | qmc0, qmc1 | compass read | 40 | per guest read | 0.137 per read/s |
| 255 | end | none | | once | |

After the end record come pairs of u64 (first tick, byte offset) for each
occupied second, the pair count (u64) and `RSimIDX1`: about 56 KiB per simulated
hour.

**Sample.** Units and flags are in
[`physics_history.rs`](../crates/engine/src/observe/physics_history.rs),
[`true_pose.rs`](../crates/engine/src/observe/true_pose.rs) and
[`latest_io.rs`](../crates/engine/src/observe/latest_io.rs). A sample is taken
at the first physics boundary on or after each 60 Hz target, so spacing
alternates between 17.5 and 15 ms: use the ticks. With firmware libraries the live
row can be up to 0.5 ms later than the physics. Heading is the physical pose;
wheel load is in newtons.

**IMU.** `--imu-si` and the viewer's SI group multiply gyro words by
0.00106591091 rad/s and accelerometer words by 9.80665 / 16384 m/s², as in
[`imu.rs`](../crates/engine/src/sensors/imu.rs). Axes are forward, left, up;
acceleration includes gravity. Bias and clipping remain.

**Digital.** Bits 0 to 15: keys A, B, C, bumpers L and R, encoders L and R,
wheel drop L and R, cap, bin removed, seated, four cliffs. Bits 16 to 27: three
4-bit dock IR masks (left, top, right receiver; bits are inner left, inner
right, outer left, outer right), the sectors visible at the model input, which
the MCU may report differently over its decoding window. Zero means a dark or an
absent station; bit 12 of `live.flags` says a dock IR model is fitted. The first
record, and the first after a reset, give all levels. Firmware library runs record
only keys, bumpers, cap and cliffs; encoder counts are in the sample.

**Power.** Modelled electrical values at sample times; transitions between
samples are missed.

| Floats | Fields | Meaning |
| --- | --- | --- |
| 0–1 | pwm_l, pwm_r | Signed wheel PWM applied to this physics span (`live.duty_*` is the instantaneous bridge command) |
| 2–4 | fan_pwm, main_pwm, side_pwm | Enabled PWM magnitudes |
| 5–9 | wheel_l_a, wheel_r_a, fan_a, main_a, side_a | Amperes. With `winding`, wheel currents are signed model values before ADC clipping; the others are magnitudes from the modelled shunt codes |
| 10–11 | fan_hz, rail_a | Fan tachometer frequency; total motor rail draw |
| 12–14 | pack_v, cell_a, soc | Pack terminal volts, signed cell current (positive charges), state of charge 0..1 |
| 15–17 | adapter_v, adapter_a, detector_v | Delivered to the charger; contact voltage at the detector when the power path is open |

Flag bits 0 to 3 are `feedback` (auxiliary commands and tachometer valid),
`currents`, `winding` and `pack` (required by the battery, charger and contact
fields). Bits 4 to 9 are `seated` (physical contact), `rated` (contact input,
PE3 on the S50), `gate`, `pilot`, `detector` (detector voltage valid) and
`cutoff` (pack disconnected). Missing fields are blank in CSV; zero is a valid
reading. `pilot` can be set while PE3 is low, and PE3 can be high before the
gate lets current flow.

**Compass.** One record per complete guest read of a compass's registers 0 to 5
on the emulated R16 (TWI1 on the S50); partial and unread conversions are not
recorded, and no reading is derived from the chassis yaw.
On the S50 model `qmc0` is the right sensor (0x2c) and `qmc1` the left (0x2d).
The record tick is delivery to the MCU recorder, so reads can share a tick;
`ap_tick` is the exact 24 MHz AP tick of the read of Z high. The two clocks
start separately; use `ap_tick` differences for cadence.

The 24-byte payload is AP tick (u64), raw X, Y, Z (i16, sensor axes), address
(u8), metadata (u8) and counts per µT for this sensor and range (float64).
Metadata bits 0 to 2 are ready, overflow and skipped conversion as read before
clearing; 3 and 4 the range code; 5 and 6 the conversion mode (0 none yet, 1
ambient, 2 self-test). Only a ready, ambient read without overflow is scaled to
µT; `skipped` reports an earlier loss. Scaled values keep bias, noise and
cross-axis effects and do not establish a physical calibration or heading.

**Incomplete files.** The recorder queues at most 16 blocks of 32 KiB to a
writer thread. If writing fails or the queue fills, recording stops at a
readable prefix and the run reports an error. Without the footer the readers
recover whole records; the Python reader exits with status 2. A complete index
does not mean the simulation succeeded.

## Tests of the readers

```sh
python3 -B tools/telemetry/test_telemetry.py
node --test tools/telemetry/test_telemetry_view.js   # Node.js 20 or later
node tools/telemetry/test_telemetry_view.js --fixture synthetic.tlm
```

The last command writes a synthetic 20-second file for trying the viewer.
