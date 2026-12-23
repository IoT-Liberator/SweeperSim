# SweeperSim telemetry

An OEM board or native plugin run started from the macOS desktop writes a
binary `.tlm` file next to the text `.stdout` archive in
`~/Library/Application Support/org.iotliberator.sweepersim/recordings/`. Both
names share a run UUID. To record elsewhere, set `SWEEPERSIM_RECORDINGS_DIR` when
building or launching the app, or run
`defaults write org.iotliberator.sweepersim RecordingsDirectory /path/to/folder`.
On Windows,
select a new `.tlm` destination in Settings before the run. Keep captures and
their exports private. There is no automatic deletion. The bench keeps its
own recording path. A desktop paired with a runtime predating
`sweepersim_native_record_v1` can still save text alone.

The simulation produces the records. Window layout, redraw rate and the
optional MCU bus analyzer do not select samples. The existing rolling
physics history remains at 400 Hz. A pause advances no simulated time.

## Inspect locally

Open `tools/telemetry/telemetry-view.html` in a current desktop browser on macOS
or Windows. Keep `telemetry-view.js` beside it. Choose a local `.tlm`
or drop it on the page. No server, upload, build step or installation is
needed. Use a completed capture or a stable copy of an interrupted one.
The reader scans records once in blocks of up to 4 MiB. It checks the
footer index or builds a temporary index for a readable prefix. Zooming
then starts in the indexed second, retaining the preceding digital state.

The initial view spans up to 30 simulated seconds. Pick a channel group,
or toggle individual channels. Drag across a chart to zoom, enter start
and end seconds, pan with the arrows or double-click to return to the
full run. The section menu jumps to the time span of a world epoch or
an MCU restart. Events at a shared tick stay in file order. Expand
**Stream details** for counts, coverage, rates and record bytes.

Each trace has its own vertical scale. The label shows extrema over the
displayed interval. Hover to inspect the corresponding pixel on every
trace. Within a dense pixel the line includes the minimum and maximum
even for a single short pulse. When zoomed between readings the cursor
shows a nearby sample and its actual timestamp. A stepped trace holds a digital level until
the next change or section boundary. A gap means there is no valid
reading there. No line crosses a reset or epoch change. For exact values
at repeated ticks, use the raw CSV.

**IMU · raw** shows signed words. **IMU · SI** multiplies gyro words by
0.00106591091 rad/s and accelerometer words by 9.80665 / 16384 m/s² per
count, matching `crates/sim-core/src/sensors/imu.rs`. Body axes are forward, left
and up in the simulation. Acceleration includes gravity. These conversions
do not remove bias or recover clipped values. Heading comes from the
recorded physical pose. Wheel support load is in newtons.
The v1 file carries no pack voltage, motor current or magnetometer field.

## Optional board power and compass recording

The default remains `RSimTLM1`. For an upcoming OEM board run, launch
the app with `SWEEPERSIM_TELEMETRY_POWER=1` in its environment. This opts new
board recordings into `RSimTLM2`. It keeps the same session ABI, index
and original record types. Use the updated tools to read extended files.
The plugin backend continues to emit v1. Older TLM2 power captures
remain readable and have no compass records.

On macOS, launch from the project root using the executable inside the
built app. Start the next run from that instance.

```sh
SWEEPERSIM_TELEMETRY_POWER=1 dist/SweeperSim.app/Contents/MacOS/SweeperSim
```

In PowerShell, start the built Windows app and use **Settings → Record
telemetry to a new file**. The process inherits the variable at launch.

```powershell
$env:SWEEPERSIM_TELEMETRY_POWER = '1'
Start-Process '.\target\windows\SweeperSim.exe'
Remove-Item Env:SWEEPERSIM_TELEMETRY_POWER
```

Choose **Wheel power**, **Brushes and fan**, **Battery** or **Dock supply**
in the viewer. For CSV, use the field names without the `power.` prefix.

```sh
python3 tools/telemetry/telemetry.py "$run.tlm" --start 0 --end 30 --stream power \
  --channels seated,pilot,rated,gate,detector_v,adapter_v,adapter_a,pack_v,cell_a,soc
```

Each selected board sample is followed at the same tick by a kind 5
record. Its little-endian payload is a u32 flags word and 18 float32
values. The record adds 92 bytes, about 18.95 MiB per simulated hour
at 60 Hz. These are modeled electrical values. Between-sample transitions
can be missed. For edge timing of physical seating, use the digital stream.

| Float indices | Fields | Meaning |
| --- | --- | --- |
| 0–1 | pwm_l, pwm_r | Signed wheel PWM applied to this physics span. The instantaneous bridge command is in `live.duty_l/r`. |
| 2–4 | fan_pwm, main_pwm, side_pwm | Enabled PWM magnitudes for fan, main brush and side brush. |
| 5–9 | wheel_l_a, wheel_r_a, fan_a, main_a, side_a | Amperes. With the winding flag, wheel currents are signed model values before ADC clipping. Other currents are magnitudes from the modeled shunt codes and scales. |
| 10–11 | fan_hz, rail_a | Fan tachometer pulse frequency and total motor rail draw in amperes. Wheel rail draw accounts for duty and dissipative braking. |
| 12–14 | pack_v, cell_a, soc | Pack terminal volts, signed cell current in amperes (positive charges), and state of charge as a fraction. |
| 15–17 | adapter_v, adapter_a, detector_v | Voltage and current delivered to the charger, then the separate contact voltage visible at the detector when the power path is open. |

Bits 0–3 are `feedback`, `currents`, `winding`, `pack`. The first
validates auxiliary commands and tachometer, the second validates motor
and rail currents, and the third distinguishes the signed wheel model.
Pack, charger and contact fields require bit 3. Bits 4–9 are `seated`
(physical contact), `rated` (contact input, PE3 on the S50), `gate`
(gate output), `pilot` (pilot phase), `detector` (detector voltage
valid) and `cutoff` (pack disconnected). Missing fields are blank in
CSV and gaps on charts. A valid zero remains visible. In particular,
the pilot may be present while PE3 is low. PE3 can then be high before
the gate allows current to flow.

### Allwinner R16 compass reads

The same TLM2 option requests QMC recording on the R16 backend. Use the
matching worker with the `QMC_READ` capability. Each complete guest read
of TWI1 registers 0 through 5 produces one observation. Partial reads and
conversions that the guest never reads generate no records. No readings
are synthesized from chassis yaw. The viewer offers **Compass 0** and
**Compass 1** presets for the slots that have data. In the S50 profile
these are the right (0x2c) and left (0x2d) modeled QMC-family sensors.
CSV records the actual 7-bit address in decimal. Other profiles may
wire different addresses or have no chip.

```sh
python3 tools/telemetry/telemetry.py "$run.tlm" --stream qmc0 \
  --channels ap_tick,address,status,mode,raw_x,raw_y,raw_z,valid,x_ut,y_ut,z_ut
```

The normal record tick marks delivery to the MCU recorder. It places
the observation between board batches without advancing the simulation.
Several observations may share that tick, including before MCU startup.
`ap_tick` is the exact 24 MHz AP tick at the read of Z high. Use differences
of AP ticks for read latency and cadence. The two clocks start separately.
Charts, interval searches and summary rates use the MCU clock.

Kinds 6 and 7 carry the same 24-byte little-endian payload (`<Q3hBBd`).
It holds AP tick, signed X/Y/Z words in sensor axes, address, a metadata
byte and the model's float64 counts per µT for this sensor and range.
Bits 0–2 are the status at X low before the read clears it. They indicate
ready, overflow and skipped conversion. Bits 3–4 give the range code.
Bits 5–6 give the latched conversion mode, 0 before conversion, 1 for
ambient and 2 for self-test. Bit 7 is reserved. The raw series includes
stale, saturated and self-test reads. Only fresh ambient readings without
overflow are valid for scaled µT. Skipped indicates an earlier loss and
does not invalidate the current vector. Scaling divides by the recorded
gain and retains bias, noise and cross-axis effects. These are modeled
register readings. They do not establish physical calibration or heading.

## Export from the command line

Use the basename of a completed run. The first command scans all records
and validates the index. The others show the available columns, export
an interval, reduce it to extrema for plotting or show the dock signals.

```sh
run="$HOME/Library/Application Support/org.iotliberator.sweepersim/recordings/linux-UUID"
python3 tools/telemetry/telemetry.py "$run.tlm"
python3 tools/telemetry/telemetry.py --list-channels
python3 tools/telemetry/telemetry.py "$run.tlm" --start 5 --end 25 --stream sample \
  --channels truth.x,truth.y,truth.yaw,live.duty_l,physics.load_r --output "$run.motion.csv"
python3 tools/telemetry/telemetry.py "$run.tlm" --start 5 --end 25 --stream imu \
  --channels gz,ax,ay --pixels 600 --output "$run.imu.csv"
python3 tools/telemetry/telemetry.py "$run.tlm" --stream imu --imu-si --channels gz,az \
  --output "$run.imu-si.csv"
python3 tools/telemetry/telemetry.py "$run.tlm" --stream digital \
  --channels ir_l,ir_t,ir_r,seated --output "$run.dock.csv"
```

In PowerShell use `py -3 tools/telemetry/telemetry.py "$run.tlm"` after setting
`$run = 'C:\path\to\recording'`. Write each command on
one line. The default JSON includes file size, per-stream bytes and
coverage, and counts per contiguous section. The mean rate is the number
of intervals divided by elapsed time between the first and last records
in that stream, including idle time. It is undefined for a single tick.
Pixel CSV can contain multiple rows at the same pixel and epoch when
an MCU reset occurs. The raw CSV keeps the original unscaled fields unless
`--imu-si` is requested for the IMU stream.

Intervals include the start and exclude the end. Multiple events may share
one tick. Keep file order. Digital rows hold levels at changes. To recover
a state at an interval boundary use the last preceding row. The first row
and the first after an MCU reset supply all levels. A missing station and
a dark station both give zero masks. Bit 12 of `live.flags` marks a fitted
dock IR model. Each receiver uses bits 0–3 for inner left, inner right,
outer left and outer right. These are visible sectors at the model input.
The MCU may report a different mask over its decoding window.

For analysis, overlay wheel PWM, rim speed, pulse counts and contact load.
Compare `truth.yaw` (rad) with gyro Z, keeping the raw gyro scale in mind.
Heading is the physical pose. There is no magnetometer sample in v1.
Plot switch levels as steps. Use min/max per nonempty pixel for dense
analog plots, preserving peaks. Split plots at changes of world epoch.
An MCU reset has its own stream and may leave the world epoch unchanged.

## Clock and size

Record timestamps use 72,000,000 ticks per simulated second. The first
physics boundary at or after each 60 Hz target is selected. This repeats
every 20 physics steps at offsets 0, 7 and 14. Spacing alternates between
17.5 and 15 ms. Use the actual timestamps. A plugin run can include the
final endpoint and its live inputs can latch up to 0.5 ms after physics.

| Stream | Source | Bytes per record | MiB per simulated hour |
| --- | --- | ---: | ---: |
| sample | 60 Hz, PhysicsV1 + TruthV1 + RobotLiveV1 | 576 | 118.65 |
| imu | six signed 16-bit words on each OEM DRDY rise, 100 Hz while active | 28 | 9.61 |
| imu in plugin mode | six words at each plugin sensor update, 1 kHz | 28 | 96.13 |
| digital | changed mask and levels | 24 | 0.0824 per event/s |
| reset | MCU reset | 16 | depends on resets |
| power in v2 | 60 Hz board measurements | 92 | 18.95 |
| qmc0 or qmc1 in v2 | complete XYZ register read | 40 | 0.1373 per read/s |

Digital bits 0–15 are keys A/B/C, bumpers L/R, encoder levels L/R, wheel
drop L/R, cap, bin removed, seated and four cliffs. Bits 16–27 hold three
four-bit IR masks. The plugin path exposes only keys, bumpers, cap and
cliffs as events. Its cumulative encoder counts are in the live row.
No dense stream of individual LiDAR returns or bus transfers is stored here.

The first 16 bytes are `RSimTLM1` or `RSimTLM2`, tick frequency and target frequency
(two u32). Each little-endian record begins with kind u16 (1 sample,
2 IMU, 3 digital, 4 reset, 5 power and 6–7 QMC in v2, 255 end), payload length u16, world epoch u32
and tick u64. The sample contains 232, 144 and 184 bytes respectively.
See `crates/sim-core/src/observe/{physics_history,true_pose,latest_io}.rs` for units and
flags. The end record is followed by u64 pairs of first tick and byte
offset per occupied second, u64 pair count and `RSimIDX1`. The index grows
by about 56 KiB per simulated hour. The totals above exclude index,
text output and optional bus traces.

The producer hands off at most 16 queued blocks of 32 KiB plus its current
block. A separate writer owns the duplicated file descriptor. Shutdown
drains the queue. If writing fails or the queue fills, recording stops
at a readable prefix and the runtime reports an error. For a capture
with a valid header and missing footer the reader recovers whole records
sequentially and exits with status 2. A complete index describes the
file structure and does not establish that the simulation succeeded.

## Synthetic checks

Run `python3 -B tools/telemetry/test_telemetry.py` and, with Node.js 20+ available,
`node --test tools/telemetry/test_telemetry_view.js`. For an interactive smoke test,
`node tools/telemetry/test_telemetry_view.js --fixture synthetic.tlm` creates a new
synthetic 20-second file. It has a gyro spike at 5 s, a brief bumper
transition, an MCU restart at 8 s and an epoch change at 14 s. Node is
only used for these tests.
