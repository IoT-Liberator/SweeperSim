# SweeperSim firmware

Two builds share an allocation-free Rust controller. Both run against
synthetic sensors and return wheel commands. A desktop SIL build is a native
library. The Linux build is a single process with a binary stdin/stdout
interface. A static musl executable needs a Linux kernel and a transport
peer. It can run without a distribution, shell or dynamic loader.

These artifacts test the controller. Physical deployment still requires a
kernel and board support, real peripheral drivers, calibration, safe power
handling and, on S50, a separate STM32 build and physical link. There is no
flash, OTA or hardware access here.

## Build and check

From the repository root, with the Rust toolchain for the host and the
simulator's dependencies already cached, run the following. Both build
commands must share the same target directory. The firmware workspace has
no third-party dependencies.

    cargo build --release --offline --locked -p sim-core --lib --bin sweepersim
    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --workspace --target-dir target
    cargo test --release --offline --locked --manifest-path firmware/Cargo.toml --workspace --target-dir target
    target/release/verify-sweepersim-fw

On Windows the verifier is 'verify-sweepersim-fw.exe'. It loads the runtime and
plugins from its own directory, or from the directory in its first argument.
It compares eight fixed input frames per profile against the actual stream
process, then runs the two native sessions separately and concurrently.
It compares complete observer output, including the last LiDAR bin. No Linux
guest is started.

Select a board with '--robot' or 'SWEEPERSIM_ROBOT'. An explicit SDF path retains
the file's geometry and sensor description. Use the firmware matching its
model ID. The following commands show Linux names. Substitute '.dylib' on
Mac. On Windows use 'sweepersim_fw_s50.dll'. The stream executable is 'sweepersim-controller-s50'.

    target/release/sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json --mcu-library target/release/libsweepersim_fw_s50.so --navigation-library target/release/libsweepersim_fw_s50.so --for 5s --press-start-at 200ms --pace max --output s50.ndjson

For static Linux executables use the appropriate installed Rust standard
library and linker for each target. Build only the corresponding binary.

    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target --target armv7-unknown-linux-musleabihf --bin sweepersim-controller-s50

Check the program headers with readelf -l and the dynamic section with
readelf -d. A self-contained target has no interpreter or NEEDED libraries.

### Board I/O extension

[`sil.h`](../crates/sweepersim-sil/include/sil.h) has an optional fourth export,
`s50_sil_io_v1_step`, which carries the MCU's pins: dock infrared, floor and
wall codes, dock contact, battery, motor currents, wheel drop, dust bin and
the brush, fan, scanner, LED and charger outputs. The Rust types are
`abi::io` in the kernel crate. Build the example S50 plugin with it (into a
target directory of its own, since the file name is the same):

    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target/board-io -p sweepersim-fw-s50 --features board-io

It drives the scanner and charges when seated; it does not look for the
station. [`examples/dock-firmware`](../examples/dock-firmware/src/lib.rs) does.

## Board profiles and commands

| Model | Profile | SIL slots and ownership | Stream executable |
|---|---:|---|---|
| roborock_s50 | 1 | AP role 2 requests motion, MCU role 1 alone writes duty | sweepersim-controller-s50 |

Each session owns its model, scene and controller instances. S50 passes the
AP velocity request to its MCU in the same simulated 1 ms cycle. The S50
stream adapter executes both roles locally in that order. The simulator
clock advances 72,000 ticks per cycle. The controller uses measured rim
speeds, panel keys, bumper, cap, cliff flags and incremental LiDAR. The
contract also transports encoders and IMU. The planner currently uses
neither a fused pose nor an occupancy map.

Start or Spot toggles motion on a key press. Dock stops the drive. The
policy cruises, turns at a nearby forward return and retreats on contact.
A velocity request can be supplied for control tests. Each wheel has its
own feed-forward and PI regulator with a forward-motion interlock for
contact or loss of floor. The track and unloaded speeds follow the built-in
SDFs. The timing and gains are synthetic control choices. There is no SLAM,
coverage planner or automatic docking in this controller.

## Interfaces

The C SIL v1 sensor and actuation layouts and three exports are preserved.
The optional 'uint32_t sweepersim_fw_profile_v1(void)' identifies a plugin.
Unmarked existing libraries may still serve their original slots.

In process, select a model with
'int32_t sweepersim_native_sil_robot_v1(void *ctx, const char *robot_utf8)' after
creation and before 'sweepersim_native_run_sil_v1'. An ID or SDF path is resolved
before the selector returns. NULL restores the launch default. Status values
are 0 success, 1 invalid, 2 started, 3 closed. A direct AP uses a NULL or
empty MCU path. The default S50 still requires both libraries. Legacy
global viewer accessors show the latest run. Use the per-session output or
Session API for independent observations.

The stream format is fixed little endian. Each input is 448 bytes and each
output is 48 bytes. Zero reserved words. No data-dependent framing or
uninitialized native padding is written. One reply is flushed per input.
A clean EOF between frames ends the executable. Truncated or invalid input
terminates the stream. The firmware never receives the scene or true pose.

| Sensor byte | Type | Field |
|---:|---|---|
| 0, 4 | u32 each | ABI 1, bytes 400 |
| 8, 16 | u64, f64 | time at 72 MHz, period in seconds |
| 24, 40 | u64[2], f64[2] | left/right pulses and rim speed in m/s |
| 56, 80 | f64[3] each | acceleration in m/s² and angular speed in rad/s |
| 104, 110 | i16[3] each | raw gyro then raw accelerometer |
| 116, 120, 124, 128 | u32 each | bumper, cliff, panel A/B/C bits 0/1/2, cap |
| 132, 136, 140 | u32 each | ray count up to 8, reserved, reserved |
| 144 | 8 × 32 bytes | u64 tick, u32 bin, u32 reserved, f64 range m, f64 bearing rad |

The request at input offset 400 and the reply at output offset 0 both use
four u32 words (ABI 1, size 48, flags, reserved), followed by four f64 values
(left duty, right duty, linear m/s, angular rad/s). Bit 0 marks valid duty,
bit 1 marks valid velocity. The exact codec is shared in
'crates/sweepersim-sil/src/sil_contract/stream.rs'. See 'firmware/verify/src/main.rs'
for independent input vectors.

The Rust host adapter 'sweepersim_engine::sil_stream::run_direct' runs a direct AP
using a supplied transport callback. Call 'encode_frame', write all 448
bytes, read exactly 48, then call 'decode_command'. Return a transport error
on EOF or invalid output. It stops before integrating a stale command.
Only the calling evaluator receives the final map pose.

The original run_direct argument Some(200) holds Start for 200 ms **from
time zero**. Use run_direct_at with Some((200, 200)) to start at 200 ms and
hold for 200 ms, matching the CLI's --press-start-at 200ms --press-hold
200ms. This is the half-open interval [200, 400) in 1 ms control cycles.
None sends no key. The 1.25 s timing check uses an empty 40 × 40 grid of
0.1 m cells, starts at (2, 2, 0) and passes 1,250 as the tick count.

## S50 processor plugin example

The S50 library also exports the four entry points in
[`node.h`](../crates/sweepersim-sil/include/node.h). The [Rust example](s50/src/node.rs)
implements the MCU role only. Every create call allocates its own `F103`
object. Its `step` method borrows the host's register bus for one call.
The host owns the clock, serial link, GPIO, timers and mechanics.
Destroy the context on unload or replace it with a new one on reset.

For a minimal exercise, send the simulator protocol's version request to
USART2. The example answers with a synthetic presence TLV (type `0xed`,
length 1, value 1). A valid speed request selects a fixed 36% test duty
by the sign of the forward command. At zero forward speed, the sign of
the angular command selects rotation. Two zeroes stop the wheels.
Inspect TIM3 channels 4 and 3, PE7 and PE4 for direction, and PA11 for
the motor enable. Asserting PA12 clears the command. A new request is
needed after the line returns low.

The example demonstrates register I/O. It provides no production firmware,
feedback control, timing model, navigation or vendor version response.
The existing sensor-frame callbacks are separate entry points.

Run the callback tests from the project root without launching a robot.

    cargo test --release --offline --locked --manifest-path firmware/Cargo.toml -p sweepersim-fw-s50 --lib node::tests

### Replacing a single S50 processor

One SweeperSim session contains one robot. Each board slot has one owner.
Use the C declarations in [node.h](../crates/sweepersim-sil/include/node.h) or
include [node_contract.rs](../crates/sweepersim-sil/src/node_contract.rs) for Rust.
The host loads trusted native code into its process. A faulty plugin can
stop that process. The library must export the four named functions, return
1 from supports for the requested profile and role, own a separate context
per create, and release it at destroy. Each call to step borrows the bus
until return. A reset creates a fresh MCU context and keeps the board clock.
Register transactions execute in call order. The plugin cannot advance time.

| S50 slot | Emulated input | Local library | Role |
|---|---|---|---|
| Application processor | --root DIR with the existing Allwinner R16 emulator options | --ap-node FILE | 2 |
| Drive microcontroller | --firmware FILE or --custom-firmware FILE | --mcu-node FILE | 1 |

Select exactly one input per row. The same choices are available through
processors.ap.node and processors.mcu.node in CLI configuration files and
SlotImage::ProcessorLibrary with abi_version 1 in the Rust session contract.
The existing aggregate SIL pair still uses --navigation-library and
--mcu-library. Those callbacks exchange sensor and control frames and
cannot occupy a per-processor MMIO slot. Profile 1 selects S50.

Build the two example libraries and try a short run on macOS. Substitute
.so for .dylib on Linux. On Windows use the DLL names without the lib prefix.
The local AP path requires no boot bundle, kernel or Unicorn worker.

    cargo build --release --offline --locked -p sim-core --bin sweepersim
    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target -p sweepersim-node-s50-ap -p sweepersim-fw-s50
    target/release/sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json --ap-node target/release/libsweepersim_node_s50_ap.dylib --mcu-node target/release/libsweepersim_fw_s50.dylib --for 1250ms --sync serial --trace --output demo.ndjson
    cargo test --release --offline --locked -p sim-core --test processor_nodes -- --include-ignored --test-threads=1

The integration test also builds a tiny polling Thumb echo image in memory
and runs it through the emulated F103. SWEEPERSIM_NODE_EXAMPLE_DIR can point the
test to the directory of the two libraries. With an emulated AP, the normal
Linux boot artifacts and worker are still required. A transport test does
not establish that a replacement implements the protocol or behavior of
boot services in a specific image.

### Signals at the CPU boundary

| Path | Inputs and outputs | Scope |
|---|---|---|
| Allwinner R16 local, 24 MHz | CCU 0x01c20000, PIO 0x01c20800, PWM0 0x01c21400, UART0/1/2 0x01c28000 + port × 0x400, TWI1 0x01c2b000 | DeviceIo register model, including serial FIFOs and PH0 spindle duty. Aligned 32-bit requests. UARTs also accept 8- and 16-bit requests at the register base. |
| F103 local, 72 MHz | APB1/2 0x40000000–0x4001ffff and RCC 0x40021000–0x400213ff | The same peripheral bus used by the emulated core. GPIO levels include keys, bumpers and encoders. Timers, ADC, SPI2 and I²C require the same peripheral setup. Access widths are in bytes. |
| AP → MCU | UART2 writes and PG13 | UART characters reach USART2 at 625 board ticks per character. PG13 drives PA12. The serial and parallel scheduler policies are unchanged. |
| MCU → AP | USART2 data register writes and UART2 FIFO | Trace channel 2 records the writes themselves. In a processor graph, each byte spends 625 board ticks on the return wire before it can enter the AP FIFO. The earlier paired emulator keeps its established schedule. |
| Observer only | Pose, contacts, forces, truth, complete LiDAR rays, map and recordings | The controller sees only what reaches its peripheral bus. In particular the AP sees scanner packets on UART1 and controls the turntable through PH0. Only MCU PWM and GPIO bridge outputs drive the S50 wheels. |

The examples poll hardware. The AP receives one call per committed AP slice
(up to 12,000 ticks). The F103 runs at most 128 ticks per call, shortened
at sensor and input deadlines. A local node can read peripheral status
flags, including UART receive and interrupt status. It receives no CPU
exception entry, interrupt vector callback, GIC/NVIC interface, guest RAM,
flash mapping, DMA memory transfers, instruction trace or RTOS scheduling.
Register holes retain the peripheral model's behavior. Local R16 has no
ARISC power-service path. The QMC supply starts off and is not forced on.
A library must not assume powered compass data. Register access does not
synthesize devices or supply an unimplemented signal from ground truth.

The local AP demo enables UART1 and UART2 reception, starts PWM0, sends a
version request and reads both ports. A matching demo reply or a complete
version reply triggers one forward test command. After 400 ms PG13 requests
idle at PA12 on the MCU. PG13 belongs to AP port G.
The AP owns its initialization and drives pins directly when configured.
READY on the MCU requires a clocked and configured USART2 with receiver,
transmitter and a nonzero baud divider. For a custom Thumb image under a
local AP these same register conditions establish link readiness without
requiring any console text. The MCU must be ready at link opening after
the 2.5 s boot interval. Vendor-image startup keeps its existing checks.
A custom image that deliberately omits USART2 can instead run on the
standalone STM32 bench via sweepersim-bench --live or sweepersim_native_run_bench_v1.
