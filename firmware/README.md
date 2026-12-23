# SweeperSim firmware

Example firmware for the simulated Roborock S50. The interface is in
[firmware-interface.md](../docs/firmware-interface.md); this page says how to
build the examples.

| Directory | What |
|---|---|
| `kernel` | the controller shared by both builds below; `no_std`, no allocation |
| `s50` | that controller as a software-in-the-loop library (`sweepersim_fw_s50`), a stream executable (`sweepersim-controller-s50`) and an MCU processor library |
| `s50-ap` | an application-processor library (`sweepersim_node_s50_ap`) |
| `ap` | navigation logic of the processor library and the [Linux example](../examples/linux-allwinner-r16/README.md) |
| `verify` | checks that the stream executable and the library answer the same |

These test a controller. They are not firmware for a robot: that needs board
support, peripheral drivers, calibration, power handling and, on the S50, an
STM32 build. There is no flash, OTA or hardware access here.

## Build and check

From the repository root. Both builds use the same target directory. The
firmware workspace has no third-party dependencies.

    cargo build --release --offline --locked -p sim-core --lib --bin sweepersim
    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --workspace --target-dir target
    cargo test --release --offline --locked --manifest-path firmware/Cargo.toml --workspace --target-dir target
    target/release/verify-sweepersim-fw

The verifier (`verify-sweepersim-fw.exe` on Windows) loads the libraries from
its own directory, or from the directory given as its argument. It sends eight
fixed input frames to the stream executable and to the library and compares the
answers, then runs native sessions alone and two at once and compares their
output.

Run the library in the simulator (on macOS use `.dylib`; on Windows the file is
`sweepersim_fw_s50.dll`):

    target/release/sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json --mcu-library target/release/libsweepersim_fw_s50.so --navigation-library target/release/libsweepersim_fw_s50.so --for 5s --press-start-at 200ms --pace max --output s50.ndjson

The controller: Start or Spot toggles driving, Dock stops. It cruises, turns at
a near return ahead and retreats on contact. A velocity request overrides it.
Each wheel has a feed-forward PI loop that does not drive forward on contact or
over a missing floor. There is no map, coverage planner or docking; its timing
and gains are arbitrary.

To build it with the board I/O extension (it then drives the scanner and charges
when seated, but does not look for the station), use a target directory of its
own, because the file name is the same:

    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target/board-io -p sweepersim-fw-s50 --features board-io

[`examples/dock-firmware`](../examples/dock-firmware/src/lib.rs) does find the
station.

## Stream executable

A single process with a binary protocol on stdin and stdout. It can be built
static, for a Linux kernel with no distribution, shell or dynamic loader:

    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target --target armv7-unknown-linux-musleabihf -p sweepersim-fw-s50 --bin sweepersim-controller-s50

This needs that target's standard library and a linker. Check the result with
`readelf -l` and `readelf -d`: no interpreter and no `NEEDED` entries. It runs
both S50 roles itself, the AP first.

The format is fixed little endian, without native padding. Each input is 448
bytes (sensors, then the request), each output 48 bytes, flushed once per input.
Reserved words are zero. A clean EOF between frames ends the program; truncated
or invalid input terminates the stream.

| Sensor byte | Type | Field |
|---:|---|---|
| 0, 4 | u32 each | ABI 1, bytes 400 |
| 8, 16 | u64, f64 | time at 72 MHz, period in seconds |
| 24, 40 | u64[2], f64[2] | left/right pulses and rim speed in m/s |
| 56, 80 | f64[3] each | acceleration in m/s² and angular speed in rad/s |
| 104, 110 | i16[3] each | raw gyro, then raw accelerometer |
| 116, 120, 124, 128 | u32 each | bumper, cliff, keys, turret cap |
| 132, 136, 140 | u32 each | ray count up to 8, zero, zero |
| 144 | 8 × 32 bytes | u64 tick, u32 bin, u32 zero, f64 range m, f64 bearing rad |

The request at input byte 400 and the answer at output byte 0 are four u32 words
(ABI 1, size 48, flags, zero) and four f64 values (left duty, right duty, linear
m/s, angular rad/s). Flag 1 marks a valid duty, 2 a valid velocity. The codec is
[`stream.rs`](../crates/sweepersim-sil/src/sil_contract/stream.rs); input vectors
are in [`verify/src/main.rs`](verify/src/main.rs).

A host drives such a transport with `sweepersim_engine::sil_stream::run_direct_at`
(direct-AP robots only): call `encode_frame`, write 448 bytes, read 48, call
`decode_command`, and return an error on EOF or invalid output.

## Processor libraries

A processor library replaces one processor of a board run and works on that
processor's registers. It exports the four functions of
[`node.h`](../crates/sweepersim-sil/include/node.h) (Rust:
[`node_contract.rs`](../crates/sweepersim-sil/src/node_contract.rs)). The host
owns the clock, serial link, GPIO, timers and mechanics; a reset makes a new
context and keeps the board clock. It is trusted native code in the host's
process: a faulty one stops it.

| S50 slot | Emulated input | Library | Role |
|---|---|---|---|
| Application processor | `--root` or `--flash`, with the Allwinner R16 emulator options | `--ap-node FILE` | 2 |
| Drive microcontroller | `--firmware` or `--custom-firmware` | `--mcu-node FILE` | 1 |

Select one input per row; in configuration files `processors.ap.node` and
`processors.mcu.node`, in the Rust session contract
`SlotImage::ProcessorLibrary` with `abi_version` 1. Profile 1 is the S50.
`--navigation-library` and `--mcu-library` are the other interface and cannot
fill these slots.

The [MCU example](s50/src/node.rs) answers a version request on USART2 with a
made-up presence field (type `0xed`, length 1, value 1) and reports Start and
bumper changes. A speed request selects a fixed 36 % duty by the sign of the
forward speed, or of the turn rate when that is zero; two zeros stop the
wheels. It drives TIM3 channels 3 and 4, PE4 and PE7 for direction and PA11 as
motor enable. PA12 high clears the command. It is a register I/O demonstration,
without feedback control or timing model.

The [AP example](s50-ap/src/lib.rs) enables UART1 and UART2 reception, starts
PWM0 and sends a version request. On the answer it sends one forward command,
and after 400 ms raises PG13 to ask the MCU to idle.

Build both and run them without a boot directory, kernel or worker (on Linux
`.so`; on Windows without the `lib` prefix, `.dll`):

    cargo build --release --offline --locked -p sim-core --bin sweepersim
    cargo build --release --offline --locked --manifest-path firmware/Cargo.toml --target-dir target -p sweepersim-node-s50-ap -p sweepersim-fw-s50
    target/release/sweepersim run --robot roborock_s50 --scene examples/native-firmware/scenes/room.json --ap-node target/release/libsweepersim_node_s50_ap.dylib --mcu-node target/release/libsweepersim_fw_s50.dylib --for 1250ms --sync serial --trace --output demo.ndjson
    cargo test --release --offline --locked -p sim-core --test processor_nodes -- --include-ignored --test-threads=1
    cargo test --release --offline --locked --manifest-path firmware/Cargo.toml -p sweepersim-fw-s50 --lib node::tests

The integration test also runs a small Thumb echo image in the emulated F103;
`SWEEPERSIM_NODE_EXAMPLE_DIR` points it at the two libraries.

## Signals at the CPU boundary

| Path | Inputs and outputs | Scope |
|---|---|---|
| R16 library, 24 MHz | CCU `0x01c20000`, PIO `0x01c20800`, PWM0 `0x01c21400`, UART0/1/2 `0x01c28000` + port × `0x400`, TWI1 `0x01c2b000` | Aligned 32-bit accesses; UARTs also 8 and 16 bit. Serial FIFOs and the PH0 turntable duty are modelled. |
| F103 library, 72 MHz | APB1/2 `0x40000000`..`0x4001ffff` and RCC `0x40021000`..`0x400213ff` | The peripheral bus of the emulated core. GPIO carries keys, bumpers and encoders. Timers, ADC, SPI2 and I²C need the usual setup. |
| AP → MCU | UART2 writes, PG13 | Bytes reach USART2 one per 625 board ticks. PG13 drives PA12. |
| MCU → AP | USART2 data register, UART2 FIFO | Trace channel 2 records the writes. With a processor library each byte takes 625 board ticks before the AP can read it. |
| Observer only | pose, contacts, forces, full lidar rays, map, recordings | The AP sees scanner packets on UART1 and controls the turntable through PH0. Only MCU PWM and GPIO outputs drive the wheels. |

The AP library is called once per AP slice (up to 12,000 ticks), the F103
library for at most 128 ticks per call, fewer at sensor and input deadlines.
A library can poll peripheral status flags. It gets no interrupts, guest RAM,
flash, DMA, instruction trace or RTOS. There is no ARISC power service, so the
compass supply stays off.

With an AP library, the MCU counts as ready when USART2 is clocked, with
receiver, transmitter and a baud divider set; it must be ready when the link
opens, 2.5 s after start. An image that never sets up USART2 runs alone with
`sweepersim-bench --live` or `sweepersim_native_run_bench_v1`.
