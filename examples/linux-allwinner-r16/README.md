# Linux on the emulated Allwinner R16

A small system for SweeperSim's emulated Allwinner R16: an unpatched
long-term mainline kernel, the board's device tree and one static program as
PID 1. What the board offers is in
[docs/linux-boot.md](../../docs/linux-boot.md).

The kernel is GPL-2.0 software that you fetch from kernel.org and build
yourself. SweeperSim ships no kernel and no binaries.

| File | What it is |
| --- | --- |
| `build-kernel.sh` | Fetches Linux 6.18.70, checks its SHA-256, builds `Image`, `zImage` and `board.dtb` |
| `kernel.config` | Fragment over `allnoconfig` |
| `board.dts` | The device tree: CPU, GIC, timer, three UARTs, memory |
| `build-init.sh` | Builds a static `armv7-unknown-linux-musleabihf` program |
| `package.sh` | Makes the boot directory from a program and `board.dtb` |
| `init/` | The example PID 1; its control logic is [`driver/`](driver) |

## Three steps

```sh
# 1. The kernel, on a Linux host with gcc-arm-linux-gnueabihf, make, flex,
#    bison, bc, xz and curl.
examples/linux-allwinner-r16/build-kernel.sh /path/to/work

# 2. PID 1, on any host.
init=$(examples/linux-allwinner-r16/build-init.sh)

# 3. The boot directory.
examples/linux-allwinner-r16/package.sh "$init" /path/to/work/board.dtb boot
```

`build-init.sh` uses the installed target
(`rustup target add armv7-unknown-linux-musleabihf`, linked with `rust-lld`)
or, without it, builds the standard library from the toolchain's sources and
links with `zig cc`.

## Known limit

`poweroff` is untested. Booting, the serial ports, the scanner, the MCU link and
driving have been run on the emulator; the one run that reached stopping ended
with PID 1 taking an illegal instruction and a kernel panic. The cause is not
known.

## Your own program

`build-init.sh DIR` builds the crate in `DIR` (the executable is named after
its package), and `package.sh` takes any statically linked ARM executable. It
becomes `/init`. The archive holds only `/init` and `/dev/console`: your
program mounts `proc`, `sysfs` and `devtmpfs` itself (see `init/src/main.rs`)
and must never exit.

## Running it

Build the simulator, the emulator (macOS paths shown) and the MCU library, and
copy `Image` into the repository root:

```sh
cargo build --release -p sweepersim-engine --bin sweepersim
tools/unicorn/build.sh
cargo build --release -p sweepersim-unicorn-worker
cargo build --release -p s50-mcu-registers
cp /path/to/work/Image .
target/release/sweepersim mcp --robot roborock_s50 --workspace . --allow-code \
    --unicorn-library .work/unicorn/macos/libunicorn.2.dylib --shim-dir .work/unicorn/macos
```

The MCU here is the engine's stand-in, a register library
(`crates/engine/tests/registers/mcu`); your own, or your MCU image, fits the
same slot.

Then over MCP:

```
firmware_register {"id":"linux","kind":"linux_boot","path":"boot","kernel":"Image"}
firmware_register {"id":"mcu","kind":"register_library","path":"target/release/libs50_mcu_registers.dylib"}
session_create    {"model":"roborock_s50","scene":"house","slots":{"ap":"linux","mcu":"mcu"},"duration_ms":60000}
sim_run           {..., "until":[{"type":"console","text":"init: ready, press Start"}]}
input_send        {..., "kind":"button","button":"start","hold":"250ms"}
sim_run           {..., "for_ms":8000}
input_send        {..., "kind":"uart","text":"poweroff\n"}
```

The shims must be built from this tree (`tools/unicorn/build.sh`): an older
`dispatch` shim has no generic timer and the run stops with a message saying so.
The same flow is the ignored test `crates/engine/tests/linux_boot.rs`.
