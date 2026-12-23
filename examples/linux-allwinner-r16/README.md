# Linux on the emulated Allwinner R16

A small distroless system for SweeperSim's emulated Allwinner R16: an
unpatched long-term mainline kernel, the board's device tree and one static
program as PID 1. This page is the packaging; what the board offers is in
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
| `init/` | The example PID 1; its control logic is [`firmware/ap`](../../firmware/ap), the same code the tests run in process |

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

## Known problem

Booting, the serial ports, the scanner, the MCU link and driving have been run
on the emulator. Stopping has not: in the one run that got there, PID 1 died
with an illegal instruction about 70 ms after the second press of Start, and
the kernel panicked. The cause is not known, so `poweroff` is untested.

## Your own program

`build-init.sh DIR` builds the crate in `DIR` (the executable is named after
its package), and `package.sh` takes any statically linked ARM executable. It
becomes `/init`. The archive holds only `/init` and `/dev/console`: your
program mounts `proc`, `sysfs` and `devtmpfs` itself (see `init/src/main.rs`)
and must never exit.

## Running it

```sh
target/release/sweepersim mcp --robot roborock_s50 --workspace . --allow-code \
    --unicorn-library .work/allwinner-r16/fast/libunicorn.2.dylib --shim-dir .work/allwinner-r16/fast
```

```
firmware_register {"id":"linux","kind":"linux_boot","path":"boot","kernel":"Image"}
firmware_register {"id":"mcu","kind":"node_library","path":"libsweepersim_fw_s50.dylib"}
session_create    {"model":"roborock_s50","scene":"house","slots":{"ap":"linux","mcu":"mcu"},"duration_ms":60000}
sim_run           {..., "until":[{"type":"console","text":"init: ready, press Start"}]}
input_send        {..., "kind":"button","button":"start","hold":"250ms"}
sim_run           {..., "for_ms":8000}
input_send        {..., "kind":"uart","text":"poweroff\n"}
```

The MCU node is `cargo build --release --manifest-path firmware/Cargo.toml -p
sweepersim-fw-s50`. The same flow is the ignored test
`crates/sim-core/tests/linux_boot.rs`.

The `.work/allwinner-r16/fast` shims must be built from this tree
(`tools/build-allwinner-r16.sh`): an older `dispatch` shim has no generic timer and the
run stops with a message saying so.
