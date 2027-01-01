# Virtualised guests

Where the host's processor can run a guest's architecture, the guest can run on
the host's hypervisor instead of an emulator. The simulator still owns the
devices and the clock.

## What works

| | State |
| --- | --- |
| AArch64 guest on Apple Silicon (Hypervisor.framework) | Runs: our bare-metal guest and a Linux guest |
| AArch64 guest on ARM64 Linux (KVM) | Written, compiled and linked for aarch64-linux; **never run** |
| 32-bit ARM guest on ARM64 Linux with AArch32 at EL1 (KVM) | vCPU setup written, never run; the Allwinner R16 board is not ported |
| ARM64 Windows (WHP) | Not written |
| Allwinner R16 (32-bit Cortex-A7) on a Mac | Impossible: Apple Silicon has no AArch32. Emulated by `sweepersim-unicorn-worker` |
| Cortex-M | Cannot be virtualised on any of these hosts |
| AArch64 guest on any host, Windows and x86-64 Linux among them | Emulated by `sweepersim-unicorn-a64-worker` |

A session of a robot with an RK3308, such as the K10+, runs it in
`sweepersim-hypervisor-worker` where it can be virtualised.

## Parts

- `crates/cpu` (MIT or Apache-2.0): the boundary. `CpuBackend` is what
  a board needs (registers, counter, run to a limit, offer an interrupt); the
  Unicorn engine of `sweepersim-unicorn-worker` implements it. `vcpu::Vcpu` is one
  hardware vCPU; HVF and KVM implement it. `select` chooses between emulation
  and virtualisation and says why something is impossible.
- `crates/hypervisor-worker` (MIT or Apache-2.0): a separate program with no Unicorn and no
  GPL code. RAM at `0x4000_0000`, a GICv2 at `0x0800_0000` (the model of
  `sweepersim-gic`), a PL011 at `0x0900_0000` (SPI 1), the virtual
  timer, the PSCI calls Linux makes to start its CPUs and to end, and a device
  tree it builds itself.

## CPUs

A machine has one CPU unless `Machine::set_cpus` gives it up to eight, on
Hypervisor.framework only. Each runs on a host thread of its own and is started
by the guest through PSCI `CPU_ON`; what they ask of the devices is served one
access at a time. CPUs cannot be turned off again.

## Time

Guest time is the virtual counter. With one CPU it advances only while the
guest is being run: it stands while the simulator is paused and while the host serves a device
access. When the guest waits in WFI (on HVF) the counter jumps to the next
timer event, so idle time costs nothing. Reads of the physical counter are
trapped by the framework and answered with the virtual one.

With several CPUs the counter is the host's clock while the machine runs, the
host's time serving devices included, and stands between runs. It jumps ahead
only when every started CPU waits.

A deadline in busy code is enforced by a second thread. The stop comes late by
the host's wake-up latency: microseconds usually, much more on a loaded host.

**Runs are not bit-repeatable.** How far the guest gets in a slice depends on
the host's speed and load, so interrupts arrive at different instructions in
two runs, and boot takes a different amount of guest time. Where a run must
repeat exactly, emulate.

On KVM, WFI is waited out inside the kernel, so idle time is spent at the
host's rate.

## Choosing

A run takes `auto`, `emulate` or `virtualize` (`sweepersim run --cpu`).
`auto` virtualises where the computer can and emulates elsewhere; an
impossible `virtualize` fails with the reason.

## Emulating instead

`sweepersim-unicorn-a64-worker` (`crates/unicorn-a64`, GPL-2.0-only) is this
worker's protocol and machine on an emulated ARM64 processor: any computer can
run it, slowly. It wants the AArch64 Unicorn that `tools/unicorn/build.sh`
(`build.ps1` on Windows) builds into a folder `a64` beside the ARM one. The
packages carry the worker and that folder; the worker finds it by itself, as
`a64` beside it, `worker/a64` or `../Frameworks/a64`.

The guest's counter advances with its instructions, 1200 million a simulated
second, so one image and one seed give one run, on one build. The worker adds
`norandmaps` to the kernel's command line, translates in the guest's 4 KiB
pages, and lets the counter pass threads that only poll; each is explained where
it is set, in `src/`.

```sh
tools/unicorn/build.sh
cargo build --release -p sweepersim-engine -p sweepersim-unicorn-a64
target/release/sweepersim run --robot switchbot_k10_plus --scene scenes/bathroom/bathroom.json \
    --flash COPY_OF_YOUR_IMAGE --cpu emulate --shim-dir .work/unicorn/macos --for 100s
```

(`.work/unicorn/linux` on Linux.) Its tests run bare-metal guests:

```sh
SWEEPERSIM_UNICORN_DIR=.work/unicorn/macos \
    cargo test --release -p sweepersim-unicorn-a64 -- --ignored
```

## Running it

On macOS a program that creates a VM must carry the
`com.apple.security.hypervisor` entitlement; an ad hoc signature is enough.
The Mac app carries the worker, signed so, beside its executable.
`examples/synthetic_guest.rs` writes a guest of a few instructions, with which
`tools/test-macos.sh` starts the app's worker once.

```sh
cargo build --release -p sweepersim-hypervisor-worker
codesign --force --sign - --entitlements crates/hypervisor-worker/entitlements.plist \
    target/release/sweepersim-hypervisor-worker

init=$(examples/linux-k10plus/build-init.sh)
target/release/sweepersim-hypervisor-worker boot --kernel Image --init "$init"
```

`Image` is an uncompressed AArch64 kernel;
`examples/linux-k10plus/build-kernel.sh` builds one on a Linux host. Type
`uptime`, `sleep 5` or `poweroff`.

The tests that create a VM are ignored by default:

```sh
export VIRT_LINUX_IMAGE=/path/to/Image VIRT_LINUX_INIT="$init"
cargo --config "target.aarch64-apple-darwin.runner=['$PWD/crates/hypervisor-worker/sign-run.sh']" \
    test --release -p sweepersim-hypervisor-worker -- --include-ignored --test-threads=1
```

On Linux the same tests need only access to `/dev/kvm`
(`cargo test --release -p sweepersim-hypervisor-worker -- --include-ignored`).

## Serving the simulator

`sweepersim-hypervisor-worker --shm NAME --session HEX ...` speaks the worker protocol of
`sweepersim-worker-link` with the profile `a64-virt`: the host loads RAM, `INIT` gives
the entry point and the device tree address in one line, and each `RUN_QUANTUM` runs the
guest for a number of 24 MHz ticks. Nothing runs between requests.

With the profile `rk3308` the worker loads the guest itself: `INIT` takes a text
that names the kernel, the device tree, the initial RAM disk and the flash file, the number of CPUs and
what is wired to which pad, bus and converter input (the format is at the top of
`src/wiring.rs`). Serial bytes of UARTs 0 to 4 travel as events, and `POINT`,
`SET_POINT` and `GET_POINT` reach pads, PWM channels, converter inputs and the
parts' quantities by name.

## RK3308 machine

`sweepersim_hypervisor_worker::rk3308::machine` is a second board on the same run loop: RAM at 0,
the GIC-400 at `0xff58_1000` and the peripherals of `crates/chip-rockchip-rk3308`
(MIT or Apache-2.0) at their real addresses: clock unit, pin multiplexing and
chip id of the RK3308B, five GPIO banks, five UARTs, twelve PWM channels,
SARADC, the temperature sensor ADC, four I2C and three SPI masters, the timer, two PL330 DMA controllers
and the NAND flash controller. The caller wires pins, serial bytes, voltages and
bus devices to the chip; a device's own delays end in the guest's virtual time.
The chip's bus masters reach guest RAM through `Rk3308::transfer`, which the
run loop calls after a register access and on each step of time. An access to a
GPIO bank's data or pad register that changes no interrupt line and finds nothing
due is quiet (`Bus::quiet`): the CPU goes on at once, with one lock of the
devices and one of the chip. Linux writes a pin with a read and a write of the
data register, and drivers that set select lines and then convert need the two
to be short. USB, SD/MMC,
the audio blocks, OTP and two register files are not modelled: they read
zero, and the machine says so once for each.

The flash chip (256 MiB, 2 KiB pages with 64 spare bytes) is a file of
276,824,064 bytes, the pages in order, each data then spare. It is opened for
reading and writing as it is, so give the machine a copy. The controller makes
no ECC bytes and reports no errors. The file is not what a chip reader gives,
which has the ECC and system bytes between the data, so a dump taken from a
real chip does not fit: make the file from a logical image with `nand-image`.

The caller wires the models of `sweepersim-parts` to the chip with the adapters
of `wired`: a part on an I2C bus (`attach_i2c`), one that drives a pad by itself
(`Rk3308::connect`: an interrupt line, a pulse train) or one that a converter
input reads (`connect_analog`). So the chip sees it at once, and a sleeping guest
wakes when the part next changes a pad.

`linux::load_with_tree` loads an arm64 `Image`, the caller's device tree and an
optional initramfs; it rewrites only the command line, the initramfs addresses
and the memory node. It is a library only.

`tests/rk3308.rs` runs a bare guest on the board. `tests/rk3308_linux.rs` boots
a stock kernel on one, two and four CPUs and has its own drivers use the chip:

```sh
VIRT_LINUX_IMAGE=/path/to/Image VIRT_LINUX_INIT=/path/to/init \
VIRT_RK3308_MODULES=/path/to/ko \
cargo --config "target.aarch64-apple-darwin.runner=['$PWD/crates/hypervisor-worker/sign-run.sh']" \
    test --release -p sweepersim-hypervisor-worker --test rk3308_linux -- --include-ignored
```

## Limits

The plain machine has no disk, network, GPIO or other SoC peripherals: a
real SoC needs its own device models, as the RK3308 machine has. Device accesses must be single loads
and stores, as Linux's accessors are. System registers the framework traps
read as zero. No debugger, snapshot or register trace.
