# Linux on the generic virtual ARM64 board

Boot an AArch64 Linux kernel with a small static program as PID 1.
The `boot` command starts a generic ARM64 guest with a console on standard
input and output. For a simulated K10+ session with the RK3308 peripherals
and your flash image, see [SwitchBot K10+](../../robots/k10-plus/README.md#in-an-app).

Build an uncompressed ARM64 kernel on a Linux host or use the `Image` from an
ARM64 distribution. The kernel is GPL-2.0 software from kernel.org. SweeperSim
ships no kernel or binaries.

```sh
examples/linux-k10plus/build-kernel.sh /path/to/work
```

On a Mac with Apple silicon, install the Rust guest target and build the worker
from the repository root. The signing script applies the entitlement that macOS
requires to start the guest.

```sh
rustup target add aarch64-unknown-linux-musl
init=$(examples/linux-k10plus/build-init.sh)
cargo build --release --locked -p sweepersim-hypervisor-worker
crates/hypervisor-worker/sign-run.sh target/release/sweepersim-hypervisor-worker \
    boot --kernel /path/to/work/Image --init "$init"
```

The [hypervisor support table](../../crates/hypervisor-worker/README.md#what-works)
describes the experimental KVM backend for ARM64 Linux. See the [Linux example
limits](../../docs/known-limits.md#linux-examples) for the kernel builds that have
been tried.

The init program accepts commands to load a module, read and write files and
talk to I2C and SPI device nodes. The RK3308 tests also use this program
([source](init/src/main.rs)).
