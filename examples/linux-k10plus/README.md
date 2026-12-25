# Linux for the SwitchBot K10+, on the virtualised ARM64 board

An unpatched mainline kernel and one static program as PID 1, run by
`sweepersim-hypervisor-worker` on the hypervisor of an ARM64 macOS or Linux host.

The kernel is GPL-2.0 software that you fetch and build yourself; SweeperSim
ships no kernel and no binaries.

```sh
examples/linux-k10plus/build-kernel.sh /path/to/work     # on a Linux host
init=$(examples/linux-k10plus/build-init.sh)             # on any host
cargo build --release -p sweepersim-hypervisor-worker
target/release/sweepersim-hypervisor-worker boot --kernel /path/to/work/Image --init "$init"
```

On macOS the program needs the hypervisor entitlement: run it through
`crates/hypervisor-worker/sign-run.sh target/release/sweepersim-hypervisor-worker boot ...`.

What is untested is in [known limits](../../docs/known-limits.md#linux-examples).

The init also takes commands on the console that load a module, read and write
files and talk to I2C and SPI device nodes; the RK3308 test uses them (see
`init/src/main.rs`).
