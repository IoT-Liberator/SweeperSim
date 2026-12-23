# Linux on the virtualised ARM64 board

An unpatched mainline kernel and one static program as PID 1, run by
`virt-worker` on the host's hypervisor. See
[docs/virtualization.md](../../docs/virtualization.md).

The kernel is GPL-2.0 software that you fetch and build yourself; SweeperSim
ships no kernel and no binaries. `build-kernel.sh` with `kernel.config` has not
been run yet; the guest has been booted with a distribution's ARM64 kernel
(Debian 13, 6.12).

```sh
examples/linux-arm64/build-kernel.sh /path/to/work     # on a Linux host
init=$(examples/linux-arm64/build-init.sh)             # on any host
virt-worker boot --kernel /path/to/work/Image --init "$init"
```

The init also answers commands typed on the console that load a module, read and
write files and talk to I2C and SPI device nodes; the RK3308 test uses them
(see `init/src/main.rs`).
