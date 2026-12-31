# Booting your own Linux on the emulated Allwinner R16

What a `linux_boot` artifact must contain and what the kernel may rely on.
A working system with its build scripts is in
[`examples/linux-s50`](../examples/linux-s50/README.md): Linux 6.18.70 from
kernel.org, unpatched, with our device tree and a static Rust program as
PID 1.

**Pass a device tree.** A guest whose `params` is a device tree blob gets the
whole ARM generic timer and ordinary interrupt behaviour, and a stock
mainline kernel runs. A guest booted with ATAGs gets the narrow model the
vendor kernel was validated against (see [ATAG guests](#atag-guests)).

## The artifact

A workspace directory with these files, plus the kernel named at
registration:

| File | Content | Loaded at |
| --- | --- | --- |
| `kernel` | ARM `zImage` or `Image` (not ELF, not arm64); 4 bytes to `0x02ff8000` | `0x40008000` |
| `params` | Device tree blob (or ATAGs), 52 to 32511 bytes | `0x40000100` |
| `fex.bin` | Any bytes, at most 80 MiB. Only a vendor kernel reads it; give a single zero byte otherwise | `0x43000000` |
| `flat.cpio` | Uncompressed `newc` archive. It must have a member `init` or `./init` | `0x48000000` |
| `app/start` | Replaces the content of that `init` member; not empty | (inside the initramfs) |

The initramfs must fit in the 384 MiB above `0x48000000`. `sid16.bin` is not
accepted from a client.

In a device tree, `/chosen` must have `linux,initrd-start` and
`linux,initrd-end` (one or two cells, any value): the runner writes both,
because only it knows the archive's length once `init` has been replaced.
Nothing else in the blob of a directory is changed. ARM Linux builds its first
page table at `0x40004000`, below the image, so keep the blob under 16128
bytes.

## Booting from a flash image

Instead of a directory, one file holding the whole disk: `--flash FILE` on
`sweepersim`, or a `linux_boot` artifact that is a
file. The robot probably changes this file. Keep a backup of the original image.

There is no Boot ROM and no U-Boot: the loader reads from the image, by its
structure, what they would have handed over.

- **Partitions:** MBR with its extended chain.
- **Environment:** the U-Boot environment (the `env` partition of a sunxi
  table, else the start of a partition), with its CRC.
- **Boot command:** `bootcmd` is followed through `run`, `setenv`,
  `ext4load mmc` or `load mmc`, and `bootz ADDRESS [- TREE]`. Any other
  command is refused by name. `ADDRESS` is `0x40008000`.
- **Board description:** the device tree `bootz` names, or else the board
  script of the sunxi U-Boot in the image, passed with ATAGs.

Files are read without replaying the file system's journal: a kernel replaced
just before a run was cut off may be read in its old state.

The command line is the image's `bootargs` (written into `/chosen` of a
device tree); ATAG guests get `maxcpus=1` added, there being one core. The
kernel runs as it is, decompressing itself.

A `sid16.bin` beside the image gives the chip's 16-byte ID; `--chip-id-file
FILE`, or on Fedora the [Chip ID](user-guide.md#chip-id) field, gives it from
elsewhere. An MCP client can give neither.
There is no network. Two runs must not use one
image at the same time: the second is refused, unless the file system it lies on
has no locks.

The card is SD/MMC controller 2 (`0x01c11000`, SPI 62) with its DMA: eMMC
identification, `EXT_CSD`, single and multiple block reads and writes, two
empty boot partitions. Transfers take no virtual time. No erase or trim.

## Entry state

One Cortex-A7 core (Unicorn 2.1.4), ARM state, supervisor mode (secure), IRQ
and FIQ masked (`CPSR=0x1d3`), MMU and caches off. `r1 = 0x1029`,
`r2 = 0x40000100` (a directory; from a flash image it is where the tree or the
ATAGs were loaded), `pc = 0x40008000`. No boot loader, secure monitor, PSCI or
second core. Do not put a `psci` node in the tree.

## Memory map

| Range | What |
| --- | --- |
| `0x00000000`..`0x00054000` | On-chip SRAM (scratch) |
| `0x01000000`..`0x02000000` | Peripheral window. Unmodelled registers are plain storage: they read what was written, else 0 |
| `0x40000000`..`0x60000000` | RAM, 512 MiB |

An access anywhere else ends the run with `UNMAPPED`.

## Timer

Time comes from the ARM generic timer at **24 MHz**. The SoC timers TMR0 and
TMR1 (`0x01c20c00`, SPI 18 and 19) count the same clock; the watchdog and AVS
counters of that block are not modelled. With a device tree:

- the physical and virtual counters and timers, `CVAL`, `TVAL` and `CTL`,
  with any core registers, in any code (compressed images, modules,
  generated code, user space where `CNTKCTL` allows it);
- `CNTFRQ` reads 24 000 000, so the tree needs no `clock-frequency`;
- the physical timer is PPI 14 (interrupt 30), the virtual one PPI 11
  (interrupt 27). There is no hypervisor, so the two counters are equal.

Time is virtual. It advances with the board's 0.5 ms slices, by the length of
idle periods, and by 48 ticks (2 µs) at each counter or `TVAL` read, so a
delay loop ends. Interrupts are looked at between slices: a timer that expires
inside one is taken at its end, up to 0.5 ms later (periodic timers keep their
rate). An idle guest is advanced to its next timer, at most 1 ms at a time, so
that bytes arriving on a serial port are seen.

## Interrupts and WFI

GICv2 (`arm,cortex-a7-gic`), one core, no nesting. High exception vectors
(`0xffff0000`). A pending interrupt is entered at the start of a slice, or, if
IRQs are masked then, as soon as the guest unmasks them. Idle through `WFI`
(`0xe320f003`) in the first 8 MiB of the linear map of a kernel with
`PAGE_OFFSET = 0xc0000000`: then idle time is skipped instead of executed. A
kernel elsewhere runs but its idle time is executed, which is slow.

## Devices a driver can rely on

| Device | Address, interrupt | Model and Linux driver |
| --- | --- | --- |
| Interrupt controller | distributor `0x01c81000`, CPU interface `0x01c82000` | GICv2 |
| Timers TMR0, TMR1 | `0x01c20c00`, SPI 18, 19 | Down counters with reload |
| UART0, console | `0x01c28000`, SPI 0 | 16550-like, `reg-shift = 2`, 24 MHz; transmit drains at once. Use `ns16550a` (`console=ttyS0,115200`): the port is not probed, and the model lacks the loopback the 8250 autoprobe tests |
| UART1, laser scanner | `0x01c28400`, SPI 1 | Receives the scanner's 22-byte packets while the turntable turns |
| UART2, motor MCU | `0x01c28800`, SPI 2 | The link to the STM32 or to your register library |
| PIO | `0x01c20800` | Registers stored. `PH0` routed to PWM0 drives the turntable; `PG13` as output is the MCU idle line |
| PWM0 | `0x01c21400` | Duty of the turntable motor: it turns above 25 %, about 300 rpm at 70 % |
| CCU | `0x01c20000` | PLLs report lock at once; no clock tree |
| TWI1 | `0x01c2b000`, SPI 7 | Controller with the two magnetometers, which stay unpowered unless the AR100 mailbox protocol switches their supply on |
| AR100 mailbox | `0x01c17000`, SPI 49 | The vendor's power-controller protocol only (see `crates/chip-allwinner-r16/src/arisc.rs`) |

Apart from the eMMC of a flash image (above), there is **no** storage, network,
USB, watchdog, RTC, general DMA, display, random number device or power-off (a
guest that halts spins until the run ends). A system from a directory lives in
the initramfs and talks through the serial ports. Leave out drivers for what is
absent; a driver that waits for a status bit of unmodelled hardware hangs.

## ATAG guests

Without a device tree the runner keeps the model the vendor kernel needs:

- the counter is read with `mrrc p15, 0, Rt, Rt2, c14` (`CNTPCT`), and only
  `mcr p15, 0, r0, c14, c2, 0` (`CNTP_TVAL` from `r0`), `mrc`/`mcr p15, 0,
  r3, c14, c2, 1` (`CNTP_CTL` through `r3`) work, found by scanning the
  `Image` once before boot; no virtual timer;
- an interrupt is entered only at a slice boundary, so the idle loop must
  unmask IRQs within a few instructions of its `WFI`;
- bytes 48..52 of `params` are **overwritten** with the length of the
  initramfs, so lay out `ATAG_CORE` (5 words), `ATAG_MEM` (4 words) and
  `ATAG_INITRD2` in that order.

## Trying it

Follow [`examples/linux-s50`](../examples/linux-s50/README.md#running-it).
Console output arrives only once UART0 transmits. If nothing appears, add
`earlycon=uart8250,mmio32,0x01c28000 keep_bootcon` to the tree's `bootargs`.
