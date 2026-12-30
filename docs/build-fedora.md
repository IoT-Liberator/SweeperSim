# Build on Fedora x86_64

The app is in `gui/GTK4` (Rust, GTK4, libadwaita, Cairo and OpenGL). It needs GTK 4.12 and libadwaita 1.6 or later.

## Prerequisites

```sh
sudo dnf install gtk4-devel libadwaita-devel mesa-libGL-devel libepoxy-devel \
  pkgconf-pkg-config mesa-dri-drivers adwaita-icon-theme adwaita-sans-fonts \
  adwaita-mono-fonts rust cargo gcc gcc-c++ make patch ninja-build cmake \
  tar gzip curl
```

Rust 1.95 or later is needed; rustup takes the version in [`rust-toolchain.toml`](../rust-toolchain.toml). Use a graphical Fedora session, or Fedora under WSL2 with WSLg. Where Mesa cannot use the graphics card under WSLg (no Direct3D 12 driver), everything is drawn in software and the app answers slowly. Keep the checkout on a Linux filesystem, in a path without spaces or colons: Unicorn's configure step stops otherwise. The first build downloads Cargo crates and the Unicorn 2.1.4 source.

## Build

```sh
bash tools/build-linux.sh
target/release/sweepersim-gtk
```

| Switch | Effect |
| --- | --- |
| `--native-only` | Skip Unicorn and the R16 worker |
| `--offline` | Use only what an earlier build downloaded |
| `--test` | Run the checks below |
| `--run [options]` | Start the app; give it last, the rest goes to the app |

A first build with `--test` takes about 15 minutes and 2 GB of disk. The build uses one Cargo job unless you set `CARGO_BUILD_JOBS`.

## Package

Both packages need a full build (without `--native-only`). The version is the one in [`VERSION`](../VERSION).

### Flatpak

Needs `flatpak`, `binutils`, `appstream`, `appstream-compose` and `desktop-file-utils`. What a software centre shows is in `tools/package/linux/org.iot_liberator.SweeperSim.metainfo.xml`; its newest release must be the one in `VERSION`.

```sh
bash tools/build-flatpak.sh
bundle=SweeperSim-$(cat VERSION)-linux-x86_64.flatpak
cd target/dist
sha256sum --check "$bundle.sha256"
flatpak install --user "./$bundle"
flatpak run org.iot_liberator.SweeperSim
```

The bundle uses the GNOME Platform 51 runtime from Flathub. It has Wayland or X11 and DRI access, no network and no general access to your home directory: choose your files in the file chooser.

### AppImage

Set `APPIMAGETOOL` to an appimagetool binary and `APPIMAGE_RUNTIME` to a type 2 runtime file. The image needs a glibc at least as new as the build machine's. It also needs the `file` package. CI takes both tools from the AppImage project; [`package.yml`](../.github/workflows/package.yml) has their addresses and checksums.

```sh
bash tools/build-appimage.sh
```

## Test

`--test` runs the model and scene validator, the engine's view and default-scene tests, the shared-code and worker tests, a C interface check and the app's probes. The probes need a display.

| Probe | What it drives |
| --- | --- |
| `--self-test native` | The public native example; saves window captures under `target/gtk-checks` |
| `--self-test bench` | A small STM32 program on the MCU bench |
| `--self-test echo` | A UART echo program on the emulated R16 (needs the worker) |

Set `SWEEPERSIM_TEST_DARK=1` to run the native probe in the dark theme. An installed package takes the same options, for example `flatpak run org.iot_liberator.SweeperSim --self-test native`.

The board probe needs your own images and a saved preset. It presses Start at 120 simulated seconds and checks movement, sensors, map, consoles, pause, resume, stop and the electrical channels.

```sh
target/release/sweepersim-gtk --last-board --record NEW_FILE.tlm --power --self-test board
```

`tools/package/linux/ui-check.py APP` uses the built app or a package as a person does: keys, menus and dialogs on a virtual display while the pointer moves, checked through the accessibility tree. On a computer with podman, `tools/package/linux/ui-check-podman.sh SweeperSim-X.Y.Z-linux-x86_64.AppImage` runs it in a Fedora container; the packages it needs are listed there.
