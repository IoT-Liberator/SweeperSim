# Build on Fedora x86_64

The app is in `gui/GTK4` (Rust, GTK4, libadwaita, Cairo and OpenGL). It needs GTK 4.12 and libadwaita 1.6 or later.

## Prerequisites

```sh
sudo dnf install gtk4-devel libadwaita-devel mesa-libGL-devel libepoxy-devel \
  pkgconf-pkg-config mesa-dri-drivers adwaita-icon-theme adwaita-sans-fonts \
  adwaita-mono-fonts rust cargo gcc gcc-c++ make patch ninja-build cmake \
  tar gzip curl openssl-devel
```

Use a graphical Fedora session, or Fedora under WSL2 with WSLg. Keep the checkout on a Linux filesystem. The first build downloads Cargo crates and the Unicorn 2.1.4 source.

## Build

```sh
bash tools/build-gtk.sh
target/release/sweepersim-gtk
```

| Switch | Effect |
| --- | --- |
| `--native-only` | Skip Unicorn and the R16 worker |
| `--offline` | Use only what an earlier build downloaded |
| `--test` | Run the checks below |
| `--run [options]` | Start the app; give it last, the rest goes to the app |

The build uses one Cargo job unless you set `CARGO_BUILD_JOBS`. Keep the app beside `libsweepersim_engine.so`, as the build leaves them in `target/release`.

## Package

Both packages need a full build (without `--native-only`). The version is the argument.

### Flatpak

Needs `flatpak` and `binutils`.

```sh
bash tools/build-flatpak.sh 0.1.5
cd target/dist
sha256sum --check SweeperSim-0.1.5-linux-x86_64.flatpak.sha256
flatpak install --user ./SweeperSim-0.1.5-linux-x86_64.flatpak
flatpak run org.iotliberator.SweeperSim
```

The bundle uses the GNOME Platform 51 runtime from Flathub. It has Wayland or X11 and DRI access, no network and no general access to your home directory: choose your files in the file chooser.

### AppImage

Set `APPIMAGETOOL` to an appimagetool binary and `APPIMAGE_RUNTIME` to a type 2 runtime file. The image needs a glibc at least as new as the build machine's.

```sh
bash tools/build-appimage.sh 0.1.5
```

## Test

`--test` runs the model and scene validator, the engine's view tests, the shared-code and worker tests, the firmware verifier, a C interface check and the app's probes. The probes need a display.

| Probe | What it drives |
| --- | --- |
| `--self-test native` | The public native example; saves window captures under `target/gtk-checks` |
| `--self-test bench` | A small STM32 program on the MCU bench |
| `--self-test echo` | A UART echo program on the emulated R16 (needs the worker) |

Set `SWEEPERSIM_TEST_DARK=1` to run the native probe in the dark theme. An installed package takes the same options, for example `flatpak run org.iotliberator.SweeperSim --self-test native`.

The board probe needs your own images and a saved preset. It presses Start at 120 simulated seconds and checks movement, sensors, map, consoles, pause, resume, stop and the electrical channels.

```sh
target/release/sweepersim-gtk --last-board --isometric --record NEW_FILE.tlm --power --self-test board
```

### Pointer check

Clicks the model list of the Mechanics screen with real X11 events. Needs Xvfb and libXtst.

```sh
rustc --edition 2021 tools/diag/gtk-pointer.rs -o target/gtk-pointer
SWEEPERSIM_XVFB_POINTER=1 GDK_BACKEND=x11 GTK_A11Y=none xvfb-run -n 98 \
  -s '-screen 0 1700x1060x24' bash -o pipefail -c \
  'target/release/sweepersim-gtk --self-test native | target/gtk-pointer'
```
