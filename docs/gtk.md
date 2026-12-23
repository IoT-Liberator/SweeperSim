# SweeperSim Desktop for Fedora x86_64

The native Rust client uses GTK4, libadwaita, Cairo and GtkGLArea.
`gui/GTK4` owns the windows, controls, gestures and drawing.
`gui/shared` owns the portable Rust session, firmware inputs, scene reader
and bindings to the simulator. The Rust runtime supplies physics, soft surfaces,
history, articulated poses, brush paths, scan projection, aligned SLAM and TLM2
readings. The runtime's `view-trace.h` supplies event parsing, filtering,
counts, console assembly and event CSV. The stream decoder in `view-stream.h`
provides the current LiDAR turn and samples the displayed trail from POSE.
Each flagged line reaches the clock before the map. A decoded batch is
passed to the trace once. A session retains
up to 65,536 display events. Only the separate Allwinner R16 worker loads Unicorn. It communicates with
the runtime through shared memory and two pipes.

## Build and launch

Use a graphical Fedora session or Fedora under WSL2 with WSLg. Keep the tree
on a Linux filesystem in a path without spaces for Unicorn's configure step.
Install the build dependencies as root, then build and run as a regular user.

```sh
sudo dnf install gtk4-devel libadwaita-devel mesa-libGL-devel libepoxy-devel \
  pkgconf-pkg-config mesa-dri-drivers adwaita-icon-theme adwaita-sans-fonts \
  adwaita-mono-fonts rust cargo gcc gcc-c++ make patch ninja-build cmake \
  tar gzip curl openssl-devel
CARGO_BUILD_JOBS=1 CMAKE_BUILD_PARALLEL_LEVEL=1 bash tools/build-gtk.sh --test
target/release/sweepersim-gtk
```

Fedora's curl-minimal also works. GTK 4.12 and libadwaita 1.6 or later are
required. The first build fetches Cargo dependencies and the pinned Unicorn
2.1.4 source archive. Repeat from cache with `bash tools/build-gtk.sh --offline --test`.
Use `--native-only` to skip the R16 worker. Keep the executable beside
`libsweepersim_engine.so` in the tree. The runtime search path includes `$ORIGIN`.
Cargo lockfiles for the front end and validator are independent of the simulator
workspace.

## Flatpak for Linux x86_64

After a full release build with the worker, install the `flatpak` and
`binutils` packages. Run the following as a regular user.

```sh
bash tools/build-flatpak.sh 0.1.5
cd target/dist
sha256sum --check SweeperSim-0.1.5-linux-x86_64.flatpak.sha256
flatpak install --user ./SweeperSim-0.1.5-linux-x86_64.flatpak
flatpak run org.iotliberator.SweeperSim
```

The stable bundle targets GNOME Platform 51. Allow Flatpak to fetch missing
runtime components from Flathub on first install. The application uses
Wayland or X11 and DRI. It has no network or general home directory access.
Use the file chooser for external inputs. The default map runs entirely
inside the sandbox. Profile paths from an unpackaged build are separate.
Run the public probes on the installed bundle with
`flatpak run org.iotliberator.SweeperSim --self-test native`, then repeat with
`bench` and `echo`.

## Sessions

The default session uses the two public native firmware entry points and
the bundled default map. Open **Session settings** to select native firmware, an
STM32 bench or STM32 plus R16. The board requires the scene, STM32 image
and Linux boot directory. An optional kernel overrides the default Image.
**Save paths** stores the four paths in the current user's configuration
directory under `sweepersim/board.json` with file mode 0600. Select a preset
and press **Load** to review its paths. **Cancel** returns to the running
session. **Start session** applies the form. Removing a preset requires
confirmation and leaves the board files intact.

```sh
target/release/sweepersim-gtk --last-board --isometric
target/release/sweepersim-gtk --scene ROOM.json --mcu MCU.so --nav NAV.so
target/release/sweepersim-gtk --scene ROOM.json --flash STM32.bin
target/release/sweepersim-gtk --scene ROOM.json --flash STM32.bin --boot BOOT_DIR --kernel KERNEL
```

Use `--record NEW_FILE.tlm` for a new recording, `--power` for board electrical
channels and `--start-at SECONDS` for a scheduled Start. A restart clears the
one-shot recording destination. Keep local board inputs, paths, recordings
and console output out of source bundles.

## Controls

Use the header buttons for Pause, Step, Reset and speed. F10 opens the
main menu with Stop, session settings, appearance and About. Ctrl+? shows
the keyboard shortcuts. The Adwaita switcher moves to the bottom below
1090 logical pixels. Ctrl+I opens the robot sidebar when it is folded.
Use **Layers** for the trail, LiDAR rays, contacts, zones and brush coverage.
The scene's overflow menu contains Follow, rotation,
map projection and the detached map and LiDAR windows.

The light and dark drawings come from the [shared Rust presentation](desktop-views.md).
For the dark native screenshot probe set `SWEEPERSIM_TEST_DARK=1`.

- **Simulation** offers pan and zoom, isometric and follow modes, rooms, contacts,
  LiDAR, brush coverage and a switchable SLAM overlay. The independent map window
  can compare the registered result with a five-centimetre horizontal slice at
  the scanner height. A surface mesh is required for the reference. The LiDAR
  scope shows active returns in robot coordinates. The native example has no
  firmware map or UART stream.
- **MCU Focus** shows the peripheral wiring and transfers. In the lower dock
  select MCU and Linux channels independently, set the span and drag the review
  slider. **Last transfer** returns to the latest data. UART0 accepts input and STM32
  USART1 is read-only.
- **Mechanics** reads the same three indexed meshes, station geometry, materials
  and decals under `robots/` as the other desktop renderers. Preview
  selection is independent of the active robot. Drag to orbit and scroll to zoom.
  The live pose comes from the common rig and the Physics view uses its history.
- Use Space to run or pause, F8 to step, Ctrl+R to restart and Ctrl+. to stop.
  In the STM32 bench, use Starting pose to place the robot on the floor.
  Drive and Brake send the requested velocity and turn rate. The floor view
  uses the scene coordinate system after placement.
  Narrow layouts collapse the robot panel and stack the lower dock.

## Verification

Run the portable mesh and SDF validator independently on Windows, Linux or macOS.

```sh
cargo run --release --locked --manifest-path gui/shared/Cargo.toml --bin scene-check
```

The build script's `--test` runs the validator, IPC and rig tests, the C ABI
smoke test and native GTK window probes. With board support it includes the
worker tests and a synthetic UART echo program. Run a specific probe with
`--self-test native`, `--self-test bench` or `--self-test echo`. Only the public
native example captures windows under `target/gtk-checks`.

An optional local board probe takes a saved board and a new recording file.
It issues Start at 120 simulated seconds, checks motion, encoders, SLAM,
sensors, mesh display, console traffic, pause, resume, shutdown and electrical
readout. It does not take screenshots.

```sh
target/release/sweepersim-gtk --last-board --isometric --record NEW_FILE.tlm --power --self-test board
```

## Native drive profiles

Use `--s50` for the two-role S50 Rust library. An explicit `--nav`, `--mcu` or `--scene` after the profile overrides that field. The independent firmware verifier uses the built artifacts.

### Optional pointer regression

Use a fresh virtual X11 display with Xvfb and libXtst. The driver
receives the screen coordinates of each button from the public probe,
clicks ten times to open the model list and ten times to select a row,
then verifies the result. Run this from the source root after building.

```sh
rustc --edition 2021 tools/diag/gtk-pointer.rs -o target/gtk-pointer
SWEEPERSIM_XVFB_POINTER=1 GDK_BACKEND=x11 GTK_A11Y=none xvfb-run -n 98 \
  -s '-screen 0 1700x1060x24' bash -o pipefail -c \
  'target/release/sweepersim-gtk --self-test native | target/gtk-pointer'
```
