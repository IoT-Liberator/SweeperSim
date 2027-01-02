# User guide

SweeperSim has three desktop apps: SwiftUI on macOS, WinUI 3 on Windows x64 and GTK4 with libadwaita on Fedora. They drive the same engine. This guide says what is on screen and where the apps differ.

To build them: macOS in the [README](../README.md), [Windows](build-windows.md), [Fedora](build-fedora.md). Keyboard shortcuts: [interface guidelines](interface-guidelines.md#keyboard-shortcuts).

## Install

| System | Package |
| --- | --- |
| macOS 26 or later, Apple silicon | `.dmg` |
| Windows 10 (build 19041) or later, x64 | `.msi` |
| Linux x86_64 with GNOME Platform 51 | `.flatpak` |
| Linux x86_64 with a glibc as new as Fedora 45's | `.AppImage` |

Take the package of your system from the [latest release](https://github.com/IoT-Liberator/SweeperSim/releases/latest). Each holds the desktop app and `sweepersim`, the [command line](#the-command-line-in-the-packages) with the MCP server.

### Check the download

`SHA256SUMS`, beside the packages of a release, lists the checksum of each file. In the folder with your download:

```sh
shasum -a 256 -c SHA256SUMS --ignore-missing      # macOS
sha256sum -c SHA256SUMS --ignore-missing          # Linux
```

On Windows, compare the output of `Get-FileHash .\SweeperSim-X.Y.Z-win-x64.msi` with the line in `SHA256SUMS`.

### Open an unsigned package

No package is signed with a developer certificate, and the macOS app is not notarised. Your system warns you; continue only if the checksum matches.

- **macOS:** open the disk image and drag the app to Applications. The app is signed ad hoc. After the first blocked launch, open **System Settings → Privacy & Security** and choose **Open Anyway**.
- **Windows:** SmartScreen reports an unknown publisher. Choose **More info**, then **Run anyway**. The app installs for the current user.
- **Linux, Flatpak:** `flatpak install --user ./SweeperSim-X.Y.Z-linux-x86_64.flatpak`, then `flatpak run org.iot_liberator.SweeperSim`.
- **Linux, AppImage:** `chmod +x SweeperSim-X.Y.Z-linux-x86_64.AppImage`, then run it.

### The command line in the packages

`sweepersim` runs sessions without a window and is, as `sweepersim mcp`, the [MCP server](mcp.md). It comes with the demo libraries and the scenes of its package.

**macOS.** It is `/Applications/SweeperSim.app/Contents/Resources/bin/sweepersim`. To call it by name, link it from a folder of your `PATH`:

```sh
sudo mkdir -p /usr/local/bin && sudo ln -sf /Applications/SweeperSim.app/Contents/Resources/bin/sweepersim /usr/local/bin/sweepersim
```

The demo libraries are `Contents/Frameworks/lib*.dylib` in the app and the scenes are in `Contents/Resources/scenes`.

**Windows.** The installer adds `sweepersim` to your user's `PATH`; open a new terminal after installing. It is `%LOCALAPPDATA%\Programs\SweeperSim\cli\sweepersim.cmd`, which starts `sweepersim-cli.exe` in the folder above. The demo libraries (`*.dll`) and `scenes` are in that folder.

**Linux, Flatpak.**

```sh
flatpak run --command=sweepersim org.iot_liberator.SweeperSim --version
```

It runs inside the sandbox: the demo libraries are `/app/lib/sweepersim/lib*.so`, the scenes `/app/lib/sweepersim/scenes`. It cannot see your files unless you name their folder, as `flatpak run --filesystem="$PWD" --command=sweepersim …`, and give paths below it. Without that, redirect the events (`> run.ndjson`) instead of using `--output`. A library built outside is loaded against the C library of GNOME Platform 51, so one that needs a newer one does not load. There is no network, which the command line and the MCP server do not use.

**Linux, AppImage.** A link named `sweepersim` to the image is the command line:

```sh
ln -s "$PWD/SweeperSim-X.Y.Z-linux-x86_64.AppImage" ~/.local/bin/sweepersim
```

`sweepersim mcp` finds its demo libraries by itself. `sweepersim run` takes paths, so copy the files you name out of the image, into `./squashfs-root/usr/lib/sweepersim`:

```sh
./SweeperSim-X.Y.Z-linux-x86_64.AppImage --appimage-extract 'usr/lib/sweepersim/*'
```

A first run, with `LIBRARY` and `SCENE` as above (`libminimal_universal` and `default/house.json`):

```sh
sweepersim run --scene SCENE --processor all=library:LIBRARY --for 20s --press-start-at 200ms --pace max > run.ndjson
```

For emulated Linux, `sweepersim run` finds the emulator in its package by itself. A build of your own is told where it is: `--unicorn-library` and `--shim-dir`, for the K10+ `--shim-dir` alone. `sweepersim mcp` offers the S50's emulated Linux only when both are given; a package holds them as `libunicorn.2.dylib` in `Contents/Frameworks` (macOS), `worker\unicorn.dll` in `worker` (Windows) and `libunicorn.so.2` in `/app/lib/sweepersim/worker` or `usr/lib/sweepersim/worker` (Linux).

## First run

| | macOS | Windows and Fedora |
| --- | --- | --- |
| At launch | Nothing runs. Choose **Run**. | A session is already running. |
| Session the first time | The bundled S50 example libraries, or the emulated board if the app was built with your images | The S50 sweep example library, for both processors |
| Scene | House | House |

Then press **A · Start / Clean**. The physical keys work only while a session runs. Until the first run ever, the scene says so.

What a hand can take off the robot (dust bin, mop cloth, water tank) is a checkable item: in the **Simulation** menu on macOS, in the main menu on Fedora and in the command bar's **…** menu on Windows.

## Screens

- **Simulation.** The house, the robot and the scanner. Below: the Linux UART0 console and, for a robot and run that have them, the STM32 USART1 console (read-only) and the logic analyzer. At the side: the robot's sensors, its keys and six telemetry tiles.
- **MCU Focus.** The STM32: registers, peripherals, the wiring diagram and recent transfers.
- **3D Model.** The robot without its station: orbit, zoom, top, underside and label views, brush preview. The right column of Simulation is beside it, with the joints' positions. Robots and their models are listed in [`robots/`](../robots/README.md).
- **Physics.** The graphs of the physics history, with the same column beside them.

A console line longer than 200 characters, such as a robot's map, shows its beginning and an ellipsis. A recording has the whole line. With the MCU alone, which has no recording, a long line goes on in the next one.

The physics history (wheel speed, suspension, wheel load, roll and pitch and more, sampled at 400 Hz) is recorded whichever screen is in front.

A screen shows what the robot and the chosen processors have. A robot with one processor, such as the [K10+](../robots/k10-plus/README.md), has no MCU Focus, logic analyzer or MCU clock, and its keys are the ones its description names. It has no MCU console either, except that a K10+ run from its flash image shows there, read only, what goes over the [link to its radio processor](../robots/k10-plus/README.md#the-link-to-the-radio-processor), one line for each frame. The robot map and typing at the Linux console need a run that offers them. A run of firmware libraries alone, without an emulated board, the S50's emulated Linux and the K10+'s emulated Linux give a map. The S50's emulated Linux takes typing, the K10+'s does not.

### Scene controls

Drag to pan. Zoom with the buttons, with a pinch on macOS or with the scroll wheel on Windows and Fedora. The view starts isometric. You can switch to the top view, follow the robot and, in the isometric view, turn by quarters.

All three apps have the same layers: Trail, Main brush, Side brush, LiDAR, Point cloud, Robot map, Contacts and Zones. A legend explains the colours while a brush layer is on.

A scanner's rays are drawn as they run: from the lens's own height, tilted with the robot, to where they end, on a floor, a rug or a sill where the beam dips to it. In a scene without a mesh the beam is level.

**Point cloud** (off at the start) shows every place the scanner's light has come back from since the start of the run, one dot for each 5 mm of surface, hidden by walls and furniture like the rest. It can be turned and zoomed while the run goes on, waits or is over, until the next one starts. A point seen by way of glass is where the light really ended, in the mirrored rays' colour. It holds at most 4,194,304 points.

A scanner's ray that a pane of glass mirrors is drawn as the light goes: to the pane, and from there in another colour (magenta over a light floor, lemon over a dark one) to the surface it really comes from, with its point there. The robot takes that surface to be behind the pane, and so do its map and the lidar scope. A ray that brings nothing back is drawn thinner, without a point, to where something stopped its light.

The robot map is the map the robot's software builds: the S50's own Linux application on the emulated R16, the K10+'s own programs on the emulated RK3308, or, in a run of firmware libraries alone, without an emulated board, libraries that [print their map](firmware-interface.md#console-and-evaluation). All three apps show it over the house, compare the two side by side and have a **Map window** and a **LiDAR scope** window; the K10+'s map is [laid over the house once the robot has driven](known-limits.md#switchbot-k10).

### Separate windows and exports

| | macOS | Windows | Fedora |
| --- | --- | --- | --- |
| Robot inspector window | Yes | Yes | Yes |
| Analyzer window | Yes | Yes | Yes |
| CSV export (transfers, lidar scan) | Yes, **File** menu | Yes | Yes, main menu |

## Opening files

Drop a scene file (`.json`) on the window to open it, or a robot description (`.sdf`) to get the session settings with that robot chosen. While the settings or a dialog are open, a dropped file is ignored.

The apps also open the file named on their command line. The packages offer SweeperSim in **Open with** for JSON files and leave the default as it was: the installed app on Windows, the Flatpak and the AppImage (once its desktop file is installed) on Fedora. Each file opened this way starts a window of its own.

A scene opened from a file is listed with the other scenes, and among the recent documents of your desktop (Fedora) or of Windows, where the installed app also shows it in its jump list.

The settings start from the robot and files last chosen. One that is gone is named there. The first run after opening uses them too, and on Windows and Linux starts by itself. An image is not started without your click, because a run changes it: until then that robot runs its demo firmware, and the app says so. So it does when a file is gone.

## Session settings

Open them from the robot's name (macOS, Windows), the **Simulation** menu (macOS) or the main menu (Fedora). Nothing changes until **Start session**.

1. **Scene:** a scene that comes with the app, such as House or Bathroom, or another scene file ([scene format](scene-format.md)).
2. **Robot:** a built-in model, or a robot description (`.sdf`) of your own: **Browse…** beside the list on Windows and Fedora, `--robot FILE` on macOS. The description decides what can be emulated.
3. **Processors:**
   - A robot with one processor (the K10+'s RK3308): a firmware library, or **From a flash image**. It has no MCU file. With the flash image comes **CPU engine**:
     - **Automatic**, the default: virtualised where the computer can, else emulated.
     - **Virtualised**: on the computer's own cores, for example on a Mac with Apple silicon. Where the computer cannot, it is not listed, and the screen says why.
     - **Emulated**: on any computer, several times slower than real time ([how slow](known-limits.md#switchbot-k10)). One image and one seed give one run.

     The choice is kept for each robot and saved with **Save paths**. While the run goes, the status bar says **Linux CPU, emulated** or **Linux CPU, virtualised**.
   - The MCU (STM32F103 on the S50): a firmware library or a register library, or **Emulated, from a flash image**.
   - The Linux processor (Allwinner R16 on the S50): a firmware library or a register library, **Emulated, from a Linux boot directory** or **from a flash image**, or **Not simulated (MCU bench)**.

A **firmware library** is your firmware built for this computer; no chip is emulated, so it takes every processor or none, or the whole robot at once. A **register library** drives an emulated chip's registers in place of its firmware, and can stand beside an emulated processor.

A session starts once every file its choices need is chosen.

A session that cannot start says why, and the run before it stays. If the first session after the app opens cannot start, the built-in scene opens instead, with the robot's example files; you get an error screen only if that fails too.

The apps remember the robot you last started from this form and each robot's files. In the next launch the form shows them, and says which file is no longer there. An image among them starts only with **Start session**. macOS keeps them in `preferences.json`, beside the saved paths below.

| Choice | macOS | Windows and Fedora |
| --- | --- | --- |
| Register library for one processor, emulation for the other | Yes | Yes |
| Run two register libraries on the emulated S50 board | **Connect the libraries through the emulated board** | The same. The apps bring no example register library: browse to your own |
| **Map saving** on the emulated R16 (the robot keeps its map) | Yes | Yes |
| Record to a chosen file | Yes | Yes |

macOS also has **File > Open Scene…** and a list of the packaged and opened scenes. The scene cannot be changed while a session runs.

### Chip ID

The S50's Linux processor, like the real chip, has a 16-byte unique ID. Without it the robot's original navigation may not run. Where the Linux processor is emulated, the session settings of all three apps have a **Chip ID** field for it, under the Linux image or directory: paste the 32 hexadecimal digits (spaces, line breaks, colons, dashes and `0x` are dropped). They are the file's bytes in order, as `xxd -p sid16.bin` prints them; some tools print four 32-bit words instead, with each word's bytes reversed. The field is hidden like a password; show it with the eye button (macOS, Fedora) or by holding the reveal button (Windows, which offers it for what you have just typed or pasted, not for a kept ID).

| The field says | Meaning |
| --- | --- |
| Found beside the image | The field is empty and a `sid16.bin` (16 bytes) beside the image or in the boot directory is used |
| Given here | The field's ID is used, also where there is such a file |
| Paste your chip's ID here | There is neither. The Flatpak sees only the image you choose, never a file beside it, so this is the way there |

It is the number of your own chip: the simulator makes none up and changes no check of the robot's programs. **Do not share it.** The app keeps it in a file of its own for each robot model, `chip_id_MODEL.bin` (Fedora: `~/.config/sweepersim/`, in the Flatpak its own configuration folder; macOS: the app's folder in `~/Library/Application Support/`, both readable by you only; Windows: `%LOCALAPPDATA%\SweeperSim\`, protected as your profile is), and removes it when you empty the field. It is not in the preferences or the saved paths. The robot's own programs can read the number and may print it: look through a run's console and recordings before you share them.

The command line takes a file, never the number: `sweepersim run --chip-id-file FILE`.

### Saved paths

Each app can save one preset: the robot, the scene and the files of both processors of an emulated board. **Load** puts the paths back into the form for you to check; removing the preset keeps your files.

- Fedora: `~/.config/sweepersim/board.json`, readable by you only.
- Windows: `%LOCALAPPDATA%\SweeperSim\board.json`.
- macOS: `board.json` in `~/Library/Application Support/`, in the app's own folder.

macOS also takes default images from the build (below) and remembers the opened scenes and the height of the console area.

## Use your own firmware and images

Dump images only from a device you own, and keep them outside the checkout. None are included, and none may be added.

- **STM32F103 flash image.** Choose **Emulated, from a flash image** for the MCU and browse to the image.
- **Linux on the R16.** Choose **Emulated, from a Linux boot directory** and a prepared directory that holds `Image`, `params`, `fex.bin`, `flat.cpio` and `app/start`. A kernel file overrides `Image`. The tool that prepares a vendor system is not part of this repository.
- **Your own controller.** Build a firmware library that implements the [firmware interface](firmware-interface.md) (`.dylib`, `.so` or `.dll`) and choose it as the robot library, or one for each processor. Start from [`examples/sweep`](../examples/sweep/) or [`examples/minimal-universal`](../examples/minimal-universal/).
- **K10+ flash image.** The RK3308 boots it and probably writes to it: choose a copy. [The K10+ page](../robots/k10-plus/README.md#in-an-app) says what the file is.
- **Your own Linux.** See [`examples/linux-s50`](../examples/linux-s50/) and [Linux boot](linux-boot.md).

On macOS you can also set these when you build. The paths are written into the local app bundle, and the app then starts with the emulated board:

| Variable at build time | Meaning |
| --- | --- |
| `SWEEPERSIM_FIRMWARE` | STM32 flash image |
| `SWEEPERSIM_LINUX_DIR` | Prepared Linux directory; default: two levels above the image file |
| `SWEEPERSIM_SCENE` | Default scene |
| `SWEEPERSIM_RECORDINGS_DIR` | Where this build records |

## Run controls

| Control | macOS | Windows and Fedora |
| --- | --- | --- |
| Run, pause, stop | All sessions | All sessions |
| Step | All but the emulated S50 board | All but the emulated S50 board |
| Reset or restart | Restarts any session | Restarts any session |
| Speed ¼× to 4× | All but the emulated S50 board | All but the emulated S50 board |
| UART0 command | Running session on the emulated board | Running session with the emulated R16 |

A value the engine does not report is shown as "no signal", "not modelled" or "—". "Not modelled" means that the robot has the part and the engine does not simulate it; the dock receivers read "no station in the scene" where it is simulated and the scene has no station.

### MCU bench

The STM32 runs alone, without Linux. A stand-in on its serial link plays the Linux side: once the firmware has the link on, it asks for the version, at most 50 times, and drives from the answer on. Step by one instruction up to 200 ms, run to the next reply or the next IMU read, read all registers, drive the robot with forward and turn setpoints, and set its starting pose. Without a window, `sweepersim run` with only the MCU's image (`--firmware` or `--custom-firmware`) runs it as a session:

```sh
cargo run --release -p sweepersim-engine --bin sweepersim -- run --custom-firmware mcu.bin \
  --scene scenes/bathroom/bathroom.json --for 2s --trace --send mcu.usart1.rx=68656c70@1s --registers
```

With `--trace` the recording holds the bytes on the serial ports, the SPI words, the data-ready pin and the encoder edges. `--send` puts bytes on the service console (`mcu.usart1.rx`, once the firmware has set its baud rate) or on the link (`mcu.usart2.rx`, beside the stand-in's own). `--no-stand-in` leaves the link to you: nothing asks the firmware for its version or drives it, and the link carries only what `--send` puts there. `--registers` records the core's registers and those of the serial ports and the SPI when the run ends, for an image given with `--custom-firmware`. To stop, step and look in between, use [MCP](mcp.md) (`mcu_inspect` reads registers and memory).

## Recording

The apps write a log of each run by themselves and, when you choose a new file in session settings, a recording there; the MCU bench cannot record. Existing files are never overwritten. [What each app writes, where and for how long](telemetry.md#what-the-apps-write), the electrical channels, the viewer and the CSV tools are in [telemetry](telemetry.md). Fedora opens the viewer from **Recording viewer…** in the main menu.

`sweepersim run --record-slam FILE` on an emulated Linux also writes what Linux receives from its sensors and the microcontroller, with the true pose. `sweepersim-slam-replay FILE`, which the packages do not hold (`cargo build --release -p sweepersim-engine --bin sweepersim-slam-replay`), runs the simulator's own scan matcher over such a file and can write its poses, grids and rays (`sweepersim-slam-replay --help`).

Logs and recordings can contain data from your firmware and your home. Keep them private.

## Command-line options

The headless tools are separate ([how to call them](#the-command-line-in-the-packages)): `sweepersim --help`, [MCP](mcp.md) and the [firmware interface](firmware-interface.md). Beside the panel keys, a K10+ run from its flash image takes the commands of its phone app. In the apps they are in the **Commands** drop-down under the physical buttons; a run that takes none shows no drop-down. From a terminal:

| `sweepersim run` | |
| --- | --- |
| `--command-at TIME ID` | Give the command `clean` or `dock` at a virtual time, such as `--command-at 2m clean`; repeatable. A command given before the robot's programs listen is lost |
| `commands = ["2m clean"]` | The same in a `--config` file, under `[run]` |
| `--cpu auto\|emulate\|virtualize` | How the K10+'s processor is run: `auto`, the default, virtualises where the computer can and emulates elsewhere; `--config` key `cpu`. The packages carry the emulator; [how it works](../crates/hypervisor-worker/README.md#emulating-instead) |

`SWEEPERSIM_UNICORN_WORKER`, `SWEEPERSIM_UNICORN_A64_WORKER` and `SWEEPERSIM_HYPERVISOR_WORKER` give the path of an emulator's worker program that is not beside `sweepersim` or in the app. `--unicorn-worker` wins over the variable.

### Repeated runs

One cleaning compared with one says little: with another noise seed the robot drives another way. `sweepersim repeat` does the same run with seeds 1..N, one after another (`--jobs J` for J at a time), and prints each run's figures with their median, smallest and largest:

```sh
sweepersim repeat --runs 5 --robot switchbot_k10_plus --scene scenes/bathroom/bathroom.json \
  --processor all=library:libsweep_k10plus.dylib --press-start-at 1s --for 600s
```

It takes the options of `run`, with a scene JSON file and `--for`. `--keep DIR` keeps each run's recording as `seed-N.ndjson`; `--beside FILE` adds a row for another recording of that format, taken as made in the same scene. The same seed gives the same figures. A run of the S50's images takes no seed, so `repeat` refuses it; its firmware libraries and the K10+'s programs take one.

`end` is the last `@phase` the firmware [printed](firmware-interface.md#console-and-evaluation) and `end at s` when it began; `pose err m` is the RMS error of its `@pose`. Without those lines the columns show `-`. Wheel slip and sill crossings are not in a recording, so not in the table.

### macOS

| Option or variable | Meaning |
| --- | --- |
| `--robot ID\|FILE`, `SWEEPERSIM_ROBOT` | Built-in robot id, or an SDF description of your own; the option wins |
| `SWEEPERSIM_SCENE` | Scene to offer first, if the build recorded no other |
| `SWEEPERSIM_RECORDINGS_DIR` | [Recording folder](telemetry.md#what-the-apps-write), on every system |
| `SWEEPERSIM_LABEL_SVG` | SVG artwork for the S50's label plate. The `LabelSVG` user default can also supply the file. |

Start the executable inside the bundle to pass these:

```sh
dist/SweeperSim.app/Contents/MacOS/SweeperSim --robot roborock_s6_pure
```

### Fedora (`sweepersim-gtk`)

| Option | Meaning |
| --- | --- |
| `--scene FILE` | Scene |
| `--robot NAME` | The robot, by its built-in name or a description file |
| `--library FILE` | One library for the whole robot |
| `--mcu FILE`, `--nav FILE` | One library for each processor |
| `--flash FILE` (`--firmware`) | STM32 image; alone it starts the MCU bench |
| `--boot DIR` (`--linux-root`) | Linux directory; with `--flash`, the emulated board |
| `--linux-flash FILE` | The whole flash image of the Linux processor, instead of the directory; the run writes to it |
| `--kernel FILE` | Kernel instead of the directory's `Image` |
| `--map-saving` | Turn the robot's Map saving on |
| `--last-board` | Load the saved preset |
| `--record FILE`, `--power` | New recording; add electrical channels (emulated board) |
| `--start-at SECONDS` | Press Start at this simulated time |
| `FILE.json`, `FILE.sdf` | A scene to open, or a robot to offer in the settings |
| `--self-test NAME` | [Test probes](build-fedora.md#test) |

`--last-board` replaces the whole session, so put it first.

```sh
target/release/sweepersim-gtk --scene ROOM.json --flash STM32.bin --boot BOOT_DIR
```

On a computer without a graphics driver, such as a virtual machine or WSL, start it with `GSK_RENDERER=cairo`: measured on Fedora in WSL, it took about 110 MB less memory and answered **Pause** in 0.1 s instead of 0.18 s.

### Windows (`SweeperSim.exe`)

| Option | Meaning |
| --- | --- |
| `FILE.json`, `FILE.sdf` | A scene to open, or a robot to offer in the settings |
| `--profile FILE` | Start with a saved preset file |
| `--preview` | Start the default session and press **A**. Light theme; add `--dark` for dark, `--settings` or `--focus` to open that screen |
| `--self-test`, `--bench-test`, `--echo-test`, `--board-test` | [Test probes](build-windows.md#test) |

## Appearance

All apps follow the system's light or dark setting. Fedora's main menu can force light or dark.

With reduced motion (Windows: animation effects off; Fedora: animations off), the brushes of the 3D Model's preview rest until you turn them on. With increased contrast (a Windows contrast theme, Fedora's high contrast), the lines and words of the drawings are stronger. Text follows the system's text size, except the text inside drawings.
