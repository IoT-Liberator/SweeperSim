## What is new

- **The same elements on all three systems.** Sensors, plots, map windows, inspector pages, layers, settings and shortcuts are now the same on macOS, Windows and Linux, each drawn the way its system does it.
- **Calmer plots.** Physics overlays left and right in one lane, roll with pitch, and forward with sideways acceleration. Scales keep still while the plots move, and a span can be up to 120 s.
- **The station in 3D.** The isometric view draws the robot's station where the scene puts it, hidden by furniture and walls like everything else.
- **Sensors that are not perfect.** Lidar ranges vary from ray to ray and from turn to turn, more so farther away. Inertial sensors have noise at rest, a drifting bias, and vibration while motors run. The figures and what they rest on are in each robot's description.
- **One set of shortcuts.** The same keys in all three apps, with ⌘ on macOS and Ctrl elsewhere. New: zoom, the analyzer window on macOS and Linux, and on macOS the session settings and the robot's keys. Step is now → with ⌘ or Ctrl (it was F8 on Windows and Linux), and the robot column on macOS is ⌥⌘I.
- **Getting started.** A [short guide with pictures](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/getting-started.md) from the download to a robot that cleans and goes home.
- **Repeated cleanings.** `sweepersim repeat` runs the same cleaning with several noise seeds and shows the median and range of time, distance, area, position error and bumps. Runs of firmware libraries and of the K10+'s programs take a seed; runs of the S50's images do not.
- **Robot map beside the house.** Linux and Windows compare the robot's map with the scene in three panes and have the map window and the LiDAR scope.
- **What a robot has, and no more.** A part that a robot does not have is not listed. Wall sensor, floor sensors and station receivers of the S50 show their readings in runs of firmware libraries too.
- **SwitchBot K10+:** its inertial sensor is where the board has it.
- **Linux:** `--robot NAME` chooses the robot, and software centres show the pictures, description and licence of the Flatpak.

### Fixed

- Linux: the app could close by itself while the pointer rested on the robot's drawing.
- Linux: the 3D view was torn on NVIDIA cards with the nouveau driver.
- Linux: the last line of a console could be cut in half, and changed numbers left marks behind.
- `sweepersim run --output` no longer keeps up to 256 MB of events it has already written.
- The point cloud is green in all three apps.
- A run no longer falls to less than half its speed over a finely cut floor, such as the House's Bedroom.
- The demo firmware backs the K10+ onto its station; it used to drive at it nose first and give up.

## Changes to know before you upgrade

- Recordings differ from 0.2.0 because of the sensors' noise. Runs are still repeatable: the same seed gives the same run.
- The scan's CSV has the same columns on every system, those of the Mac app.
- The Linux and Windows apps keep a log of each run, the newest ten, in `~/.local/share/sweepersim/recordings` and `%LOCALAPPDATA%\sweepersim\recordings`.
- The Linux app no longer has `--isometric`: the isometric view is the first one shown.
- From 0.1, see [moving older firmware](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/moving-older-firmware.md) and the [notes of 0.2.0](https://github.com/IoT-Liberator/SweeperSim/releases/tag/v0.2.0).

## What runs where

| | macOS | Windows | Linux |
| --- | --- | --- | --- |
| Firmware libraries, any robot | yes | yes | yes |
| S50 microcontroller from your image | yes | yes | yes |
| S50 Linux from your prepared directory or flash image | yes | yes | yes |
| K10+ original programs from your flash image | Apple silicon | no | no |

No firmware is included. The packages hold the desktop app; build the command line and the MCP server from [source](https://github.com/IoT-Liberator/SweeperSim/tree/v0.2.1#quick-start).

## Known limits

The K10+ starts on its station and charges there, but its original programs do not yet get back onto it by themselves and clean only as the button on the robot starts them, without the app's mapping run, and many physical figures are estimates. The list is in [known limits](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/known-limits.md).

## Packages

| System | File |
| --- | --- |
| macOS 26 or later, Apple silicon | `.dmg` |
| Windows 10 build 19041 or later, x64 | `.msi` |
| Linux x86_64, GNOME Platform 51 | `.flatpak` |
| Linux x86_64 with a glibc as new as Fedora 45's | `.AppImage` |

### Check the file first

`SHA256SUMS` lists the checksum of each file. In the folder with your download:

```sh
shasum -a 256 -c SHA256SUMS --ignore-missing      # macOS
sha256sum -c SHA256SUMS --ignore-missing          # Linux
```

On Windows, compare the output of `Get-FileHash .\SweeperSim-0.2.1-win-x64.msi` with the line in `SHA256SUMS`.

### These packages are not signed

No package is signed with a developer certificate, and the macOS app is not notarised. Your system warns you; continue only if the checksum matches.

- **macOS:** open the disk image and drag the app to Applications. The app is signed ad hoc. After the first blocked launch, open **System Settings → Privacy & Security** and choose **Open Anyway**.
- **Windows:** SmartScreen reports an unknown publisher. Choose **More info**, then **Run anyway**. The app installs for the current user.
- **Linux, Flatpak:** `flatpak install --user ./SweeperSim-0.2.1-linux-x86_64.flatpak`, then `flatpak run org.iot_liberator.SweeperSim`.
- **Linux, AppImage:** `chmod +x SweeperSim-0.2.1-linux-x86_64.AppImage`, then run it.

## Licences

SweeperSim is Apache-2.0, with parts under other licences as [NOTICE](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/NOTICE) lists. The separate `sweepersim-unicorn-worker` process and Unicorn are GPL-2.0-only, and each package carries their sources. Not affiliated with any robot or chip maker.
