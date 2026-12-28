## What is new

- **SwitchBot K10+.** A fourth built-in robot, drawn in all three apps, with firmware libraries on every system and a target in the demo firmware. On a Mac with Apple silicon it also runs the robot's original programs from a flash image of your own, lays the map they build over the house, and starts and recalls them as the phone app does.
- **Two real places.** The scenes are a textured bathroom, with tile joints, a sill and a shower behind glass, and the whole ground floor of a house.
- **Light that behaves.** Glass passes, mirrors and returns the lidar's beam. Rays are drawn at their true height and tilt to where they really end, and **Point cloud** shows every place seen since the start of a run.
- **Brushes on the floor.** One arc for each blade of a side brush and a see-through band for the main brush, for the whole run.
- **3D Model and Physics** are screens of their own beside Simulation and MCU Focus, with the robot's sensors and telemetry at the side.
- **Session startup.** The apps prepare the next run in the background so you can keep using the window while the engine loads.
- **Windows that answer.** A window hands its work to other threads instead of waiting for the engine, a file or a library. A firmware library that does not finish loading is named after 30 s; restart SweeperSim then.
- **Recordings that say what happened.** A run's events are typed records with exact times and full poses. The apps write the same event file as the command line, and what a reader lost is counted.
- **One command line.** `sweepersim` runs headless, replays, lists a robot's names and serves MCP. The S50's microcontroller alone is a session like any other.
- **Your own robot, drawn.** All three apps draw a description of your own from its mesh files, or else from its collision shapes.
- **Your firmware's own map.** A firmware library that prints its map and pose shows them in the robot map, over the house and beside it.
- **One firmware interface.** A library exports one function and looks up sensors and motors by name.
- **Fixed:** a robot is no longer thrown into the air beside a stair edge.

## Changes to know before you upgrade

### Firmware and recordings

Libraries and input recordings made for 0.1 are refused. [Moving older firmware to 0.2.0](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/docs/moving-older-firmware.md) says what to change. In MCP the artifact kind `sil_library` is `firmware_library`, and `node_library` is `register_library`.

### Application identifiers

The apps are `org.iot-liberator.sweepersim` (macOS) and `org.iot_liberator.SweeperSim` (Linux). The Mac app starts with fresh settings. Earlier recordings stay in `~/Library/Application Support/org.iotliberator.sweepersim/recordings/`; move them to the folder of the new name if you want them beside new ones. Remove an older Flatpak or AppImage: it is a separate application.

### Command line

| 0.1 | 0.2.0 |
| --- | --- |
| `--mcu-library F`, `--navigation-library F` | `--processor mcu=library:F`, `--processor ap=library:F` |
| `--mcu-node F`, `--ap-node F` | `--processor mcu=registers:F`, `--processor ap=registers:F` |
| `--strict` | none: each processor always gets only what it has on the real board |
| `sweepersim-bench --live --firmware F` | `sweepersim run --custom-firmware F --scene S --for T` |
| bench `service-rx HEX`, `rx HEX` | `--send mcu.usart1.rx=HEX@T`, `--send mcu.usart2.rx=HEX`; MCP `input_send` |
| bench `--external` | `--no-stand-in` |
| registers, peripherals and events in bench replies | `--registers`, `--trace`; MCP `mcu_inspect` |
| bench `step`, `drive`, `button`, `key`, `lds-bumper`, `bin`, `lidar` | MCP `sim_step` and `input_send`; scenes |
| bench runs of the emulated R16 with `--seconds N` | `sweepersim run` with `--root`, `--firmware`, `--scene`, `--for Ns` |
| bench `--auto-clean`, `--trace-mcu` | `--press-start-at 120s`, `--trace` |
| bench lines on standard input | MCP; `--send ap.uart0.rx=HEX` |
| `sweepersim test` | gone |

`--registers` goes with `--for` only where one chip runs: end a run of two emulated chips with `--wall-limit`. Bytes for `mcu.usart1.rx` need a time, as the firmware has set no baud rate when a run starts.

### Signal names

Saved batch scenarios, fault scripts and telemetry readers need the names of [the firmware interface](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/docs/firmware-names.md):

| Where | 0.1 | 0.2.0 |
| --- | --- | --- |
| Fault targets | `wheel_left`, `wheel_right`, `bumper_left`, `bumper_right` | `wheel.left`, `wheel.right`, `bumper.left`, `bumper.right` |
| | `cliff_0` to `cliff_7` | the floor sensor's name, such as `cliff_front_left` |
| | `wall`, `lidar_cap` | `wall_follow`, `cap` |
| | `dock_ir_left`, `_top`, `_right` | `dock_ir.left`, `.top`, `.right` |
| Button | `lds_bumper` | `cap` |
| Events and `robot_state` | `encoder.left`, `encoder.right` | `wheel.left.pulses`, `wheel.right.pulses` |
| | `cliff.0` and so on | `<sensor name>.drop` |
| | `motor.left`, `motor.right` | `wheel.left.duty`, `wheel.right.duty` |
| `events` assertions on `cliff` | `which`: a number | `which`: the sensor's name |
| `telemetry_query` | `duty_left`, `duty_right` | `wheel.left.duty`, `wheel.right.duty` |
| | `wheel_left`, `wheel_right` | `wheel.left.speed`, `wheel.right.speed` |
| | `pulses_left`, `pulses_right` | `wheel.left.pulses`, `wheel.right.pulses` |
| | `gyro_z`, `accel_x`, `accel_y` | `imu.gyro.z`, `imu.accel.x`, `imu.accel.y` |

The `navigation.request.*` signals are gone. Link events count bytes and bursts.

### Robot descriptions

An S50 description made for 0.1 is refused with a sentence. The IMU, analog switch, charger and supply switch are `sim:circuit` lines instead of `sim:wires`; the two compasses and the power controller are `sim:circuit processor="ap"` lines. See [robots](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/robots/README.md#circuits).

### Behaviour

- An option that a session does not use is refused by name: a seed on an emulated S50, `--sample-interval` with an emulated Linux, `--sync serial` where no two chips take turns, `--magnetic-field-ut` with a register library as the Linux processor.
- A run with `--press-start-at 120s --for Ns` ends at N seconds, with `R16_UNRESOLVED` in the log if the guest's services are not up.
- Recordings differ from 0.1. Event times are exact, so most events come later and some events of the microcontroller up to 17 ms earlier. Runs in scenes with a stair edge can differ too.
- Firmware libraries drive the motors as emulated chips do: each 2.5 ms of physics takes the mean duty of the 2.5 ms before.
- Lidar rays in recordings carry the beam's real angle, up to about half a degree from 0.1 on the S50.
- The S50's microcontroller alone no longer waits for the vendor's boot line or prints the boot probe's lines. Its stand-in asks for the version up to 50 times, and drives only firmware that answers.
- MCP: distance and heading to the dock are against the seated pose of the described contacts; coverage uses the robot's own shell radius; `wheel_slip_s` is a new metric; scenes are judged by the robot's own size.

## What runs where

| | macOS | Windows | Linux |
| --- | --- | --- | --- |
| Firmware libraries, any robot | yes | yes | yes |
| S50 microcontroller from your image | yes | yes | yes |
| S50 Linux from your prepared directory or flash image | yes | yes | yes |
| K10+ original programs from your flash image | Apple silicon | no | no |

No firmware is included. The packages hold the desktop app; build the command line and the MCP server from [source](https://github.com/IoT-Liberator/SweeperSim/tree/v0.2.0#quick-start).

## Known limits

The K10+ starts on its station and charges there, but it does not yet get back onto it by itself, its original programs clean only as the button on the robot starts them, without the app's mapping run, and many physical figures are estimates. The list is in [known limits](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/docs/known-limits.md).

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

On Windows, compare the output of `Get-FileHash .\SweeperSim-0.2.0-win-x64.msi` with the line in `SHA256SUMS`.

### These packages are not signed

No package is signed with a developer certificate, and the macOS app is not notarised. Your system warns you; continue only if the checksum matches.

- **macOS:** open the disk image and drag the app to Applications. The app is signed ad hoc. After the first blocked launch, open **System Settings → Privacy & Security** and choose **Open Anyway**.
- **Windows:** SmartScreen reports an unknown publisher. Choose **More info**, then **Run anyway**. The app installs for the current user.
- **Linux, Flatpak:** `flatpak install --user ./SweeperSim-0.2.0-linux-x86_64.flatpak`, then `flatpak run org.iot_liberator.SweeperSim`.
- **Linux, AppImage:** `chmod +x SweeperSim-0.2.0-linux-x86_64.AppImage`, then run it.

## Licences

SweeperSim is Apache-2.0, with parts under other licences as [NOTICE](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/NOTICE) lists. The separate `sweepersim-unicorn-worker` process and Unicorn are GPL-2.0-only, and each package carries their sources. Not affiliated with any robot or chip maker.
