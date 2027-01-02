# Changelog

What changes from one version to the next, for who uses SweeperSim. A release's notes are made from its entry here.

## 0.2.1 — 2026-12-30

### What is new

- **SwitchBot K10+ without a Mac.** Its programs run from your flash image on Windows and Linux too, on an emulated processor, and the packages carry it. A new choice in the session settings, **CPU engine** (`--cpu` on the command line), takes **Automatic**, **Virtualised** or **Emulated**. Emulated is several times slower than real time, and one image and one seed give one run.
- **S50 and SwitchBot K10+: the gyro is as late as on the real robots** (25 and 40 ms from the turn to the chip). A description gives it as `sim:latency` ([physics](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/physics-models.md#inertial-sensor)).
- **S50 and SwitchBot K10+ turn as far as the real ones.** Their tyres bear a little outward of their middles (`sim:bearing_offset`), so for the same wheel pulses the K10+ now turns about 5.5 % less and the S50 about 1.6 % less.
- **S50 as measured.** Its inertial sensor shakes by axis and by what the robot does, and now turns too, and goes through the chip's low-pass filter; its scanner's range noise, post shadows and the sensor's place follow one real S50. That robot is `robots/s50/units/first.sdf`: its scanner's angle zero, its gyro's scale and clock, and its accelerometer's offsets.
- **SwitchBot K10+ as measured.** Each wheel is on an arm that swings about a pin ahead of it, as on the robot, instead of sliding straight up; pushing hard against something that does not give can now swing a wheel down and lift that side. Its inertial sensor is where the board has it and turned as on the robot, so its programs feel speeding up along the way it drives, not across it; its low-pass filter is modelled from the data sheet, at the bandwidth its programs set. Its scanner follows measurements on a real one: range noise, angle zero, the angles its cap hides, and a beam that rises by one degree. Its bumper switches open nearer to the bumper's rest than they close, so they stay closed longer while it backs off.
- **Sensors that are not perfect.** Lidar ranges vary from ray to ray and from turn to turn, more so farther away. Inertial sensors have noise at rest, a drifting bias, and vibration while motors run. The figures and what they rest on are in each robot's description.
- **Black things** are partly unseen by the SwitchBot K10+'s scanner, as on a real one, most of all close up: a scene says what is black ([`<finish>`](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/scene-format.md#surface-xml)) and the robot's description what its scanner makes of it. The Bathroom's bin, legs, shower posts and water station have their finishes.
- **Glass** lets more of the lidar's beam through, a scene can say how clear a pane is (`extinction`), and the SwitchBot K10+'s scanner loses some of what comes back through it, as a real one does.
- **One robot of a model.** A description can include a model and change some of its values, so that your own robot's calibration is a small file of yours, kept anywhere ([robots](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/robots/README.md#one-robot-of-a-model)). A real K10+ is `robots/k10-plus/units/first.sdf`; the built-in K10+ is now the nominal one, its scanner's beam rising 1.0 degrees. Descriptions have room for a gyro's and an accelerometer's bias, a gyro's scale error and a scanner's angle zero error.
- **Figures of one robot are in its own file only.** The built-in K10+'s scanner angle zero is a rounded 124 degrees and the built-in S50's compass chips have no factory trim; `units/first.sdf` of each gives its robot's.
- **Physics pages and a calibration guide:** where the figures of the [S50](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/robots/s50/physics.md) and the [K10+](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/robots/k10-plus/physics.md) come from, and [how to calibrate a robot](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/calibration.md).
- **The Bathroom** is corrected with scans of the real room: walls, the water station, the shower's glass, sill and slope. It has no rug any more.
- **The Bathroom's toilet** is drawn and built anew: 360 × 530 mm with its rim at 400 mm, its lower edge at 100 mm and the bulge under it in the middle, down to 63 mm.
- **The S50's original programs run faster**, about a third faster while cleaning on an Apple M2 Max: the patched processor emulator no longer checks after every memory access whether to stop. The runs record what they did before.
- **The S50's microcontroller skips waiting.** Its firmware spends most of its time going round a loop that changes nothing; such rounds are counted and no longer executed. The runs are the same, event for event, and a cleaning ran 9 % faster on a four-core Linux laptop of 2014.
- **SwitchBot K10+ simulates faster**, by about a tenth on an M2 Max: the physics computes while the processor runs, and pin changes known ahead no longer stop it. On the S50 and the K10+ the wheels answer a duty 0.25 ms later ([the delay](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/physics-models.md#from-a-duty-written-to-a-wheels-torque)), so runs of the emulated or register-library S50 record differently than before.
- **While a session runs, its busiest threads ask the system for full speed,** without any special right: on Linux a minimum utilisation clamp, so that the processor's clock stays up; on macOS the quality of service that belongs on the performance cores; on Windows no power throttling of the thread. None is ranked above the user interface, each gives it back on pause, stop and exit, and a refusal changes nothing.
- **Linux and Windows: the S50's emulated application processor no longer sleeps between the slices of a run.** Its worker process keeps one core busy while a session runs; after a wait of 5 ms, as on pause, it sleeps. A cleaning ran 14 % faster on a four-core laptop of 2014 with Linux; Windows is not measured. With fewer than four cores, and on macOS, nothing changes.
- **Linux: the app and its processor emulator wake each other through a shared futex,** not a pipe; an S50's cleaning ran about 1 % faster.
- **The installed command line finds the S50's processor emulator by itself;** `--unicorn-library` and `--shim-dir` are for builds of your own.
- **Windows:** the icons that were empty boxes on Windows 10 are drawn, the four pages' tooltips name their keys and the C button is no longer cut off.
- **The same elements on all three systems.** Sensors, plots, map windows, inspector pages, layers, settings and shortcuts are now the same on macOS, Windows and Linux, each drawn the way its system does it.
- **Calmer plots.** Physics overlays left and right in one lane, roll with pitch, and forward with sideways acceleration. Scales keep still while the plots move, and a span can be up to 120 s.
- **The station in 3D.** The isometric view draws the robot's station where the scene puts it, hidden by furniture and walls like everything else.
- **Robot map beside the house.** Linux and Windows compare the robot's map with the scene in three panes and have the map window and the LiDAR scope.
- **What a robot has, and no more.** A part that a robot does not have is not listed. Wall sensor, floor sensors and station receivers of the S50 show their readings in runs of firmware libraries too.
- **One set of shortcuts.** The same keys in all three apps, with ⌘ on macOS and Ctrl elsewhere. New: zoom, the analyzer window on macOS and Linux, and on macOS the session settings and the robot's keys. Step is now → with ⌘ or Ctrl (it was F8 on Windows and Linux), and the robot column on macOS is ⌥⌘I.
- **Getting started.** A [short guide with pictures](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/getting-started.md) from the download to a robot that cleans and goes home.
- **The command line in the packages.** `sweepersim` and its MCP server come with the app: [how to call them](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/user-guide.md#the-command-line-in-the-packages).
- **Repeated cleanings.** `sweepersim repeat` runs the same cleaning with several noise seeds and shows the median and range of time, distance, area, position error and bumps. Runs of firmware libraries and of the K10+'s programs take a seed; runs of the S50's images do not.
- **Chip ID:** the session settings take the S50's 16-byte chip ID, hidden like a password, and say whether there is one; the Linux Flatpak cannot see a `sid16.bin` beside an image. The command line takes `--chip-id-file FILE` on every system.
- **macOS session settings** work as on Windows and Linux: an emulated image that is not there is shown in the settings, and images built into the app are shown as paths. **Save paths** keeps map saving too and checks that the files are there.
- **Files, on Windows and Linux.** Drop a scene or a robot description on the window, open a scene with the app from your file manager, and find your scenes among the recent documents. A remembered robot description that is gone is named in the settings.
- **What to press first.** Until the first run, the Linux and Windows scene says which key starts cleaning.
- **Accessibility, on Windows and Linux.** Reduced motion, high contrast and large text are followed.
- **Linux:** `--robot NAME` chooses the robot, and software centres show the pictures, description and licence of the Flatpak.
- **Consoles** show a firmware's `@map` line by its size, without its cells.
- **Telemetry files** that an app names itself are called `run-NUMBER-NUMBER.tlm`, as its logs are.
- **Files have a version.** Scene files carry `"version": 1`, robot and station descriptions `<sim:version>1</sim:version>`. A file without one is version 1; a newer one is refused. A member nothing reads is named once, so a misspelt one is seen.

### Fixed

- **The MCP server's answers say what to do next.** `session_create` refuses a library in a slot it cannot fill, naming it and the `slots` to write, and `sim_catalog` shows which slots each packaged library fills. A session that has ended names `session_reset` in every answer, and the dock's note names values that exist.
- **Windows:** one name for each control in its tooltip and for screen readers, which no longer hear internal names for the rows of the peripherals.
- **Linux and Windows: the app opens with the robot and sources last used,** not with the built-in S50. An image waits for your click, because a run changes it; until then that robot runs its demo firmware.
- **Physics:** the screen's headings no longer read as the names of the two columns of values.
- **Physics:** the castor's graph shows its direction within ±180°, not every turn it has made.
- **Windows:** on the MCU Focus screen the sentence under the registers wraps instead of being cut off.
- **Pause pressed while a run is starting is no longer lost:** the run is paused once it has started, and a second press takes it back.
- **A paused run no longer says "no signal"** in place of its speed at the top of the window.
- **Session settings: each robot keeps its own processor sources and files.** Choosing another robot no longer carries them over, which could leave it unable to start.
- **The S50's Linux emulation translates in pages of 4 KiB,** the guest's own size, not 1 KiB: code of a page that was replaced could still have run.
- A robot's dark parts show in a dark window on Linux as they do on Windows, and both have the same background behind the 3D pictures.
- Linux: the app could close by itself while the pointer rested on the robot's drawing.
- Linux: labels under the pointer appeared only while a run was paused; drawings have names for screen readers.
- Linux: the 3D view was torn on NVIDIA cards with the nouveau driver.
- Linux: the last line of a console could be cut in half, and changed numbers left marks behind.
- `sweepersim run --output` no longer keeps up to 256 MB of events it has already written.
- The point cloud is green in all three apps.
- A run no longer falls to less than half its speed over a finely cut floor, such as the House's Bedroom.
- The demo firmware backs the K10+ onto its station; it used to drive at it nose first and give up.
- **A simulation that cannot start** is handled alike on the three systems: at the first start the built-in scene opens and the app says why; later the run before stays.
- **Stop works while a run is starting.** A firmware library or a processor emulator that never answers no longer keeps Stop out.
- **Damaged files are refused, not fatal.** A description or a run file that nests without end, or a cut telemetry file, is refused.

### Changes to know before you upgrade

- Recordings differ from 0.2.0: the sensors have noise, gyros are late, tyres bear outward, wheels answer a duty 0.25 ms later and the S50's scanner, inertial sensor and the K10+'s body follow new measurements. Runs of firmware libraries and of the S50's images are still repeatable: the same seed or input gives the same run.
- In your own copy of the K10+ description, `zero=` of the scanner is now `sim:phase_deg`.
- The macOS app now keeps only the newest ten recordings it made by itself, those of 0.2.0 included; older ones are deleted when a run starts. Before upgrading, copy elsewhere or rename what you want to keep.
- On macOS, a chip that halts on the MCU bench leaves the run open and paused, with its registers; Reset starts it again.
- The scan's CSV has the same columns on every system, those of the Mac app.
- The Linux and Windows apps keep a [log of each run](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/telemetry.md#what-the-apps-write), the newest ten.
- The Linux app no longer has `--isometric`: the isometric view is the first one shown.
- From 0.1, see [moving older firmware](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.1/docs/moving-older-firmware.md) and the [notes of 0.2.0](https://github.com/IoT-Liberator/SweeperSim/releases/tag/v0.2.0).

## 0.2.0 — 2026-12-29

### What is new

- SwitchBot K10+, a fourth built-in robot; on a Mac with Apple silicon it also runs the programs of your own flash image.
- A textured bathroom and the whole ground floor of a house.
- Glass that passes, mirrors and returns the lidar's beam, and a point cloud of a whole run.
- The floor that each brush has touched; 3D Model and Physics as screens of their own.
- Recordings of typed events, one `sweepersim` command line, one [firmware interface](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/docs/firmware-interface.md), and robots of your own drawn in all three apps.

### Changes to know before you upgrade

Firmware libraries, recordings, robot descriptions, signal names, application identifiers and command line options of 0.1 changed. See [moving older firmware](https://github.com/IoT-Liberator/SweeperSim/blob/v0.2.0/docs/moving-older-firmware.md) and the [notes of 0.2.0](https://github.com/IoT-Liberator/SweeperSim/releases/tag/v0.2.0).

## 0.1

The first public version.
