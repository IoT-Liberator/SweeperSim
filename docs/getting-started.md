# Getting started

From the download to a robot that cleans and goes home, in about ten minutes. You need no robot and no firmware: the app brings a house, four robots and demo firmware. The pictures are of the Linux app; the macOS and Windows apps have the same parts in the same places. The [user guide](user-guide.md) has every detail.

## 1. Install

Follow [Install](user-guide.md#install): which package to take, how to check it, and how to open it, since the packages are not signed and your system warns you once.

## 2. Watch a robot clean

1. Open SweeperSim. On macOS press **Space** to run; on Windows and Linux a session is already running.
2. In the robot column at the right, press **A · Start / Clean**.
3. The robot leaves its station, turns to look around, and starts to clean. The small **Robot map** shows what it has found out by itself.

![The house with the robot at work, its map at the bottom left and its sensors at the right](images/guide/simulation.webp)

Drag to move the house, scroll or pinch to zoom, and use the two arrows above it to turn it. **Top** looks straight down.

| Part of the window | What it tells |
| --- | --- |
| The house | Where the robot really is |
| Robot map | Where the robot believes it is |
| Robot column, at the right | What each sensor reads at this moment; rest the pointer on a label for more |
| Consoles, below | What the firmware prints |

**Layers** adds what you cannot see in a real house: the lidar's rays, every point they have met, the path, the floor each brush has touched, and where the robot touches something.

![The same house with the point cloud and the marks of the brushes](images/guide/layers.webp)

## 3. Send it home

Press **B · Dock / Home**. The robot drives back, sits down on its station and charges.

![The robot back on its station under a small table, seen from above, with the path it drove](images/guide/station.webp)

## 4. Look inside

Four screens show the same run. Change them at the top, or with **⌘1** to **⌘4** (**Ctrl+1** to **Ctrl+4** on Windows and Linux).

- **MCU Focus** shows the small processor that drives the motors and reads the sensors, with what goes over its wires. Only a robot with such a second processor has this screen: the S50 does, the K10+ does not. The demo firmware does not use the serial and SPI buses, so they read "Not simulated".

  ![The S50's microcontroller with its motors, sensors and buses](images/guide/mcu-focus.webp)

- **3D Model** shows the robot from every side, its brushes and scanner turning as in the run.

  ![The robot from above](images/guide/model.webp)

- **Physics** draws the last seconds: tilt, acceleration, wheels, slip, bumps. Drag the slider to go back in time.

  ![Curves of tilt, acceleration and wheels](images/guide/physics.webp)

Pause at any time with **Space** and go on one step at a time with **⌘→** or **Ctrl+Right**.

## 5. Change the robot or the house

Open **Session settings** (**⇧⌘,** or **Ctrl+,**), choose another scene or robot, and press **Start session**. Try the **SwitchBot K10+** in the **Bathroom**: a narrow robot, a sill and a glass wall that fools its lidar. Its own programs run from a flash image of your own K10+, which SweeperSim does not contain: on a Mac with Apple silicon at nearly real time, elsewhere several times slower (**CPU engine**, [session settings](user-guide.md#session-settings)).

![Session settings with the scene, the robot and its processors](images/guide/settings.webp)

## 6. Run your own firmware

In the same place, under **Processors**, take your own library in place of the demo, or a flash image of your own robot where the robot's processor can be emulated. Two ways to begin:

- Copy the smallest example, [`examples/minimal-universal`](../examples/minimal-universal/), and build it for your computer. The [firmware interface](firmware-interface.md) is what it has to implement.
- Read [which images each robot takes](user-guide.md#use-your-own-firmware-and-images). SweeperSim contains none.

## Keys worth knowing

| | macOS | Windows and Linux |
| --- | --- | --- |
| Run, pause | Space | Space |
| One step | ⌘→ | Ctrl+Right |
| Stop, start over | ⌘. and ⌘R | Ctrl+. and Ctrl+R |
| The four screens | ⌘1 to ⌘4 | Ctrl+1 to Ctrl+4 |
| Zoom in, out, fit | ⌘+, ⌘−, ⌘0 | Ctrl+plus, Ctrl+minus, Ctrl+0 |
| The robot's keys A, B, C | ⌥⌘A, ⌥⌘B, ⌥⌘C | Alt+A, Alt+B, Alt+C |

[All shortcuts](interface-guidelines.md#keyboard-shortcuts).

## When something is odd

- **The robot does nothing after A.** Give it a few seconds: it first waits for its lidar to turn. If the run is paused, press **Space**.
- **The simulation is slower than real time.** The figure at the top right says how fast it runs. An emulated Linux takes much more of the computer than the demo firmware.
- **The robot gets stuck.** Real ones do too. Press **⌘R** or **Ctrl+R** to start over. The [known limits](known-limits.md) list what differs from real robots.
- **Anything else:** [ask a question](https://github.com/IoT-Liberator/SweeperSim/discussions) or [report a fault](https://github.com/IoT-Liberator/SweeperSim/issues).
