# Known limits

Where the simulator differs from real robots, or stops short. Each line is a place to start contributing; [CONTRIBUTING](../CONTRIBUTING.md) says how.

## Physics

- On floors made of a mesh a robot gains small amounts of energy, and may lift by up to about 11 mm.
- The S50 and the S6 Pure lift on the soft rug.
- Rugs are rigid and fixed to the floor: a robot cannot drag, fold or bunch one up, or pull it into its brush or mop roller, as real robots do with a light bath rug. The living room's has a ramp of 14 mm (an estimate) for the edge that yields on a real one; a square edge of its height holds a K10+'s castor.
- The bathroom's sill is 7 mm high for now; the real one is to be measured again.
- The drive motors have no driver current limit.
- Tyres bear a little outward of their middles on the S50 and the K10+, by figures fitted to how far one real robot of each turns. Why they do is not measured.
- Soft bodies have one contact per collider and load path, and no constant volume, fabric tension or beads. Stiff input or a teleport into a body has no stability guarantee.
- The fan and brushes have no pressure or filter sensor, debris or tangling.

## Scanner

- Range noise is two gaussian parts, measured on one K10+ (0.9 mm for each metre from ray to ray, 0.25 mm for each metre from turn to turn) and on one S50 standing (2.7 mm for each metre, and 0.5 mm from turn to turn). The S6 Pure has older figures taken from the K10+ and the Mijia G1 none. It does not depend on the surface, the incidence or the light.
- Both real robots' gyros lag their wheels by more than their chips and programs explain, on the one robot of each that was measured. The descriptions give that lag (`sim:latency`: 25 ms S50, 40 ms K10+); its cause is not known, and the accelerometer is not delayed: the S50's shows no such lag, and the K10+'s could not be told.
- The inertial sensors' bias and drift are estimates. So is the K10+'s vibration but for its size; the S50's was measured on one robot in one room.
- Vibration is white noise. The real S50's is not: much of its power is above 18 Hz, and its gyro's z has a part below 3 Hz from the robot's own rocking.
- The inertial chips' low-pass filters are taken to be of the first order. The S50's data sheet gives no order.
- Firmware libraries read the motion without a chip's filter. The declared delay and the noise apply to them.
- Only the K10+'s beam has a width, and only in the scan plane: how tall it is was not measured. The other scanners' beams are lines.
- The receiver is not shadowed: a real triangulating scanner gets no echo beside a near thing whose far side its receiver cannot see.
- Glass in a scene ([`<glass>`](scene-format.md#surface-xml)) is modelled from scans of one K10+ and one shower of two panes; every other scanner gets the same model with its own range. A pane is flat and the same all over: no frame, rail or drops of water of its own. Through it the real scanner reads the wall behind with about two thirds of the rays that meet a pane and gets no echo with a fifth; the simulated K10+, by a table of what it loses there, about 62 and 30 %. Its rays that the real one reads as something else (5 %) are lost instead, and no wall farther than a distance that the glass sets is read at all. Within a few degrees of head on the real scanner reads the wall behind more often than the simulated one: with 14 to 22 % of the rays at 0 to 2 degrees, where the simulated one reads only the pane, and 58 against about 35 % at 4 to 7 degrees. The table comes from one room, so another pane or another distance of the wall may behave otherwise, and it was measured through two panes: a single pane loses as much. No other scanner loses anything more at glass. The real mirror images are patches, the simulated ones thin.
- Elsewhere in a scene, glass that is part of the walls is a wall to every scanner.
- Black things lose rays only for the K10+, only where a scene names their [finish](scene-format.md#surface-xml), and by tables from one bin, one station and the legs and posts of one bathroom: the glossy finish is one pedal bin. The posts use the legs' figures. Each ray is lost by chance on its own, and the scanner's reported strength is not modelled. Only the Bathroom names finishes.
- In a scene that is only a grid of cells, without a mesh, the beam of a tilted robot never meets the floor.

## Roborock S50

Figures and their sources: [S50 physics](../robots/s50/physics.md).

- The station's pad and spring places, pilot voltage, infrared beam sectors and timing are estimates, and the layout of the receivers is a hypothesis.
- The station's infrared has no carrier, reflections or gain control.
- The wall sensor reads nothing beyond 55 mm from the robot's edge: the weak readings a real one gives farther off are left out.
- The wheels' suspension slides straight up; the real wheel swings on an arm.
- The emulated Allwinner R16 has one core; the real one has four.
- While it cleans, its original programs run slower than the robot: at about 0.74 of real time on an Apple M2 Max and 0.40 on a four-core laptop of 2014 with Linux (0.35 on the same laptop with Windows 10), measured over the first minutes of a cleaning; over a whole one of 72 minutes the laptop with Windows kept 0.31. Starting up, the M2 Max runs them at 1.5 times real time. The worker that runs them takes about 1.2 GB of memory.
- With the microcontroller alone and the stand-in for Linux, the original firmware may go on pushing after a bump and ignore commands to stop or back off. The cause is not known.

## SwitchBot K10+

Figures and their sources: [K10+ physics](../robots/k10-plus/physics.md).

- It loiters at walls and corners, and may stop there with a fault. In its one long run in the default house, then of six rooms, its original programs cleaned 36 % of the floor in straight lines, then it wedged itself in the narrow gap between the desk and the wall and they gave up.
- It drives over an 8 mm rubber sill from about 0.18 m/s (65 % of its motors' duty) head on, but a 9 mm one, which the robot itself crosses, usually stops it: its castor, 18 mm across (measured), meets such a sill level with its axle. With a sill bevelled over 4 mm it stops at every speed; with one bevelled over 10 mm it gets over head on from 70 % duty, not at every angle. It crosses no sill of 13 mm or more; the maker says it climbs 20 mm.
- The main brush's floating housing, which hangs lowest under the body, is left out of its shape: it neither rests on anything nor catches.
- The bumper's rubber lip grips a wall no more than plastic would: two surfaces in contact take the lower friction, the wall's.
- Its software may read a full pack as low, and then refuse to start.
- The original software does not get back onto the station. It drives to it, comes in facing it, centred, finds the station's round bay with its scanner and turns round, but it takes one of the two straight ends of the bay's wall for the station's face, so it turns some 40 degrees short, backs in askew and gives up. A real station has two targets on the wall of its bay, shown in the maker's manual and drawn as dark panels beside the middle. In trial runs panels that returned none of the scanner's light made it turn right once and mostly not turn at all; panels that returned more light, or stood 3 mm out, changed nothing; a bay without straight ends left it nothing to turn by. What the panels of a real station are to the scanner is not measured, so they are not modelled.
- After the home key the robot pauses, and sent on it tries to localise itself again without end.
- The station's infrared is modelled with estimated places and apertures, and without reflections.
- The station's shape and contact places, the charge current and the reading of the station's voltage are estimates.
- Its radio chip (RTL8762C) is not emulated. In a run of its flash image two commands of the phone app, start cleaning and return to the station, are given to its programs in the chip's place; everything else the app does goes through the maker's servers, which are not there. So the app's mapping run, which explores the rooms first, cannot be started.
- With a light rug in the bathroom, which the scene no longer has, its original programs once stood for some seconds at its edge, the underside resting on the rug and the wheels slipping. Real robots do get caught on such a rug, so this may be right; the physics alone does not show it, and the cause is not known.
- A mop cloth or water tank put on during a run changes only its switch: no mass, friction or brush change.
- Its processor is given one core; the RK3308 has four. With four, as virtualised, the kernel's infrared timer runs late and its receivers decode nothing.
- Its real-time clock starts each run at the date of the robot description: what a program writes to it is forgotten at the end of the run. Its timer and clock output do nothing.
- Virtualised, its original programs need a Mac with Apple silicon. Emulated ([how](../crates/hypervisor-worker/README.md#emulating-instead)) they run on any computer, several times slower than real time: while cleaning, at 0.3× on an Apple M2 Max and 0.17× on a four-core laptop of 2014 with Linux, one run each; while mapping, at 0.15× on the same laptop with Windows 10. A whole cleaning of the Bathroom, emulated, covered the same floor as virtualised ones and ended as they do, but took some 20 % more simulated time. The KVM backend for ARM64 Linux has never been run ([what works](../crates/hypervisor-worker/README.md#what-works)).
- Emulated, its programs do not behave exactly as virtualised: they start cleaning a little later and drive somewhat less far in the same time.
- The robot map of its original programs is read from the processor's memory while they run. Its pose is read the same way, and the map is laid over the house by fitting the believed places to the true ones: not before the robot has driven, and anew after it places itself elsewhere. It has no rooms. It relies on how the programs keep their map and pose; another version of them may show none.
- The console of its original programs takes no typing and their transfers are not traced.
- Virtualised, two runs of the same input differ: its processor runs on the computer's own cores, in real time. Emulated, they are alike on one build.

## Other robots

- The S6 Pure and the Xiaomi Mijia G1 run firmware libraries only: neither chip nor station is simulated.

## Demo firmware (`examples/sweep`)

- It cleans slowly and incompletely; room splitting and wall following are weak. It drives at most 0.22 m/s on every robot.
- Map and dock position are forgotten at a restart. Spot, the dust bin and the wall sensor are not used.
- A clamped wheel and a lost encoder look the same to it. Only a completely blind lidar is detected.
- It takes the direction of a wheel from the motor command.
- Resuming after a charge is tested on the desk only. The K10+ target has no client of its own.
- On the K10+ it does not read the battery's voltage: in the default house, then of six rooms, the pack runs empty after about 68 minutes, and it says `motor_fault` where it stands.
- Backing onto a station it is steered by the two inner beams alone, at distances found for the K10+'s station in the simulator; it needs some 0.8 m of free floor in front of the station. Without the beams it does not look for a station it would have to back onto.
- On the K10+ a wheel can spin while the robot is caught. The encoders cannot tell, and the place it believes it is in goes wrong until it matches its scanner's picture again.

## Linux examples

- `linux-s50`: `poweroff` is untested. The one run that reached stopping ended with PID 1 taking an illegal instruction and a kernel panic; the cause is not known.
- `linux-k10plus`: the generic virtual ARM64 guest has booted Debian 13's 6.12 kernel. The `build-kernel.sh` script and its `kernel.config` have not been tested together.

## Apps

- On Windows and Fedora, single items inside a drawing are not focus targets. High contrast leaves the colours of the 3D scene as they are, and text inside drawings keeps its size.
- Screen readers, text scaling and high contrast have no automated test.
