# SwitchBot K10+: physics

The body, weight, springs and scanner of the K10+ as SweeperSim models them,
from [`robot.sdf`](robot.sdf), and how each figure was obtained. The general
models (contacts, the beam, noise, finishes, glass) are in
[physics models](../../docs/physics-models.md); what the simulated robot does
differently from a real one is in the
[known limits](../../docs/known-limits.md#switchbot-k10).

**How it compares.** With these figures, three simulated cleanings of the
Bathroom scene by the robot's original programs had 120, 151 and 138 bumps
(mean 136). One real K10+ had 140 and 123 in the room the scene is drawn from.
Two cleanings are a small sample: compare the spreads, not the means
([calibrating a robot](../../docs/calibration.md)).

[`robot.sdf`](robot.sdf) is the model, what every K10+ has in common.
[`units/first.sdf`](units/first.sdf) is what manufacture left open on the one
robot that was measured ([section 7](#7-the-model-and-the-one-robot)). All
measurements are of that robot. Each figure is marked:

- **M** measured on a K10+ (ruler or tape about 2 mm, phone scan a few mm,
  kitchen scale, or recordings while it cleaned);
- **F** fitted: chosen so that a model matches measurements;
- **D** from a data sheet or the maker's specification;
- **E** estimated: nobody has measured it;
- **C** computed from other figures on this page.

## 1. Layout

Frame: origin on the floor under the middle of the wheels' axle, x forward, y
to the robot's left, z up. Millimetres. The robot stands on a level floor.

![Side view](../../docs/images/k10-side.svg)

![Top view](../../docs/images/k10-top.svg)

| Part | x, y, z | Size | Basis |
| --- | --- | --- | --- |
| Shell | centre -3.75, 0; 20 to 76 high | radius 120.25 | underside 20 M, the rest E |
| Front bumper | front at x 124; 21 to 74 high | radius 124, over the front half | lower edge 21 M; diameter D |
| Whole robot | | 248 front to back, 92 to the cap's top | D; height M |
| Mass | | 2.466 kg | M (scale) |
| Wheels | 0, ±68.75, 30 | tyre 14 wide, radius 30 | width and place M; radius E |
| Castor, wheel | 72, 0, 9 | 18 across, 16 wide (a barrel; modelled as a cylinder) | M |
| Castor, fork pivot | 82, 0 | wheel trails it by 10 | scan M (a tape gave about 88); trail M |
| Scanner, turning axis | 10, 0 | | M (scan) |
| Scanner, beam at the axis | z 83 | rises 1.0° in the model, 0.96° on the measured robot ([section 5](#5-the-upward-angle)) | 83 M; angle F |
| Scanner, lens | 17.9 to the right of the line through the axis along the beam | | E |
| Scanner, receiver | 12 along the beam, 14 to its left, from the axis (34 from the lens) | | E |
| Cap | 10, 0; top 92 | 69 across; posts on a circle of radius 32.7 | cap M; circle E |
| Floor sensor, front | 113, 0, 20 | looks straight down | x, y M; z derived, open by a few mm |
| Floor sensors, sides | 30, ±102, 21 | look straight down | as above |
| Infrared receivers, front | 121, ±15, 50 | | height M; x, y E |
| Infrared receiver, side | 49, -110, 50 | about 66° right of forward | height M; place and direction E |
| Inertial sensor | 49, 7, 45 | | x, y ±5, z ±15 (photos) |
| Wheel arm, pin | 41 ahead of the axle, 22 above the floor | arm about 42 long | E |
| Main brush, axis | -60, 0, 10 | 125 wide, 36 across | x M; the rest E |
| Side brush, axis | 73, -80, 7 | sweeps radius 62, three blades | x, y M; the rest E |
| Charging contacts | -104, ±67.5, 22 | 22 by 4, 135 apart, 33° from straight back | M (scan) |
| Rear lip | lowest edge 9 up, about 120 behind the axle | 105 wide | height, width M; place scan |

Other places come from a photograph of the inside and are good to about 8 mm.

## 2. Weight

Weighed standing, with a kitchen scale under one point at a time (**M**; the
scale's accuracy is not known):

| Point | Mass read | Force |
| --- | --- | --- |
| Left wheel, at y = +68.75 | 890 g | 8.73 N |
| Right wheel, at y = -68.75 | 926 g | 9.08 N |
| Castor, at x = 72 | 650 g | 6.37 N |
| Total | 2466 g | 24.18 N |

The centre of mass lies where the moments of these three forces balance. The
wheels touch at x = 0, so only the castor has a moment along x; the castor is at
y = 0, so only the wheels have one along y.

```text
x = 650 × 72 / 2466                       = 46800 / 2466 = 19.0 mm ahead of the axle
y = (890 × 68.75 − 926 × 68.75) / 2466    = −2475 / 2466 = −1.0 mm (to the right)
```

The castor's place matters: each mm of it moves x by 0.26 mm. The figures take
the castor trailing, as after driving forward. After backing, its wheel stands
at x = 92 and would carry about 510 g (**C**).

**Height: an estimate, 38 mm.** It was not measured. It is the mean of the
heights the model gives its parts, weighted by their mass:

| Part | kg | z, mm |
| --- | --- | --- |
| Chassis | 2.096 | 38.2 |
| Bumper | 0.120 | 47.5 |
| Two wheels with hubs | 0.220 | 30 |
| Scanner's cap | 0.020 | 92 |
| Castor, fork and wheel | 0.010 | 20 and 9 |

Sum of mass × height 94.25 kg·mm, over 2.466 kg: 38.2 mm. The masses of the
parts and the moments of inertia are estimates too; only the total and the
centre's x and y follow from measurement.

## 3. Springs

Stiffness in newtons for each metre. A force is what the spring alone gives.

| Spring | Travel | At rest | At the switch | Fully in | Stiffness |
| --- | --- | --- | --- | --- | --- |
| Wheel suspension, each | 20 mm (**M**) | hanging: 1.90 N (**E**) | 16.4 mm out from the upper stop: 2.44 N (switch point **E**) | at the upper stop: 4.90 N | 150 (**E**) |
| Bumper | 4 mm (**M**) | 0.35 N (**E**) | 3 mm: 2.94 N (**M**) | 3.80 N (**C**) | 863 (**C** from the two forces) |
| Scanner's cap | 2.5 mm (**E**) | 0 N (**E**) | 1.2 mm: 0.84 N (**E**) | 1.75 N (**C**) | 700 (**E**) |

**The wheels' arms.** Each wheel is on an arm that swings about a pin ahead of
its axle and below it: 41 mm ahead, 22 mm above the floor with the robot
standing (**E**, from a published teardown photo of the sister model, the
K10+ Pro). The motor is on the arm, so its torque turns the arm, not the body:
pushing hard against something that does not give can swing a wheel down and
lift that side. The table gives forces and stiffness at the tyre; the
description states them as the joint's angle and torques (0 to 27.7°,
0.258 N·m/rad, **C**).

**Wheels.** A load of 610 g (5.98 N) on a tyre pushes the wheel fully in
(**M**): 4.90 N of spring and 1.08 N for the weight of hub and wheel (that mass
is **E**). Standing, each wheel carries 8.7 to 9.1 N, so it rests on its upper
stop with about 3 N to spare, and the robot does not ride on its springs on a
level floor. Lifted, a wheel hangs 20 mm lower: 29 and 9 mm out of the lowest
face of the underside (**M**). Damping is 15 N·s/m (**E**).

**Bumper.** The switches click at 3 mm and the bumper goes 1 mm more (**M**).
Lowered nose down onto a scale, the robot reads 420 g at the click: the spring
plus the bumper's own weight, estimated at 120 g, so 300 g for the spring. An
error of 20 g in the bumper's mass changes that by 0.2 N. The switches open
again at 0.5 mm, 0.78 N (**F**, to how long recorded presses last). Damping
13.9 N·s/m (**E**). The left switch covers about 10° right of the front to 90°
left, the right switch the mirror of it (overlap **E**).

**Cap.** It can be pressed from above or from the sides. No signal of it reaches
the processor in the description.

**Brushes.** The main brush's housing floats, by 6 mm (**E**). Its force and
stiffness are not known, and the housing is left out of the body's shape. The
side brush has no spring in the model. A mop plate, when attached, presses with
2.2 N (**E**).

### Where the tyres bear

A tyre's tread is modelled 4 mm outwards of the middle of its width
(`sim:bearing_offset`, **F**), so the robot turns as if its wheels were 145.5 mm
apart, not 137.5. Fitted on the gyro against the wheel pulses: in turns one
real K10+ goes 0.944 of what 137.5 mm gives, on the spot and on arcs alike. The
ratio being the same on both, it is taken for geometry, not slip. Why the tyres
bear there is not measured.

## 4. Scanner optics

| Figure | Value | Basis |
| --- | --- | --- |
| Turns | 5.2 a second (312 rpm, a turn every 192 ms; 99 % within 203 ms), clockwise from above | M |
| Points a turn | 400, 0.9° apart (31 mm at 2 m) | M (logs); C |
| Points a second | 2080 | C |
| Range | 0.1 to 8 m | E |
| Angle of the first sample's zero | 124° clockwise from forward in the model; 123.7°, about ±0.5°, on the measured robot | F |
| Lens from the turning axis | 17.9 mm, to the right of the beam | E |
| Receiver from the turning axis | 12 mm along the beam, 14 mm to its left | E |
| Wavelength | 793 nm | E |
| Beam divergence, in the scan plane | 1.4° (0.8° and 2.0° fit worse): 12 mm wide at 0.5 m, 24 at 1 m, 49 at 2 m, 73 at 3 m | F; widths C |
| Merge step | returns within 10 % of their distance read as one | F |

**Triangulation.** The scanner is a laser and, beside it, a small camera
(receiver), both on the turning head. The laser lights a spot; where its image
falls on the receiver's sensor gives the distance. The image moves as 1/distance,
so far things are told apart worse than near ones.

**Edges.** The beam has a width. At a free-standing edge with a step under
about 10 % of the distance, readings lie between the two surfaces; with a larger
step they read one or the other (**M**). The head turns during a sample, and
that is part of the 1.4°. How tall the beam is was not measured; the model gives
it no height ([the beam](../../docs/physics-models.md#the-beam)).

**Noise.** The model adds two gaussian errors: 0.9 mm for each metre, drawn for
every ray, and 0.25 mm for each metre, drawn once a turn (**F**, robot standing;
[range noise](../../docs/physics-models.md#range-noise)). Measured: one reading
to the next 0.7 mm at 0.8 m and 2 mm at 2.6 m; a whole turn to the next under
1 mm. Triangulation error would grow faster than distance; these data were
fitted with a straight line.

**Blind directions.** Three posts carry the cap, at 60°, 180° and 300° from
forward, counterclockwise (**E**), each 9° wide as seen from the axis (**F**).
Each hides twice: once from the laser and once from the receiver. The laser is
off the axis, so the posts hide the beam at about 93°, 213° and 333°. The
receiver's sectors move with the distance of what is hit: far away about 35°,
155° and 275°, at 0.2 m about 41°, 161° and 281° (**C**). Together the six take
about 60 of the 400 points; the real scanner lost about 57 (**M**).

**Dark things** (**M**; the tables are in `sim:finish`, the rule in
[finishes](../../docs/physics-models.md#finishes)). Black is lost near, not
far. Share of rays with no echo:

| Surface | near | farther |
| --- | --- | --- |
| Glossy black bin | all beyond 25° from head on up to 0.25 m | 14 % at 0.4 m and 10 to 25°; 1 to 2 % head on from 0.5 to 2 m |
| Matt black plastic legs | 20 to 50 % up to 0.75 m | 7 to 14 % beyond 1 m |
| Dark window of a water station | 40 to 80 % at 0.2 m | 5 to 30 % at 0.6 m |

The dark window also reads 21 mm (18 to 24) farther than the white plastic
beside it (**M**). A real scanner unit, room light or material other than these
may differ.

**Glass** (**F**). Panes return, pass and mirror the beam by the
[general rule](../../docs/physics-models.md#glass). The real receiver gets less
back through a pane than that rule gives, so this scanner has a table of what
it loses there (`sim:finish` `glass`), the mean of two cleanings, one lit and
one dark, in a bathroom with two panes, one behind the other. The real scanner
read the wall behind with about two thirds of the rays that met a pane and got
no echo with a fifth; the simulated one about 62 and 30 %. It is one scanner
and one shower ([known limits](../../docs/known-limits.md#scanner)).

### The limit of detection: a finding, not yet the simulator's model

The simulator uses the loss tables above. The recordings also suggest a simpler
law, which it does **not** use. The scanner sends a strength with each point,
a number on a scale of its own that is not calibrated: a matt wall tile gives
about 90 at 0.2 m, 27 at 0.6 m and 11 at 1.2 m. On those units a ray seems to be
lost when its strength falls below about **0.50 / d²** (d in metres), not
sharply but with a softness of 0.25 in the natural logarithm (**F**):

```text
share of rays kept = Φ( ln(q / limit(d)) / 0.25 ),   limit(d) = 0.50 / d²
```

Φ is the normal distribution's cumulative function and q the strength the thing
would give: the tile's at that distance times a ratio for the thing and the
angle (for the bin 0.13, 0.11, 0.07 and 0.05 at 0-10, 10-25, 25-40 and 40-55°).

- It was read on the black pedal bin. Its error on a run not used to fit it is
  6 points of the lost share; on angles or distances not used, 9 to 12.
- The weakest echoes returned from black cabinet legs lie at the same limit.
  Those from a dark infrared-clear window do not follow it: they lie well below.
- A limit that does not change with distance does not fit (error 51 points).
- It was fitted below 1.2 m and 55°. Farther the limit is under one unit of the
  scanner's strength, which comes in whole numbers: do not extrapolate it.
- The cause is not known. Stray light in the scanner, the size of the spot on
  the sensor and its gain are guesses. Neither the lens nor the distance between
  laser and receiver can be told from it.

## 5. The upward angle

On the measured robot the beam leaves the turning head **0.96° upwards, the
same all round** (**F**). The model has 1.0°, the middle of what a like scanner
allows; 0.96° is in `units/first.sdf`.
It sweeps a shallow cone, not a plane. This is not the robot leaning to a side,
nor the scanner's axis tilted: a lean would raise the beam on one side and lower
it on the other.

**How it was found.** The lower edge of a toilet's body, 100 mm above the floor
(tape), was passed under from near and met from farther on. The beam's height at
distance d is 83 mm + d × the angle's tangent. Over 44 266 rays past that edge
in three cleanings, a fit of "met or passed under" against distance gives:

| Model fitted | Angle upwards | Lean, front and left | Misfit (lower is better) |
| --- | --- | --- | --- |
| Same all round | 0.96° | none | 8291 |
| Lean only | none | -0.25°, -0.31° | 24503 |
| Both | 0.96° | -0.05°, -0.05° | 7938 |

The three cleanings give 0.95°, 0.95° and 0.97°. A second thing agrees: a water
station whose top is 99 mm up (its published size) was met up to 0.9 m and
passed over beyond, in every direction: about 1.0°. Looking at one eighth of the
directions at a time, one of the eight (up to 45° to the left of forward) reaches
the toilet's edge later than the rest, at about 1.15 m instead of about 1 m; why
was not examined.

**Uncertainty.** The spread between cleanings, 0.02°, is only how well the fit
repeats. The angle rests on two heights: the beam's 83 mm (ruler, about 2 mm) and
the edge's 100 mm (tape). Each mm of error in the difference between them changes
the angle by 0.06°: 2 mm gives ±0.11°, and 10 mm, at worst, ±0.57°.

**Height of the middle of the beam** on a level floor, at 0.96° (**C**):

| Distance | 0.5 m | 1 m | 2 m | 3 m |
| --- | --- | --- | --- | --- |
| Height, mm | 91 | 100 | 117 | 133 |

The body's pitch and roll add to it. A thing about 100 mm high is seen near and
not far.

**Is it a fault?** We found no figure from this scanner's maker. It is within
what makers of similar small scanners state:

| Scanner | Ranging | Stated angle (min, typical, max) |
| --- | --- | --- |
| YDLIDAR X4, [data sheet](https://media.soselectronic.com/KatList/Ydlidar/X4_211230.pdf) | triangulation | tilt angle 0.25°, 1°, 1.75° |
| YDLIDAR X4PRO, [data sheet](https://akizukidenshi.com/goodsaffix/YDLIDAR%20X4PRO%20Datasheet%20V1.1(240124).pdf) | triangulation | tilt angle 0.25°, 1°, 1.75° |
| LDROBOT LD06, [data sheet](https://enacrobotique.github.io/doc/datasheets/LDROBOT_LD06_Datasheet.pdf) | time of flight | pitching angle 0°, 0.5°, 2° |
| Slamtec RPLIDAR C1, [specification](https://www.slamtec.com/en/C1/Spec) | not stated on that page | pitch angle 0° to 1.5° |

The sheets do not define how the angle is measured. This is one robot: another
may have another angle.

## 6. Inertial sensor

An ICM-42607-P on the underside of the main board, face down and turned a
quarter (**M**), 49 mm ahead of the axle, 7 mm to the left and 45 mm up.

- **Delay.** The turning rate reaches the chip's registers **40 ms** (±10)
  after the body turns (`sim:latency`, **M**: the gyro against the wheel counts
  in four cleanings, against the same measure in the simulation). The cause is
  not known. It is one robot, and is assumed to be the model's. No delay is
  declared for the accelerometer: none could be told.
- **Filter.** The chip's low-pass is modelled as first order (**D** for the
  bandwidth, **E** for the order) at what the programs set, 121 Hz. It accounts
  for about 1.3 ms of the 40; the rest is a plain delay.
- **Noise and bias** are typical of the part class (**E**): 0.5°/s and 10 mg of
  bias drawn for each axis and run, and a slow drift.
- **Vibration**: 0.3 m/s² on the accelerometer while a wheel, a brush or the fan
  runs (**F**), 2 mg otherwise (**E**). The gyro does not shake.

## 7. The model and the one robot

What every K10+ shares is in `robot.sdf`: sizes, masses, springs, the arm, the
filter, the delay, the scanner's optics and what it loses on black things and
glass. What differs from robot to robot is in `units/first.sdf`, for the one
that was measured:

| Figure | Model | That robot |
| --- | --- | --- |
| Beam's rise | 1.0° | 0.96° |
| Scanner's angle zero | 124° | 123.7° (-0.3°, ±0.5) |
| Gyro bias about z | drawn for each run | 0.0192 rad/s (1.1°/s), ±0.0035 |
| Accelerometer bias to the left | drawn for each run | -0.0735 m/s² (7.5 mg to the right), ±0.006 |

The gyro's scale (1.00, to 0.003) and the way per pulse of one wheel against
the other (within 0.2 %) were measured and found as the model has them. To run
with that robot's figures, open `units/first.sdf` or give it to `--robot`.

## 8. What is not known

- The scanner module's maker and model; the description assumes a Camsense X2.
- The places of its lens and receiver, its focal length and sensor; the
  wavelength; the beam's height and profile.
- Why black is lost near; why the limit of detection goes as 1/d².
- The upward angle, the gyro's delay and the black and glass tables of any
  second robot.
- Where the gyro's delay arises.
- Where the wheel arm's pin really is, and why the tyres bear where they do.
- The height of the centre of mass, the moments of inertia, the masses of parts.
- The wheels' force when hanging and so their stiffness; where the drop switch
  operates.
- The force holding the bumper at rest.
- The cap's spring; the brushes' springs and forces.
- The range the scanner reaches.

## Method

1. **Parts.** Photograph the board and look its chips up in their data sheets. The maker's specification gives mass, size, battery and suction.
2. **Console.** The robot has no secure boot, and its U-Boot can be interrupted from the serial console with Ctrl+B or Ctrl+D.
3. **Flash image.** `rkdeveloptool` over micro-USB, with the robot's own loader, does not read the NAND areas that hold the root and user file systems. With another loader sent straight into RAM, the whole NAND can be read through the SPL. Nothing is written to the robot.
4. **Original software in the simulator.** It runs from that image, so it can be watched against a body whose every movement is known.
5. **The robot's logs.** The image holds them: pack voltage and sensor readings as numbers.
6. **The running robot.** What its programs tell each other while it cleans gives wheel currents, speed and scanner noise. Listening takes a shell on the robot: an SSH server such as dropbear and a user of your own with your own key, added to its root file system. **This changes the robot, at your own risk: a mistake can leave it unable to start.** Then listen only, and send what you hear to the computer instead of storing it on the robot. Leave the analog converter's files under `/sys/bus/iio` alone: in the simulator, reading them beside the robot's own programs stopped its kernel.

Steps 1 to 5 leave the robot as it was. Read the image before step 6.

## Figures

*Ruler*: measured by hand on a K10+, with a ruler or a tape, to about 2 mm. *Scan*: read from a 3D scan of a K10+ taken with a phone; good to a few mm. *Kitchen scale*: a K10+ standing with a scale under each wheel and the castor, or with a wheel pressed onto one. *Room* (step 6): measured on a K10+ while it cleaned a room, in vacuum mode without the mop pad, over 16 minutes. *Logs* (step 5): numbers from the robot's own logs. *Simulator*: the original software against the simulated body, comparing its figures with what the body did. A *log unit* is what the robot's software gives wheel currents in.

The last column names what the figure sets in `robot.sdf`; "a check" sets nothing and is compared with the simulated robot.

| Figure | Value (range) | Source | What it sets |
| --- | --- | --- | --- |
| Wheel current driving straight | 13 to 15 log units (median of each wheel; 99 %: 19 to 21) | room | `current_ma` |
| Wheel current turning in place | 12 to 13 log units (99 %: 29) | room | a check |
| Wheel current crossing a low sill | peaks of 18 to 41 log units | room | a check |
| Wheel current, highest | 48 log units in the room, 73 in the logs | room, logs | `resistance_ohm`: the simulated wheel held against a wall draws 57 to 69. The logs hold only averages of 36 and more, so they say nothing about driving |
| Speed crossing a low sill | 0.22 to 0.27 m/s | room | a check |
| Scanner noise at rest | from one reading to the next 0.7 mm at 0.8 m and 2 mm at 2.6 m; a whole turn from the next under 1 mm | room | `sim:range_noise` |
| Log units for each volt at the converter | 131 (118 to 157) | simulator | turns 13 to 15 units into about 0.1 V |
| Current at which the software reports slip | 72 log units | simulator | a check |
| Wheel duty against speed, steady driving | 0.03 to 0.09, and 1.77 to 2.05 more for each m/s (both wheels, three cleanings); 0.54 to 0.57 at 0.26 m/s | room | the two rows below |
| Back EMF at the axle | 0.91 V for each rad/s, at a pack of about 16 V | room | `back_emf_v_per_rad_s`, `torque_nm_per_a` |
| Wheel friction at the axle | 0.06 Nm; what the wheel loses in rolling is in it | room, with the resistance below | `friction` |
| Motor resistance at the axle | 14.56 ohm, 0.9 Nm at 14.4 V | reckoned: with the back EMF and the duty above, a wheel held against a wall then draws some 60 to 70 log units | `resistance_ohm`, `effort` |
| Full scale of the wheel current | 1186 mA | estimate: the free wheel's 66 mA is the measured current driving straight | `current_ma` |
| Way for each encoder pulse | 0.319 mm (0.315 to 0.321), the scanner's distances against the wheels in three cleanings | room | `ticks_per_wheel_revolution` |
| Distance between the wheels | 137.5 mm between the middles of the tyres: 123.5 mm between their inner edges, and 14 mm wide each. The robot's own configuration says 138 mm | ruler | `track_width`, the wheels' poses, the tyres' `length` |
| Wheel travel | standing on the floor the wheels are pushed fully in; lifted, they hang 20 mm lower (29 and 9 mm out of the lowest face of the underside) | ruler | the limits of `suspension_left` and `_right` |
| Height of the underside | standing: front bumper's lower edge 21 mm, beside the wheels 20 mm. At the rear it starts to come down 87 mm behind the axle to the dust bin's lip, 105 mm wide, lowest edge 9 mm up. The main brush's housing hangs lower and floats | ruler | the collisions `shell`, `body` and `rear_lip` |
| Steps of the underside | about 10 mm up at the label plate between the wheels, about 13 mm around the castor's seat; the rear slope ends about 120 mm behind the axle | scan | the collisions `label_plate`, `caster_seat` and `rear_lip` |
| Outline of the dust bin's lip | follows the round rear of the shell and stays inside it | photographs from behind, the drawing | the three pieces of the lip, `rear_lip`, `rear_lip_middle` and `rear_lip_end`, each shorter than the next narrower one |
| Bumper travel | 4 mm | ruler | the limit of `front_bumper_slide` |
| Bumper switch | clicks at 3 mm; the bumper goes on 1 mm more. The K10+ lowered nose down onto a kitchen scale reads 420 g at the click: the spring and the bumper's own weight, so with the estimated 120 g of bumper the spring gives 300 g, 2.94 N | ruler, kitchen scale | `trigger_displacement`; with the force at rest, the bumper's `spring_stiffness` |
| Bumper switch opening again | 0.5 mm | estimate: fitted to how long the presses of one real robot last (median 158 ms, frontal 188, side 152) | `release_displacement` |
| Force holding the bumper out at rest | 0.35 N | estimate | `spring_reference` |
| Left and right bumper switch near the middle | a push from the front clicks left, right or both | observation; the overlap of 10 degrees each way is an estimate | the switches' angle ranges |
| Friction of the bumper's rubber lip | 0.6 | estimate: not measured, it changes with dust, damp and material | `mu` of the collision `shell`; against a wall the lower of the two counts, the wall's 0.5 |
| Turning on the floor | in turns 0.944 of what the wheels' ways and the 137.5 mm between the tyres' middles give, on the spot and on arcs: as with wheels 145.5 mm apart (gyro against wheel pulses, three cleanings) | room | `bearing_offset` of each tyre |
| Wheel arm's pin | 41 mm ahead of the axle, 22 mm above the floor standing; the arm is about 42 mm long | estimate: a published teardown photo of the sister model, the K10+ Pro | the poses of `suspension_left` and `_right` |
| Scanner speed | 312 rpm (a turn every 192 ms, 99 %: 203 ms), 5060 readings | room | `update_rate` |
| Scanner points a turn | 400 | logs | `samples` |
| Scanner angle zero | 123.7 degrees clockwise from forward, within about half a degree, on one robot: the walls of a measured room in the software's scans, and the angles the cap's posts hide from the laser. The model has a rounded 124, as no design figure is known | room, simulator | `sim:phase_deg` of the scanner; `sim:zero_error_deg` in `units/first.sdf` |
| Scanner beam in the scan plane | at free-standing edges with a step under about 10 % of the distance, readings lie between the two surfaces, over 0.2 samples at 0.5 m, 0.6 to 0.7 at 1.2 m and 1.2 to 1.4 at 2.5 m; with larger steps almost none do. A divergence of 1.4 degrees (0.8 and 2.0 fit worse) with a merge step of 0.1 gives 0.2 to 0.3, 0.6 to 0.9 and 1.4 there. The head's turning during a sample is in the figure and could not be told apart; the height of the beam was not measured | room, three cleanings in a bathroom | `divergence_deg` and `merge_step` of `sim:beam` |
| Scanner on black things: share of rays with no echo | three cleanings of one real K10+ in one bathroom, against the same poses in the simulator. A glossy black bin: all beyond 25 degrees from head on up to 0.25 m, 14 % at 0.4 m and 10 to 25 degrees, 1 to 2 % head on from 0.5 to 2 m. Matt black plastic legs and posts: 20 to 50 % up to 0.75 m, 7 to 14 % beyond 1 m (measured on the legs; three posts lost 15 to 41 %). A dark window of a water station: 40 to 80 % at 0.2 m, 5 to 30 % at 0.6 m. A cell seen too seldom repeats its neighbour | room | `sim:finish` |
| Scanner through glass: share lost of what reads the wall behind a pane in the model | two cleanings of one real K10+ (lit and dark) in a bathroom with two panes, one behind the other, against the same poses in the simulator. Mostly 7 to 19 % from 14 to 43 degrees on the pane (57 % at 14 degrees with the wall at 0.6 m, 47 % at 43 degrees beyond 3 m), 60 to 87 % at 65 degrees | room | `sim:finish` `glass` |
| Scanner on a dark window: range | 21 mm (18 to 24) farther than the white plastic beside it, stepping at the window's edges | room | `range_offset_mm` of `black_window` |
| Scanner wavelength | 793 nm | estimate | `wavelength_nm` of `sim:beam` |
| Wall sensor reading | 15, constant, 7006 readings | logs | the sensor is left out |
| Vertical acceleration while running | 10.0 m/s² (9.1 to 11.0), 7030 readings | logs | `active_rms` of `sim:vibration` |
| Gyro bias | about 0.9 on two axes, unit not known, 81 readings | logs | nothing: `bias_stddev` of the gyro, 0.5°/s, is an estimate |
| Pack voltage | 15.6 V (13.7 to 16.1; highest 19.8), 3059 readings | logs | checks the described pack |
| Divider in front of the pack's voltage | 11 | estimate | `pack_divider` |
| Weight on the wheels and castor, standing | left 890 g, right 926 g, castor 650 g: 2.466 kg, so with the castor's wheel 72 mm ahead of the axle the centre of mass is 19 mm ahead of it and 1 mm to the right | kitchen scale | the links' `mass` and the chassis' inertial `pose` |
| Load that pushes a wheel fully in | 610 g | kitchen scale | the suspensions' `spring_stiffness` and `spring_reference`; checked in the physics tests |
| Point where the wheel drop switch operates | 16.4 mm out from the upper stop | estimate | `wheel_drop_switch_trigger` |
| Castor | wheel 18 mm across at its middle and 16 wide. The real roller is a barrel, thinner at its ends; physics keeps a cylinder | ruler | the collision `roller` |
| Castor's fork pivot | 82 mm ahead of the axle, on the middle. A tape had given about 88 | scan | the pose of `caster_fork` |
| How far the castor's wheel trails its pivot | 10 mm, so it stands 72 mm ahead of the axle while driving forwards | ruler | the pose of `caster_wheel` |
| Brushes | main brush's axis 60 mm behind the axle; side brush's axis 73 mm ahead and 80 mm to the right | ruler | `main_brush`, `side_brush` |
| Scanner | beam 83 mm up; cap 69 mm across, its top 92 mm up | ruler | the pose of `lds`, the collisions `turret` and `cap` |
| Scanner's beam upwards | 0.96 degrees, the same all round: at 1 m it passes 100 mm up, meeting from 0.9 m on an edge it passes under from nearer. It rests on the 83 mm above | room | `sim:beam_elevation_deg` |
| Scanner's axis | 10 mm ahead of the shell's centre, on the middle. The shell is taken to be centred on the axle; no figure from the robot's own configuration is known for it | scan | the x of `lds`, `turret` and `lds_cap` |
| Circle on which the cap's posts stand | 32.7 mm radius, 1.8 mm inside the cap | estimate | `cap_radius` |
| Width of each of the cap's three posts, seen from the axis | 9 degrees: in three cleanings the scanner lost about 57 of its 400 points a turn to six sectors, one for the laser and one for the receiver at each post | room | `sim:blind_sector_deg` |
| Floor sensors | three windows: middle 113 mm ahead of the axle and about 20 mm up; sides 30 mm ahead, 102 mm to each side and about 21 mm up, so at 9:30, 12 and 2:30 o'clock seen from above, looking straight down | ruler (tape, 2 mm); the heights derived from the tape's offsets and the scan's underside, open by a few mm; its running software claims emitter pads for right, middle and left only | `cliff_left`, `cliff_front`, `cliff_right` |
| Level of an emitter's pad that lights it | low | simulator: the software sees floor only where the reading with the pad low is the higher one; not checked on a robot | `active` |
| Floor sensor over floor and over nothing | 1.4 V and 0.2 V | estimate | `floor`, `dark` |
| Places of the parts | 8 mm either way | photograph | poses |
| Inertial sensor (ICM-42607-P, under the main board) | 49 mm ahead of the axle and 7 mm to the left (about 5 mm either way), 45 mm up (about 15 mm) | photos of both sides of the board, the buttons on the cover as the reference along the body; checked in x and y against the robot's accelerometer and gyro while it cleaned a room (47 to 53 mm, 5 to 9 mm) | the pose of `imu` |
| Inertial sensor's axes | face down and turned a quarter: the chip's +y points ahead | the robot's own messages while it cleaned (step 6): speeding up forward shows on their -y, the pull of a turn on x, a turn to the left as positive z; with the chip's +x ahead the simulated robot showed forward on +x | the pose of `imu` |
| Inertial sensor's delay | the gyro's rate reaches the chip 40 ms (about 10 either way) after the turn; the cause is not known | the gyro behind the wheel counts in four cleanings (step 6), against the same measure in the simulator | `latency` of `angular_velocity` |
| Diameter, height, battery, 30 W, 2500 Pa, one side brush | | maker's specification | |

