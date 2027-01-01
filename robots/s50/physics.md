# Roborock S50: physics

The body, drive, scanner and inertial sensor of the S50 as SweeperSim models
them, from [`robot.sdf`](robot.sdf), and what each figure rests on. The general
models (contacts, the beam, noise, glass) are in
[physics models](../../docs/physics-models.md); what the simulated robot does
differently from a real one is in the
[known limits](../../docs/known-limits.md#roborock-s50).

**How it compares.** With the figures of one real S50
([`units/first.sdf`](units/first.sdf)), a simulated cleaning of a whole house
ran 74 minutes and 605 m and the robot docked by itself. Its map was within
about 3 degrees and 12 cm of the house. That is one run, not a spread.

`robot.sdf` is the model, what every S50 has in common.
`units/first.sdf` is what manufacture left open on one robot
([section 6](#6-the-model-and-the-one-robot)). All measurements are of that
robot. Each figure is marked:

- **M** measured on a real S50;
- **F** fitted: chosen so that a model matches measurements;
- **D** from a data sheet, the manual or the maker;
- **A** from analysis of how the robot's software and configuration use the
  hardware, not measured on it;
- **P** read off photographs, ±6 to 10 mm;
- **E** estimated: nobody has measured it.

The frame's origin is the middle of the shell at floor level, x forward, y to
the robot's left, z up.

## 1. Body

| Part | Figure | Basis |
| --- | --- | --- |
| Diameter, bumper included | 353 mm | D |
| Height, scanner's turret included | 96.5 mm | D |
| Ground clearance | 15 mm | unverified |
| Mass | 3.5 kg | D, M (weighed) |
| Centre of mass | 20 mm ahead of the middle, 45 mm up | E |
| Moments of inertia | 0.029, 0.029, 0.043 kg·m² | E |
| Wheels' axle | through the middle of the shell | A (one photograph suggests 15 mm ahead) |

## 2. Wheels, bumper, castor

| Part | Figure | Basis |
| --- | --- | --- |
| Wheel | 70 mm across (220 mm a turn), 22 wide | A; width P |
| Tyres' middles | 239 mm apart | A |
| Where a tyre bears | 2 mm outwards of its middle | F |
| Encoder | one channel, 262 pulses a turn (0.84 mm a pulse) | A |
| Suspension | 26 mm of travel, 630 N/m a wheel, 4.5 N at full extension | stiffness from standing equilibrium; preload E |
| Wheel drop switch | at -12 mm | E |
| Motor | 0.65 N·m stall, 14.3 rad/s free, 0.1 N·m dry friction | E |
| Bumper | 9 mm of travel, switches at 4.5 mm, 450 N/m, 0.5 N at rest | unverified |
| Scanner's cap | switch at 1.5 mm | E |
| Castor | roller 25 mm across, 144 mm ahead, trails by 9 mm | across and ahead P; trail and 10 mm width E |
| Floor friction | generic values for each floor | E |

**Where the tyres bear.** In turns one real S50 acts as if its wheels were
243 mm apart, not 239 (gyro against wheel pulses, two cleanings), on the spot
and on arcs alike. So the tread is moved outwards (`sim:bearing_offset`). Why
is not measured.

## 3. Floor, wall and compass sensors

- **Floor sensors:** four rays downwards, ahead of the axle on a circle of
  162 mm at 10 and 80 degrees either side (**A**), triggered beyond 35 mm.
- **Wall sensor:** one ray forward and to the right (**A**). Its reading follows
  the nominal curve the robot's software converts with, to 55 mm from the edge
  (**A**). What a real sensor reads from a given surface is not known.
- **Compasses:** two, at the front corners. Their addresses are **M**; their
  places, axes, noise and ranges **E**.

## 4. Scanner

| Figure | Value | Basis |
| --- | --- | --- |
| Turning axis | 31 mm ahead of the middle, beam 88 mm up | A, P |
| Samples, turns | 360 a turn, 5 turns a second | A |
| Range | 0.15 to 6 m | D, A |
| Lens from the axis | 20 mm, turned 7 degrees | A |
| Angle of sample 0 | 98.4 degrees clockwise from forward | A |
| Range noise, drawn for each ray | 2.7 mm for each metre | M |
| Range noise, drawn once a turn | 0.5 mm | M |
| Posts' shadows | samples 98-105, 222-230, 349-356 | M |

The noise comes from one robot standing: the same ray varied by 3 to 4, 6 and 9
to 11 mm at 1.7, 2.4 and 3.7 m, and a turn's rays shared 0.4 to 1.7 mm. The
shadows come from 6570 turns. The beam is a line, with no width or rise: the
S50's has not been measured.

## 5. Inertial sensor

A Bosch BMI160, axes as the body's, 103 mm ahead of the axle on its middle
(**M**, from what the accelerometer felt in turns) and 77 mm up (**P**, **E**).

- **Delay.** The turning rate comes **25 ms** (±10) after the body turns
  (`sim:latency`, **M**: the gyro against the wheel counts in two cleanings,
  less what the robot's programs, its serial link and the chip's filter account
  for). **Its cause is not known.** It is one robot, assumed to be the model's.
- **Filter.** The chip's low-pass at what the programs set, about 40 Hz
  (**D**). The data sheet does not give its order: the first is taken, which
  makes a sample about 1 ms late. An analog filter with the same -3 dB point
  would take 4 ms.
- **Noise at rest:** 0.9, 1.0 and 1.2 mg on the accelerometer (**M**, on its
  station); the gyro's is the data sheet's density (**D**). Bias is drawn for
  each run: 0.5°/s and 10 mg (**E**).
- **Vibration** (**M**, two cleanings in one room), RMS in x, y, z:

| While | Accelerometer, mg | Gyro, °/s |
| --- | --- | --- |
| driving straight | 49, 27, 108 | 3.0, 6.8, 2.5 |
| turning | 46, 45, 62 | 1.7, 3.3, 2.5 |
| standing | 2.0, 1.4, 1.7 | none |
| the fan alone starting | 4 to 6 | none |

These were read behind the chip's filter, so the description gives them divided
by 0.92. The model's vibration is white; the real one is not.

## 6. The model and the one robot

What every S50 shares is in `robot.sdf`: sizes, masses, springs, the chips and
their filters, the delay, the posts, noise and vibration. What differs from
robot to robot is in `units/first.sdf`:

| Figure | Model | That robot |
| --- | --- | --- |
| Scanner's angle zero | 98.4° | 0.7° farther clockwise (±0.25) |
| Gyro scale about z | exact | reads 1.3 % low (±0.2) |
| Inertial chip's clock | exact | 1.5 % fast (±0.1; the data sheet allows 1 %) |
| Accelerometer offsets x, y, z | drawn for each run | -13, -25, +15 mg |
| Compasses' factory trim | none | as read from its chips |

Keep the scale and the clock together: the robot's programs add a fixed 10 ms
for each sample, so the two nearly cancel in its heading. To run with these
figures, open `units/first.sdf` or give it to `--robot`.

## 7. What is left out, and what is not known

- Why the gyro is late.
- The weak readings a real wall sensor gives from farther off than 55 mm.
- The suspension slides straight up; the real wheel swings on an arm.
- The scanner's beam width and rise; what it loses on black things and glass.
- The order of the chip's filter.
- The centre of mass, inertia, motors, bumper and friction, which are estimates.
- The station's contacts, infrared sectors and timing
  ([known limits](../../docs/known-limits.md#roborock-s50)).
