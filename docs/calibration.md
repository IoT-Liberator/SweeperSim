# Calibrating a robot

For adding a robot, or fitting the simulator to your own. The aim comes first,
then what to record, how to work and when to stop. The
[S50](../robots/s50/physics.md) and [K10+](../robots/k10-plus/physics.md) pages
are worked examples; [robots](../robots/README.md) has the description's
elements.

## What good enough means

The simulated robot should behave like the real one over whole runs, within what
the real one's runs differ among themselves. A cleaning is not repeatable:
compare the spread of several runs, never one run with one run. Three simulated
K10+ cleanings of one room had 120, 151 and 138 bumps; two real ones had 140 and
123.

Decide before measuring what you will compare (bumps, time, where the robot got
stuck, how far its map is from the room), and what result would count as
success.

## What to record

- Every message of the running robot with its own time stamp and the time it
  arrived.
- Raw wheel pulses, the inertial sensor, the scanner with the strength of each
  point, and the commands to the motors.
- 40 s standing before and after each run.
- Two or more runs of the same room on different days, one of them in the dark;
  one that only maps and one that cleans.
- The start pose marked on the floor, and photos of the room at each run.

The recorder must not slow the robot: measure that it does not. What you record
shows your home: keep it to yourself.

## The order of work

1. **The room.** Fit the walls and the robot's path together. Place whatever
   moves (a scale, a bin, a mop) anew for each run: one thing 7 cm off can make
   a trap that the real room does not have. The robot's own touches place things
   to millimetres, better than photos.
2. **Scanner.** Angle zero from walls and the direction of straight driving; the
   lens's offset from how bearings bend with distance; posts from their shadows;
   the beam's rise from an edge of known height; its width at free edges; noise
   ray to ray and turn to turn, compared at the same angle; losses by distance
   and incidence for each surface.
3. **Inertial sensor and timing.** Bias and noise standing; mounting tilt, told
   from the floor's slope by driving it in several headings; its place from what
   it feels in turns; the delays between wheels, gyro and scanner.
4. **Mechanics.** Weight on each wheel and the castor; spring forces on a
   kitchen scale; way per pulse against the scanner; effective track in turns;
   bumper travel and switch point.
5. **Whole runs**, compared by the same measure on both sides: not only how many
   bumps, but where, and what happens between two of them.

Change **one cause at a time**, or changes that act in different places. If a
total does not move, look at single events before adding another change.

## Product or unit

Two kinds of figure, in two places.

- **The model** (`robots/NAME/robot.sdf`): what every robot of it has. Sizes,
  springs, optics as built, chips and their filters, noise, vibration, delays.
- **One robot** (`units/*.sdf`, or a file of your own): what manufacture leaves
  open. The beam's rise, the scanner's angle zero, gyro bias and scale,
  accelerometer offsets, mounting tilts.

A unit file [includes the model and changes values](../robots/README.md#one-robot-of-a-model).
Where the model's figure is not known, use the middle of the range that a maker
of a like part states, and say so; for an error, use 0. Give each value its
source, uncertainty and allowed range. `sweepersim names --robot FILE` shows
what your file changes. A figure measured on one robot and taken for the model
is an assumption: write that too.

## Latency, and who reports it

Delays matter: on the K10+, declaring the gyro's 40 ms removed most of the extra
bumps of the simulated robot.

The description states the **total** delay from the body's motion to the value
in the chip's data registers (`sim:latency`). The chip's model reports how much
of it its own filter causes, and the engine adds the remainder. Where the filter
alone is slower than the total, nothing is added and the run says so. A firmware
library gets no chip filter, so the whole of it is a plain delay.

Before you declare a delay, read the chip's data sheet and take off what your
programs, links and filters explain. At each figure, ask at which stage it was
taken: on the wire, after the chip's filter, or after the firmware. What another
processor does to a signal can be measured by running its program in the
simulator with known inputs.

## General models, not fudge factors

A correction that applies to one robot, one room or one outcome hides the cause.
Put a figure where the physics is: a tyre that bears off its middle is a place
in the description, not a factor on turning. A rule that other robots can use
with their own figures is worth more than one that only fits yours.

- Fit on one run and test on another.
- Compare with the simplest guess. A formula has to beat the measured table on
  data it has not seen.
- Say what the data cannot tell, and mark estimates as estimates.

## When to stop

Stop when the difference from the real robot is within the spread of the real
robot's runs. Tuning further fits the noise of those runs, and the figures stop
meaning anything for the next room or the next robot.

Runs of firmware libraries and of the K10+'s programs take a noise seed:
[`sweepersim repeat`](user-guide.md) runs the same cleaning with several and
shows the median and range. Runs of the S50's images do not.

## Mistakes to avoid

- A thing placed wrong in the room, blamed on the furniture beside it.
- A window that infrared passes, taken for a black surface.
- A strength computed from an average instead of read.
- A part taken off the robot, left in the scene.
- A lost message taken for a decision of the robot.
- A number believed without looking at the picture.
