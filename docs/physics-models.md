# Physics models

File formats are in [scene-format.md](scene-format.md). Robot values come from
the robot's SDF file; where the [S50's](../robots/s50/physics.md) and the
[K10+'s](../robots/k10-plus/physics.md) come from, and
[how to calibrate a robot](calibration.md). "Estimate" means nobody has measured
it.

## Rigid bodies and contacts

Rapier 3D, double precision, at 400 Hz of virtual time with four solver
substeps. The robot is one multibody built from its SDF. Its parts do not
collide with each other. A contact uses the smaller of the two friction
coefficients. Contacts are computed afresh each step, so points do not travel
round with a turning wheel.

Beside an edge of a box, a contact is computed with the piece of the box within
half a metre of the part: Parry's tolerances are finer than rounding at
coordinates of tens of metres, and the floor's boxes are longer than that.

- **Wheels and castor roller.** A rolling part is a 20 µm wide tread, which
  keeps only rim contacts, plus a shoulder cylinder of the full width, 0.5 mm
  smaller in radius. The narrow tread avoids scrub in a turn on the spot. The
  shoulder catches ledges and narrow grooves.
- **Where a tyre bears.** `sim:bearing_offset` in a tyre's collision moves its
  tread from the middle of its width outwards, m. The robot turns about the
  places its tyres bear on, so it turns less than the distance between their
  middles says. The K10+ (4 mm) and the S50 (2 mm) have figures, fitted on the
  gyro against the wheel pulses of their cleanings: the ratio was the same on
  the spot and on arcs, so it is taken for geometry, not creep. Why the real
  tyres bear there is not measured.
- **Bumper.** Only the front arc (`sim:angular_coverage_rad`) moves with the
  bumper. The rest of the circle is fixed to the chassis. Its switches close at
  `sim:trigger_displacement` and open below `sim:release_displacement`.
- **Drive motors.** Torque is `duty × effort − damping × speed`. With a
  `sim:wheel_motor` on the emulated MCU path it is `Kt × (duty × V − Ke × ω) / R`
  at the loaded pack voltage; zero duty brakes, a disconnected bridge coasts.
  Gear dry friction is separate.

## From a duty written to a wheel's torque

The physics steps in spans of 2.5 ms and holds one duty through each. A span
starting at T is driven with the time-weighted mean of the duty over the 2.5 ms
that ended a lead before T, so that the physics can compute the span while the
processor runs on to T. The lead is `ACTUATION_LEAD` (`world/body.rs`),
0.25 ms. The motor rail's voltage is the one the pack had then.

So a duty written at time t acts from the first boundary that is more than the
lead after t: between 0.25 and 2.75 ms later, and in full from 2.5 ms after
that. Measured from the middle of the time a duty is averaged over to the
middle of the span it drives, the delay is 2.75 ms. Without the lead it was
0 to 2.5 ms and 2.5 ms. A calibration of an actuator's delay against a real
robot has to count it.

The duty is looked at where the processor stops, not when it is written: at
most 128 of the engine's ticks later on an S50 (under 2 µs), and at most 1 ms
later on a K10+, whose processor stops for each millisecond, each span, the
lead and each scan.

## Floor, walls and relief

A grid scene has walls 0.5 m high on `#` and `?` cells and around the grid, and
a flat floor. Right of a step edge the floor is 0.18 m lower. A mesh scene takes
floor and obstacles from the mesh; the grid then only gives coordinates, rooms
and the drawn map. The dock and soft bodies are added to either.

Walls and obstacles have friction 0.5. The floor has the static coefficient of
the first entry of `sim:floor_friction`, or of a region's entry for the wheels
and castor inside it. The solver has one coefficient per contact, so the
kinetic value is not used. The S50's coefficients are generic table values, not
measured. Friction is per mesh triangle.

Relief changes the floor's height under contacts and floor rays, not the plan:

- The floor collider is raised to the highest relief within 0.20 m, so every
  contact is found. Each support contact (normal within about 2.6° of vertical)
  then moves to the relief's height at its point. The normal tilts by the grade.
- A tile joint is a raised-cosine dip of width `span`. It tilts nothing.
- A drain is a set of planes from 0 at the outline down to `drop`.
- A rug rises over `edge` with a smooth step. Its pile is a fixed sum of sine
  waves in position, scaled by `texture`. It adds no damping or traction of its
  own.

The LiDAR casts each sample from the lens along the beam as the body's roll and
pitch tilt it. A start pose that overlaps the mesh, the dock upright or a soft
body is refused.

## The beam

A scanner whose description has no [`sim:beam`](../robots/README.md#the-scanner)
casts one ray a sample. With one, the beam has a Gaussian profile,
`exp(-2 r²/w²)`, in the scan plane, taken as seven rays with a seventh of the
light each, at the middles of equal shares of it. The lens is a point and the
beam is focused there: its width is the divergence times the way.

Each ray's return has a strength of `1 / d²`, or what [glass](#glass) leaves of
it. The receiver sees a return at a place that goes with `1 / d`. Returns whose
distances differ by less than `merge_step` of the farther one make one spot,
read at its centroid; of spots farther apart it takes the brightest. So an edge
in front of a near background reads between the two over the width of the beam,
and one far in front of it reads as one or the other. The receiver's own view is
not shadowed by what stands before it.

The beam leaves the turning head upwards by the description's
[`sim:beam_elevation_deg`](../robots/README.md#the-scanner), the same all round,
beside what the body's roll and pitch give it. It has no height: a low thing is
met or passed over at one distance, where a real beam does so over some way.

## Range noise

A reading is the true distance `d` plus two gaussian errors, with the standard
deviations of [`sim:range_noise`](../robots/README.md#the-scanner): one drawn
for every ray, one drawn once a turn and shared by all of its rays. Each is
`a + b·d`. The result stays within the scanner's range. The point, the ray and
what the firmware gets are all this reading; a sample without an echo stays
without one.

The K10+'s and the S50's figures each come from one robot standing. The K10+'s
turns were compared at the same angle: its samples' angles differ by a few
tenths of a degree from turn to turn, which on a slanting wall looks like noise
if samples are compared by their number. The S6 Pure has older figures, taken by
number from a K10+.

## Inertial sensor

With `sim:noise_enabled`, every reading of each of the six axes gets the SDF's
elements `noise/stddev` (white), a bias drawn once a run with
`bias_stddev`, and a second part of the bias with `dynamic_bias_stddev` that
takes a new value every `dynamic_bias_correlation_time` seconds. With
`sim:vibration`, the accelerometer also gets white noise of `active_rms` while a
wheel, a brush or the fan runs, and of `rest_rms` otherwise. A description may
tell turning and the fan alone apart, and shake the gyro too
([robots](../robots/README.md#vibration-of-an-inertial-sensor)).

A chip's model filters what it is given, noise and vibration included, with a
first order low-pass at the setting the firmware chose. A firmware library has
no chip and reads the motion unfiltered.

`sim:latency`, in `angular_velocity` or `linear_acceleration`, is the time in
seconds from the body's motion to the value in the chip's data registers. The
chip's model tells how late its own filter makes a sample at the setting the
firmware chose (the filter's group delay); the rest is a pure delay, in virtual
time, of the motion the chip is given. Where the filter alone is later than the
declared time, nothing is added and a line says so, once. Noise, bias and
vibration are not delayed. Without the element nothing changes.

One robot's own errors come on top: `noise/bias_mean` is added to the drawn
bias, and `sim:scale_error` in a gyro axis makes it read that share too much
([one robot of a model](../robots/README.md#one-robot-of-a-model)).

The gyro's white noise is the data sheet's density of the chip; the S50's
accelerometer's was measured. Bias and drift are estimates. The S50's vibration
was measured, and the K10+'s fitted to its size; the robot's SDF says which
figure is which.

## Seeds

Every random value is a function of the run's seed and the sample's number, so
the same run gives the same readings.

## Finishes

A scene names the [finish](scene-format.md#surface-xml) of a thing; the
robot's description says what its scanner makes of each finish, with
[`sim:finish`](../robots/README.md#the-scanner): the share of rays with no echo
by distance and angle of incidence, and how much farther than the surface the
scanner reads. A scanner without figures for a finish sees any surface. The
rule is in [`finish.rs`](../crates/engine/src/sensors/lidar/finish.rs).

A sample takes the finish of the place where its light ended, after the beam and
any glass have made one reading of it. It is lost with the share that the table
gives there, straight between its figures and held at its edges, as any sample
without an echo: nothing for the firmware and no point in the cloud. Whether it
is follows from the run's seed and the sample's number. The incidence is taken
in the scan plane.

Only the K10+'s scanner has figures, from three cleanings of one real K10+ in
one bathroom. Black is lost near. Of the rays at a glossy black bin, half or more
get no echo within half a metre at 30 degrees or more; at a metre and up to 30
degrees nearly all get one.

## Glass

A ray that meets a `<glass>` pane before anything else can come back three
ways. Each return gets a strength, in units of a wall seen head on from 1 m,
for a way of length `d` and incidence `θ` on the pane:

| Return | Strength | Where the scanner puts it |
|---|---|---|
| the pane itself | `exp(-(θ/3°)²) / d²` | on the pane |
| what lies behind | `exp(-2 k w / cos θ') (1-R)² / d²` | where it is |
| what the pane mirrors | `R² / d²` | behind the pane, as far as the way through the mirror is long |

`R` is the reflectance of the pane's two faces for unpolarised light (Fresnel),
with the index of soda-lime glass at the beam's wavelength (800 nm without one).
The glass itself takes up or scatters light on the way through, there and back:
`k` is the pane's `extinction`, per metre, `w` its thickness and `θ'` the angle
inside the glass (Snell). Each pane on the way counts.
The strongest return above `1 / range²` wins, `range` being the scanner's; else
nothing comes back. A path meets at most three panes. A ray that meets no pane
is cast as without glass. The incidence on the surface at the end of a way is
left out: the recordings are told no better with a cosine of it.

A real receiver loses more than this of what comes back through a pane or by
way of it, and how much is the scanner's: its description gives it as
[`sim:finish`](../robots/README.md#the-scanner) `glass`, a table like a
finish's, with the angle of incidence on the pane. A sample that reads anything
but the pane's own echo, after a pane, is lost with that share, decided by the
run's seed and the sample's number; a mirrored way loses as one that goes
through. A scanner without the table loses nothing more.

The 3°, that a pane head on returns as much as a wall, and the 30 per metre of
a pane that states no extinction are fitted on scans of a K10+ in a bathroom
with a shower of two panes, one behind the other: one scanner and one shower.
Glass takes up near infrared light by the iron in it, so no figure fits every
pane: low-iron glass takes up less, tinted glass more, and a scene that means
one of them says so.

The K10+'s table is the mean of two cleanings, one in a lit room and one in a
dark one. With the table of either, the share read behind the panes in the
other, by angle and distance of the wall, is within 10 points (rms); by angle
alone within 16, and with one extinction for everything within 23. Two other
rules did worse and are not in the model: a chance for every return that grows
with its strength (19 points), and a random factor on the strength of every
return, the strongest then winning (22).

The reading of a mirrored return, behind the pane, is all the firmware and the
robot's own map get. Besides it, a ray carries the path its light took: up to
three places where a pane turned it, and where it really ended. With a wide
beam it is the path of the strongest ray of the spot that is read. The app's
scene draws that path (`sweepersim_ray_v1` in `session.h`); recordings and MCP
tell the reading only.

## Soft bodies

Each 2.5 ms step tests the robot's collision shapes against the rest shape of
each body in its current pose. For contact depth `d`, unrecovered recess `p`,
reference depth `s` (`sink`) and permanent fraction `r` (`retained`, zero for
upholstery):

```text
x  = max(0, min(d, limit) - p) / (s (1 - r))
F0 = 9.80665 ((1 - b) x + b x³)
P  = share × F0
c  = min(damping × P, 1 / (dt × inverse_mass))
F  = max(0, P + c × closing_speed)
```

- On a fresh patch, about 1 kg of load sinks `s`. A sack uses `b` = 0.42,
  `limit` = 48% of the smallest semi-axis, and blends `s` towards `rim_sink` by
  the square of the downward part of the surface normal. Upholstery uses
  `b = (s / thickness)²` and `limit = thickness`.
- After unloading, the recess above the permanent part decays as
  `exp(-t / recovery)`. A second push must reach the surface before it loads
  again.
- A dent spreads with weight `(1 - (distance / radius)²)²`, radius 180 mm on a
  sack and 115 mm on upholstery.
- Contacts within 100 mm share one load, weighted by `exp(depth / 3 mm)`.
- A sack also has a packed bed inside its floor footprint, with radial force
  `9.80665 (depth / sink)²`, and a small rigid plug as the final stop (friction
  0.35).
- Friction opposes slip with
  `min(friction × F × v / (v + 0.02), v / (dt × inverse_mass))`, `v` in m/s.
- For direction `u`, lever arm `arm` from the link's centre of mass, link mass
  `m` and world inertia `I`:

```text
a = 1 / m + (arm × u)ᵀ I⁻¹ (arm × u)
q = (u.x² + u.y²) / sack_mass            (0 for upholstery)
inverse_mass = contacts_on_link × a + contacts_on_body × q
```

  These limits stop damping or friction from reversing a motion in one step.
- The robot part receives the force and moment, so bumper and wheels react as
  to any contact. A sack takes the opposite horizontal force. The floor removes
  up to `pull × dt` of its momentum, scaled by its weight plus the vertical
  contact load. It stops dead at the first obstacle or other soft body. Two
  moving sacks do not exchange momentum.

`b`, the limit, spread, sharing, bed, plug, the 0.02 m/s constant and the
material defaults are all estimates. The LiDAR, wall-follow sensor and dock
infrared see the deformed surface; the apps get it at 50 Hz. A board restart
keeps position and dents, a full reset restores them.

Skin vertices inside a robot part are only moved out of it. The model is meant
for vacuum-robot speeds and furniture sizes.

### Measuring a material

The ranges are estimates of what real furniture gives.

| Attribute | Sack / upholstery range | How to measure |
|---|---|---|
| `sink`, m | 0.020–0.055 / 0.003–0.010 | depth under a flat 100 mm disc pushed with 9.81 N into a fresh central patch |
| `rim_sink`, m | 0.040–0.085 / — | the same, under the overhanging edge |
| `retained` | 0.15–0.55 / — | depth left after 60 s ÷ greatest depth |
| `recovery`, s | 1–10 / 0.04–0.30 | video: time for the recoverable dent to shrink to 37% |
| `mass`, kg | 3–7 / — | weigh it |
| `pull`, N | 8–22 / — | luggage scale, low pull until it moves |
| `thickness`, m | — / 0.012–0.040 | fabric to wood at the low front and end rails |
| `damping`, s/m | 3–8 / 1–4 | extra force fraction at one depth ÷ approach speed |
| `friction` | 0.20–0.50 / 0.15–0.45 | sliding pull ÷ load, with a plastic sample |

## Charging dock

The upright, and any further box a station has, is a wall-like body. The plate is floor: the castor rides onto it.
A robot with a station of its own (`sim:station`) meets that one wherever a
scene stands a station. A robot without a charging description gets these bodies only, with no contacts
and no beacon.

**Contacts.** A contact is flat (`x y z`: down on the robot, up on the station)
or upright (`x y z yaw`: it faces that way). Each robot pad, tilted as the
chassis is, is clipped to its spring face and to the stroke between `min_compression` and `travel`. The robot is
seated when both keep at least `min_overlap_m2` of area. The S50 sits with its
axle 0.232 m in front of the dock origin, facing it; the K10+, whose bars are
on its rear face, 0.209 m in front, facing away. With `sim:pilot`, a robot
that has a pilot divider first sees the pilot voltage; the supply follows after
the start time, when the robot closes its charge gate.

**Charger.** On the S50 the current and voltage limits are what the firmware
writes to the charger. A charger enabled by a pin (`sim:charger`, the K10+'s
MP2659) has the description's limits: a constant current until the pack's
terminals reach the voltage, then a current that falls as the cells fill.

**Infrared.** Four emitters send frames of eight cells, highest bit first, as
pulses on three receiver inputs: each a short pulse or a long one, the bits of
the emitter's code. The S50's station sends them in turn, one frame each; the
K10+'s sends all four at once, so a receiver that sees several puts out long
every cell that one of them makes long, and gets their codes together. A
receiver sees an emitter when each is inside the other's aperture and range and
nothing in the scene blocks the line. A shield, on the S50's station, lets each
inner beam reach only `centre_overlap / 2` past the centre line. A pulse that
has started keeps its width. The beams are straight lines: no reflection.

The K10+'s codes and the order of its zones come from the station's and the
robot's programs. Its step, 700 µs, is what the robot's kernel reads with its
100 µs timer; the station's program nominally makes 500 µs.

Pad and spring positions, stroke, pilot, beam sectors, the S50's timing, the
places, directions and apertures of emitters and receivers, the K10+'s station
and its charge current are estimates.
The S50 receiver layout is a hypothesis from the patent family CN108879809B;
a public teardown confirms only one front sensor. The dock's envelope and supply
rating are from the manual.

The battery and the battery-backed clock belong to the robot and survive a scene
change.

## Brushes and fan

With `sim:rotor_dynamics` in the SDF, each of fan, main brush and side brush is
one DC motor at its output shaft, stepped every 2.5 ms. Without it, current and
tachometer follow linear PWM curves.

With reference voltage `V`, `R = V / stall current` and
`K = (V − R × rated current) / rated speed` (torque constant and back-EMF
constant):

```text
I = (duty × pack voltage − K × ω) / R
inertia × dω/dt = K × I − resisting torque
```

Rated current and dry friction come from the two ADC codes of each motor
(`sim:fan_counts`, `sim:main_brush_counts`, `sim:side_brush_counts`) and
`sim:current_ma`. The first code gives dry friction. The difference gives drag
at rated speed: quadratic for the fan, linear for the brushes. A stalled shaft
stays still until the motor beats friction. An unpowered motor coasts with no
current. Direction lines reverse the brushes.

- Brush drag scales with floor contact: rays below the roller's middle and ends
  and at four points of the side sweep. It is 1 on level floor, falls towards 0
  with clearance and is at most 2. The chassis feels no reaction.
- `sim:airflow_restriction` (0 to 1) lowers fan load, so it spins faster.
  `sim:extra_drag_nm` adds torque to the two brushes, to simulate an obstruction.
- Current readings clip at 4095. The supply pays `duty × I` when positive;
  braking energy is lost in the motor.
- The fan tachometer follows shaft speed, also while coasting, as long as the
  fan's supply pin is on.

All values are estimates: inertia, stall current, speeds under load, gear loss,
brush load and tachometer pulses per turn (see the
[S50 SDF](../robots/s50/robot.sdf)). Brush turning directions are not verified.
Recorded brush and fan signals are listed in [telemetry.md](telemetry.md).

What differs from real robots is in [known limits](known-limits.md).
