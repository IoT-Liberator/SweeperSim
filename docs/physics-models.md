# Physics models

File formats are in [scene-format.md](scene-format.md). Robot values come from
the robot's SDF file. "Estimate" means nobody has measured it.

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
- **Bumper.** Only the front arc (`sim:angular_coverage_rad`) moves with the
  bumper. The rest of the circle is fixed to the chassis.
- **Drive motors.** Torque is `duty × effort − damping × speed`. With a
  `sim:wheel_motor` on the emulated MCU path it is `Kt × (duty × V − Ke × ω) / R`
  at the loaded pack voltage; zero duty brakes, a disconnected bridge coasts.
  Gear dry friction is separate. No driver current limit is modelled.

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

Limits: one contact per collider and load path; no constant volume, fabric
tension or beads; skin vertices inside a robot part are only moved out of it.
The model is meant for vacuum-robot speeds and furniture sizes. Stiff input or
a teleport into a body has no stability guarantee.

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

The upright is a wall-like body. The plate is floor: the castor rides onto it.
A robot without a charging description gets these bodies only, with no contacts
and no beacon.

**Contacts.** Each robot pad, tilted as the chassis is, is clipped to its spring
face and to the stroke between `min_compression` and `travel`. The robot is
seated when both keep at least `min_overlap_m2` of area. The S50 sits with its
axle 0.232 m in front of the dock origin, facing it. With `sim:pilot`, a robot
that has a pilot divider first sees the pilot voltage; the supply follows after
the start time, when the robot closes its charge gate.

**Infrared.** Four emitters take turns, one slot each, sending an 8-bit code,
highest bit first, as pulses on three receiver inputs. A receiver sees an
emitter when each is inside the other's aperture and range and nothing in the
scene blocks the line. A shield lets each inner beam reach only
`centre_overlap / 2` past the centre line. A pulse that has started keeps its width. Carrier, reflections
and gain control are not modelled.

Pad and spring positions, stroke, pilot, beam sectors and timing are estimates.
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
There is no pressure or filter sensor, debris or tangling. Recorded brush and
fan signals are listed in [telemetry.md](telemetry.md).

## Known limits

What the simulated robots do differently from real ones. Each line is a place to start contributing.

- On floors made of a mesh a robot gains small amounts of energy, and may lift by up to about 11 mm.
- The S50 and the S6 Pure lift on the soft rug.
- The K10+ loiters at walls and corners, and may stop there with a fault.
- The K10+ does not drive back out of a shower over a sill 13 mm above the shower's floor, which a real one crosses.
- The K10+'s inertial sensor is quieter than the robot's: vertical acceleration spreads over 9.8 to 10.2 m/s², not 9.1 to 11.0, and the gyro has almost no bias.
- Glass is a wall to every scanner. A K10+'s beam goes through a shower's glass except head-on, and its map shows reflections beyond the walls.
- Scanner ranges have no noise; a K10+'s at rest spread 3.8 mm at 0.6 to 0.9 m and 7.5 mm at 2 to 3 m.
- The K10+'s software may read a full pack as low, and then refuse to start.
- The K10+'s docking and charging are not modelled.
- Two runs of the same input differ on the K10+: its processor runs on the computer's own cores, in real time.
- The K10+'s image runs only on a Mac with Apple silicon: the packages for Linux and Windows carry no virtualisation helper.
- The K10+'s run tells no robot map, its console takes no typing and its transfers are not traced.
