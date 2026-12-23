# Scene geometry: static meshes and floor relief

A scene is an occupancy grid (`width`, `height`, `cell`, `grid`, bottom-up
rows) with its dock approach and an optional stair edge. Beside the grid a
scene may name four kinds of geometry.

- a **static mesh**: triangles of the floor, of obstacles and of an
  optional trim layer, which replace the grid's floor and wall boxes in the
  physics and the sensors;
- a **floor relief** (surface XML): wheel-scale height changes of the floor
  (tiles, a drain grade, a rug), and over a grid scene also low solids the
  grid cannot express (platforms, thresholds, skirting). The same file may
  give **floor regions** of a mesh a surface of their own (a carpet, say):
  their friction, not their height.
- an optional **charging dock** with a solid upright, a low plate and two electrical contacts.
- [**soft bodies**](soft.md), which supply their own contact shapes,
  scanner returns and display geometry.

Without a `soft` file the world uses the static scene's bodies, colliders
and contact hooks in their original order. There are no skin intersections
to test. Without a mesh, dock or soft bodies the scanner uses the grid ray
path. A viewer can still receive an empty skin snapshot when a scene changes.

## The scene file

A JSON object. Only the grid is required; every other member is optional,
and members a reader does not know are ignored.

| Member | Meaning | Read by |
|---|---|---|
| `width`, `height`, `cell`, `grid` | the occupancy grid: cells across and up, cell size in metres, one character per cell, rows bottom-up (`#` wall, `?` unknown, `.` floor, `A`–`J` floor of a segment) | engine, app, tools |
| `dockApproach` | `[x, y, yaw]`, the start of a run (sweepersim, sweepersim-bench, the app's robot runs); `[0, 0, 0]` without it | engine, app |
| `start` | `[x, y, yaw]`, where the app's bench places the robot; the dock approach without it | app, tools |
| `dock` | `[x, y, yaw]`, the charger marker and optional station origin | engine, app |
| `dockFile` | path to the charging dock description. Requires `dock` | engine |
| `drop` | the grid's step edge, `[ax, ay, bx, by]` (or `[ax, ay]`): floor to the right of A→B is missing near it; ignored when a mesh gives the floor | engine, app |
| `wall`, `stairs` | bench probe poses `[x, y, yaw]`, offered when present | app, tools |
| `segments`, `origin` | the rooms (`id`, `name`, `x`, `y`) and, for a scene made from a robot map, the grid's origin in map pixels | app, tools |
| `name` | the scene's name in the app (menu, status bar, HUD); the file name without it | app |
| `mesh` | a static mesh, see below | engine, app |
| `surface` | a floor relief and floor regions, see below | engine |
| `soft` | [soft body XML](soft.md) for movable sacks and fixed upholstery | engine, app |
| `view` | the mesh's display file for the app; `MESH.view` without it; ignored without a mesh | app |

Paths (`dockFile`, `mesh`, `surface`, `soft`, `view`) are relative to the scene file's directory
or absolute. A copy of a scene written elsewhere must re-express its relative
paths (tools/diag/validate/perturb-scene.py does).

## Naming geometry in a scene

The scene JSON accepts four optional paths for physics geometry.

### Charging dock

[The S50 example](../examples/dock-s50.json) uses [this dock](../robots/s50/dock.sdf).
Its origin is the centre of the back edge at floor level. Yaw points into
the room. Place it on the same level as the starting floor. With the supplied
geometry the robot seats 0.232 m along that direction, facing back toward the
dock (yaw + π). The start pose is always honoured. A marker alone adds no
station. For a robot without a charging description the named dock is a
solid body only: no contacts and no beacon.
The corresponding command suffix is `dock=X,Y,YAW,PATH`, with the same
path escaping as the other geometry. Both front pads must overlap their
spring faces within the working stroke. Spring positions, contact area,
travel and plate thickness are estimates.

The S50 pack and battery-backed clock persist when the scene changes.
Off the dock, housekeeping and the motors drain the pack. The SDF supplies
the initial charge, clock epoch and oscillator. The MCU bench uses the
loaded pack voltage and each drive wheel's own rotation to compute torque,
current and encoder edges. Wheel slip can produce encoder counts while
the chassis stays still. A seized gearbox can draw high current with no
rotation. Robots without battery feedback retain their fixed inputs.

The dock description places four estimated IR sectors behind the face.
Their mask bits are 1 and 2 for the centre pair and 4 and 8 for the outer
pair, left and right as seen by the approaching robot. Each slot contains
one demodulated code. Each S50 receiver has its own pose, apertures, range
and GPIO. Opaque geometry along the light path blocks reception. The
middle receiver is modelled on top, following a family patent. The S50
placement, timing and sector assignment still need measurement. Only one
frontal sensor was confirmed during teardown. The three electrical paths
represent independent MCU inputs. Each pulse uses visibility at its leading
edge and retains its width across a change in sector.

### Mesh and surface files

```json
{ "width": 80, "height": 60, "cell": 0.05, "grid": "…",
  "dockApproach": [0.8, 1.2, 0.0],
  "mesh": "room.mesh",
  "surface": "../relief/room.xml",
  "soft": "furniture.xml" }
```

A relative path is taken from the scene file's directory; an absolute one
as it is. JSON string escapes are allowed. Coordinates in all three files are
map metres, the frame of the grid: origin at the grid's lower left corner,
+X right, +Y up, +Z up.

A scene reaches the engine as the `lidar` command. The geometry follows as
words after everything else, each at most once, in any order:

```
lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH] [soft=PATH]
```

`PATH` is percent-encoded so that it stays one word: every byte outside
`A–Z a–z 0–9 - . _ ~ / : @ + ,` is written `%XX` (a space is `%20`, a UTF-8
character is its bytes). The scene JSON's paths are resolved before they
become words, so the command carries absolute paths. In a command file
(`--scene-command`, or a `--scene` file that starts with `lidar `) relative
words resolve against that file's directory; in a command typed or sent
directly (the `sweepersim-bench --live` bench, `sweepersim-bench --sil`'s first line, the C ABI's
`sceneCommand`), against the process's working directory.

Every way a scene reaches the engine carries the words:

| Entry | How the scene arrives |
|---|---|
| `sweepersim run --scene FILE` | scene JSON or command file |
| `sweepersim-bench --allwinner-r16-native --scene FILE` / `--scene-command FILE` | scene JSON or command file (emulated board) |
| `sweepersim-bench --replay-duty TRACE --scene FILE` | scene JSON or command file |
| `sweepersim-bench --sil`, first stdin line | the command |
| `sweepersim-bench --live`, `lidar …` line | the command, also to replace the scene |
| C ABI `sweepersim_native_run_oem_v1`, `sweepersim_native_run_sil_v1`, `sweepersim_native_send_v1` | the command string |
| C ABI `sweepersim_native_scene_command_v1(path, output, user)` | builds the command from a scene file, as `sweepersim` does |

The files are read when the backend attaches the scene: for a native
session that is when it loads (a bad mesh is a run failure, as a start pose
inside a wall already is); for the emulated board, when the MCU side boots.
Errors name the file and the reason: a mesh made for another grid, a mesh
with no floor under the robot, a malformed triangle, a surface for another
grid, a surface that brings solids over a mesh (see below).

## One ground model

At any place exactly one layer owns the surface the robot touches.

- **Grid scene.** The grid's walls and unknown cells are boxes, the floor is
  the infinite plane or the floor boxes around the stair edge's pit. A
  relief may add platforms (raised finished floor), thresholds and skirting
  as solids of its own, and tiles, a drain and a rug as relief of the floor
  boxes.
- **Mesh scene.** The mesh's floor layer is the floor; its obstacle and trim
  layers are the obstacles. The grid's wall boxes, its unknown boundary and
  the stair edge (`drop`) are not used by the physics or the sensors: the
  mesh has the real floor, voids included. The grid stays the map's
  reference: coordinates, segments, dock and dock approach, and the map the
  app draws.
- **Mesh and relief.** The relief may only change the height of the mesh's
  level floor faces: tiles, a drain and a rug. A surface that brings
  platforms, thresholds or skirting over a mesh is refused, since the mesh
  has its own levels and edges and both would be contact surfaces at the
  same place. A rug or a drain within 0.20 m plus the robot's radius of a
  floor face of the mesh that is not level (a riser, a ramp of the floor
  layer) is refused as well: the floor's shift towards the relief (below)
  would raise or lower that face with it.

How a relief acts on the floor, over boxes or a mesh alike: the floor
colliders that carry it (the grid's floor boxes whose top is at z = 0, or the
mesh's floor layer) follow the relief's upper bound within 0.20 m of the
robot, so that the narrow phase finds every contact the relief can make.
Each support contact on such a floor (normal within about 2.6° of vertical)
is then moved to the relief's height at its own point, and the contact
normal is turned by the relief's grade at the manifold's first point (on a
mesh, added to the face's own grade). Risers, walls and every other face
keep their contacts. Floor rays looking down meet the relief by three
fixed-point steps from the collider's hit. Tiles only lower the floor and
never move it.

## Static meshes

The text format, version 1:

```
mesh1 W H CELL GRID
N_floor
x0 y0 z0 x1 y1 z1 x2 y2 z2
… (N_floor lines)
N_obstacles
…
N_trim
…
```

The first line names the grid it belongs to exactly: width and height in
cells, the cell size as Rust prints it (`0.05`), and the grid string. Then
three triangle layers in order: floor, obstacles, trim. Each starts with
its triangle count (zero for an empty layer); the floor may not be empty.
Each triangle is nine finite coordinates in map metres. Nothing may follow
the trim layer.

- Faces are one-sided for contacts (the triangle meshes fix internal edges):
  wind each triangle counter-clockwise seen from outside, so that its normal
  points out of the solid. A contact coming from behind a face is
  discarded. Rays meet faces from both sides.
- World z = 0 is the highest floor of the floor layer under the axle where
  the robot stands when the scene is attached; there must be one.
- Floor layer: support, with the floor friction of the robot model (the
  static coefficient of the first entry of its `sim:floor_friction`; floor
  regions, below, give parts of the layer another entry's).
  Obstacle and trim layers: obstacles of friction 0.5 against the shell
  (combined by taking the smaller), the same as the grid's walls. The trim
  layer is an obstacle layer of its own only so that contacts with it can
  be reported apart.
- Contacts use the real geometry: whatever part of the robot meets a face
  takes the contact, so the obstacles the bumper meets, those only the
  wheels or the castor meet, and those the laser sees are told apart by
  their heights alone, with the suspension, wheels, castor, encoders, slip
  and the IMU as in any scene.
- The LiDAR keeps the robot's scanner model (turntable phase, clockwise
  bins, lens offset, sector timing, one instant per sample) and casts each
  sample from the lens's position in space along the beam as the body's roll
  and pitch carry the turntable, against all three layers. On a level body
  the beam's plan direction is exactly the grid scene's. The ray reports
  the lens and the point hit (or the end of the range) in plan, and the
  range along the beam.
- Floor sensors cast against the floor, obstacle and trim layers; the
  wall-follow ray against all three.
- A placement needs floor under the robot and a vertical cylinder of the
  robot's radius, between the lowest and the highest point of the chassis
  link's collision shapes above that floor, clear of all three layers. Every
  path checks it when it attaches a scene with a mesh: a native session's
  start, the emulated board's scene, the `sweepersim-bench --live` bench's `lidar` line
  (a refused line leaves the bench's scene as it was). The engine's reason,
  "scene start overlaps obstacle or boundary", is what the desktop app shows.
  The bench also checks placement on a grid with soft bodies. A bare grid
  keeps the native session's start check.

The display file is for the desktop app only: the file the scene's `view`
member names, else the sibling `PATH.view` (beside the mesh, its name with
`.view` appended). A JSON object `{"grid": GRID, "groups": {"RGB": [x, y, z,
…]}}`, groups of flat triangle coordinate arrays keyed by the decimal RGB
colour, drawn only when its grid equals the scene's. Its heights are
presentation: a display file may compress tall walls and furniture for the
cutaway while the mesh keeps true heights. The engine never reads it.

## Floor relief

The surface XML names its grid and lists elements in map metres:

```xml
<surface width="80" height="80" cell=".05">
  <tiles zones="AB" x="0" y="0" dx=".4" dy=".2" stagger=".5" depth=".00005" span=".016"/>
  <drain x="1" y="1" drop=".02" polygon="0 0 2 0 2 2 0 2"/>
  <rug x="2.5" y="2" width="1" height="1" rise=".006" edge=".03" texture=".001"/>
</surface>
```

Width, height and cell are checked against the scene's grid, but they do
not identify it uniquely: use a surface with its own grid only.

- **tiles**: a lattice per zone letter (A–J, the grid's segment cells),
  alternating rows shifted by `stagger` of `dx`. `depth` and the full `span`
  describe the joint as the tread feels it, the tyre's footprint included.
- **drain**: one convex counter-clockwise perimeter around the drain point;
  a continuous piecewise planar grade down to `drop` at the drain, level
  ground on the perimeter.
- **rug**: one rectangle from its lower left corner; `edge` is the inward
  ramp width, `texture` the amplitude of a fixed spatial waveform. Give loaded
  heights; no separate carpet damping is modelled, and the rug's traction is
  the floor's (over a mesh, a floor region gives a rug of the mesh a
  carpet's, see below).
- Use small relief and gentle grades. The relief changes vertical support
  only; the plan and the laser stay as the scene has them. The robot model's
  kinematics give the IMU; the profile does not edit sensor words.

Over a grid scene only:

```xml
<platform x="1" y="0" width="2" height="2" rise=".010"/>
<skirting x="1" y="0" x2="1" y2="2" width=".012" height=".06" friction=".4"/>
<threshold high="right" x="1" y="2" x2="3" y2="2" width=".045" bevel=".015" height=".010" friction=".28"/>
```

- **platform**: the finished elevation of a rectangle; overlaps take the
  higher level, rugs and trim sit on it. Put discontinuities inside walls or
  under a ramp.
- **skirting**: a rigid box along a wall, given by its centre line; offset it
  by half its thickness from the face. The bumper, the wall-follow sensor
  and the placement check meet it; the laser still sees the grid.
- **threshold**: a convex trapezoid strip, `bevel` the horizontal run per
  side. With `high="right"` it rises once, towards the right looking from
  (x, y) to (x2, y2), flush with the higher floor of a platform there. The
  laser and the wall-follow sensor do not see it; floor rays do. Wheel
  contacts and slip follow from the motion; there is no steering rule or
  forced stall.

## Floor regions

A region gives part of a mesh's floor a surface of its own: the rolling
parts (drive wheels and castor) meet the floor triangles inside it with the
friction of the robot model's `sim:floor_friction` entry of that name,
instead of the first entry's. Regions sit in the surface file, beside or
instead of relief, as a rectangle from its lower left corner or a polygon,
map metres; only their outline in plan matters, not any height:

```xml
<surface width="80" height="80" cell=".05">
  <region surface="low_pile_carpet" x="2.5" y="2" width="1.6" height="1.1"/>
  <region surface="dry_tile" polygon="0.5 0.5 2 0.5 2 1.4 1.2 1.9 0.5 1.4"/>
</surface>
```

- **Which triangles.** When the scene loads, a floor-layer triangle of the
  mesh belongs to a region when all three of its corners, in plan, lie
  inside the outline or within 1 mm of it. An outline drawn along a slab's
  edges therefore takes the slab's top and its risers; a triangle that
  reaches beyond the outline (a large floor triangle running under the
  slab, say) is not taken. Friction is held per contact manifold, and with
  a triangle mesh a manifold is one triangle's, so a triangle cannot be
  split: draw outlines along the mesh's edges. A triangle in two regions
  takes the later one in the file.
- **Which coefficient.** The entry's static coefficient (`mu_static`), the
  one the engine gives every floor: the solver holds a single Coulomb
  coefficient per contact, and the kinetic value stays in the model for a
  slip model. It is combined with the rolling part's own friction by the
  rule the colliders use everywhere (the smaller of the two), so a part
  whose own friction is lower (the S50's castor roller, 0.5) is not
  changed by a carpet of 0.88. Body parts other than the rolling ones (the
  bumper, the chassis) keep the floor's coefficient on a region.
- **Errors at load.** A name the robot model's `sim:floor_friction` does not
  list, a region that takes no triangle, a region with no area, and regions
  in a scene without a mesh are refused with a message naming the file and
  the region. A grid scene's floor is one plane, or its boxes, with the
  first surface everywhere; regions need a mesh.
- **Not relief.** A file of regions alone changes nothing else: the floor
  keeps its colliders, its contacts outside the regions, its rays (the
  floor sensors) and its heights. A file that also brings relief keeps
  every rule of the relief above. A scene without regions runs exactly as
  before: no collider changes and no work per step.
- Cost: a lookup per contact manifold of a rolling part with the mesh's
  floor, while regions exist.

## Probes

Two ignored tests drive the robot with the bench's PI rim-speed controller
after 0.5 s at rest, noise and motor vibration off, and write CSV files.
`SWEEPERSIM_PROBE` names the directory they read; nothing else in the engine reads
an environment variable for geometry.

`mesh_probe` reads `ground-probe` in that directory:

```
routes ROUTES
scene LABEL SCENE.json
scene LABEL SCENE.json
```

with paths relative to it. Each line of `ROUTES` is `NAME W H CELL X Y YAW
SECONDS SPEED`: the scene's grid size and cell (checked), the start pose in
map metres and radians, the time to drive and the rim speed asked of both
wheels in m/s. Every route runs in every scene, through the scene file as
any run reads it, and `NAME-LABEL.csv` goes to the directory: one row per
2.5 ms step, the axle in the map, attitude, rim speeds, slip flags, bumper
travel, floor sensors, the links touching the trim layer with a positive
impulse, the IMU's vertical acceleration, wheel and castor loads.

A route may also command one wheel at a time (a firmware's stall command,
say): `NAME W H CELL X Y YAW SECONDS LEFT RIGHT [SECONDS LEFT RIGHT …]`, the
rim speeds of each wheel per segment. Such a route also writes
`NAME-LABEL-contacts.csv`, ten times a second each robot part's contacts off
the level floor (force, normal and point in the map).

```sh
SWEEPERSIM_PROBE=/path/to/probe cargo test --release -p sim-core --lib mesh_probe -- --ignored --nocapture
```

`surface_probe` reads `grid` (raw, no newline), `surface.xml` and `routes`
(`NAME W H CELL X Y YAW SECONDS AX AY BX BY`, the last four a stair edge) and
writes `NAME-false.csv` and `NAME-true.csv`, without and with the surface,
one row per 50 Hz IMU sample.
