# Scene files

A scene is one JSON file: an occupancy grid, a few poses and, optionally, the
names of geometry files. How the engine treats the geometry is in
[physics-models.md](physics-models.md).

All coordinates are map metres: origin at the grid's lower left corner, +X
right, +Y up, +Z up. Angles are in radians, counter-clockwise about +Z.

## Scene JSON

Only the grid (`width`, `height`, `cell`, `grid`) is required.

| Member | Meaning | Read by |
|---|---|---|
| `version` | the [version](#versions) of this format, a whole number: 1. 1 if absent | engine |
| `width`, `height` | cells across and up | engine, apps |
| `cell` | cell size, m | engine, apps |
| `grid` | one character per cell, rows bottom-up: `#` wall, `?` unknown, `.` floor, `A`–`J` floor of a segment | engine, apps |
| `dockApproach` | `[x, y, yaw]`, where a run starts; `[0, 0, 0]` if absent | engine, apps |
| `dock` | `[x, y, yaw]` of the charging dock. Without `dockFile` it is only a marker | engine, apps |
| `dockFile` | [dock description](#dock-description). Requires `dock` | engine |
| `drop` | step edge `[ax, ay, bx, by]`: no floor for 0.30 m to the right of A→B. Ignored with a mesh | engine, Mac app |
| `magneticFieldUt` | `[x, y, z]`, uniform magnetic field in µT for the emulated compass. A run option overrides it. Default `[20, 0, -44]`, not measured | engine |
| `mesh` | [static mesh](#static-mesh) | engine, apps |
| `surface` | [floor relief and regions](#surface-xml) | engine |
| `soft` | [soft bodies](#soft-body-xml) | engine, apps |
| `view` | what the apps draw for the mesh: a [display file](#display-file), or a [drawing](#drawing); `<mesh>.view` if absent | apps |
| `name` | name shown in the apps; else the file name | apps |
| `description` | one sentence on a [packaged scene](#packaged-scenes), for the MCP server; else its name | MCP server |
| `segments` | rooms: `id`, `name`, `x`, `y` | apps |
| `start` | `[x, y, yaw]`, where the [MCU bench](user-guide.md#mcu-bench) of the Mac app places the robot; else `dockApproach`, else the middle of the grid | Mac app |
| `comment` | a note for whoever reads the file | nobody |

`start` and `dockApproach` are not two names for one thing. `dockApproach` is
where a run starts, in the engine and in every app. `start` moves only the
Mac app's MCU bench, for a scene that wants the bench elsewhere.

### Versions

A scene without `version` is version 1. This program reads version 1 and
refuses a newer one, saying which it reads. The number goes up only when a file
could be read wrongly by an older program: a member that changes its meaning,
unit or default, or a new one that the run is wrong without. A new member that
may be left unread does not make a new version.

A member that the table does not list is not an error, since the files of
others may carry their own. A run says once which members nothing reads, so
that a misspelt name does not pass in silence: in the app's engine lines and
on the standard error of a headless run.

Paths are absolute or relative to the scene file's directory.
[scenes/dock-room.json](../scenes/dock-room.json) is a small grid scene with a
dock. The scene file may be at most 16 MiB.

## Command form

The engine receives a scene as one line. `--scene FILE` also accepts a file
that holds this line instead of JSON.

```
lidar W H CELL X Y YAW GRID [AX AY BX BY] [mesh=PATH] [surface=PATH] [soft=PATH] [dock=X,Y,YAW,PATH] [magneticFieldUt=X,Y,Z]
```

`X Y YAW` is the start pose. The named words come in any order, each at most
once. In `PATH`, every byte outside `A–Z a–z 0–9 - . _ ~ / : @ + ,` is written
`%XX` (a space is `%20`). Relative paths in a file are relative to that file; in
a line sent directly they are relative to the working directory.

The engine reads the files when it attaches the scene. A load error names the
file and the reason.

## Static mesh

Text, at most 256 MiB:

```
mesh1 W H CELL GRID
N_floor
x0 y0 z0 x1 y1 z1 x2 y2 z2
...
N_obstacles
...
N_trim
...
```

- The first line must match the scene's grid exactly. `CELL` is written in its
  shortest form (`0.05`, not `0.050`).
- Each layer is a triangle count, then one triangle per line as nine finite
  numbers. A layer may be empty (`0`), except the floor. Nothing follows the
  trim layer.
- Wind triangles counter-clockwise seen from outside. Contacts from behind a
  face are discarded; rays hit both sides.
- z = 0 is the floor under the robot's start position. There must be floor
  there.
- Trim acts like the obstacle layer. It is separate so that its contacts can be
  told apart.

## Display file

What the apps draw for a mesh. The engine never reads it.

```json
{"grid": "...", "groups": {"16777215": [x0, y0, z0, x1, y1, z1, x2, y2, z2]}}
```

`grid` must equal the scene's grid. Each group is a flat list of triangle
corners, keyed by a decimal RGB colour. Its heights may differ from the mesh,
for example to cut walls down.

## Drawing

In place of a display file, `view` may name a drawing in the mesh format of the
robots ([robots/README.md](../robots/README.md#meshes-version-1)): the directory
that holds `scene.json`, `mesh.bin` and the textures, or that `scene.json`. So
`"view": "drawing"` beside the scene file. One reader serves robots and scenes,
with the same limits and errors.

What differs from a robot's mesh:

- Vertices are map metres, not millimetres. z = 0 is the floor.
- `id` is 0. A scene does not move: every part is on the bone `Case`, and
  `pivots` is `{"Case": [0, 0, 0]}`. No part has `with` or `without`.
- Faces turned away from the camera are not drawn. The camera looks from above,
  straight down or at a slant. Give a wall that stands 2.4 m high as one face
  turned into the room, and the walls in front of the room do not hide it; or cut
  solid walls down. A pane needs a face for each side.
- A material whose `color` has an alpha below 1 is seen through: it is drawn
  after everything solid and hides nothing. A texture's own transparency does
  not make its material one of these.
- The macOS app shows a textured material's texture as it is; the others also
  multiply it by `color`. Give a textured material the colour white.

The drawing has no `grid`: it is only a picture, which the scene names itself.
The mesh that physics and sensors use keeps its check.

## Packaged scenes

[scenes/packaged.txt](../scenes/packaged.txt) lists the scenes that come with the
apps and the MCP server, one scene file per line relative to `scenes/`; the first
is the default. A scene in a folder of its own is packaged with everything in
that folder, one directly in `scenes/` with its file alone. A packaged scene has
a `name`, which is its title in the apps, and a `dockApproach`; the files that
its `mesh`, `surface` and `soft` name lie beside it. To add a scene, put its
files in place, add its line and build.

## Surface XML

```xml
<surface width="80" height="80" cell=".05">
  <tiles zones="AB" x="0" y="0" dx=".4" dy=".2" stagger=".5" depth=".00005" span=".016"/>
  <drain x="1" y="1" drop=".02" polygon="0 0 2 0 2 2 0 2"/>
  <rug x="2.5" y="2" width="1" height="1" rise=".006" edge=".03" texture=".001"/>
  <region surface="low_pile_carpet" x="2.5" y="2" width="1" height="1"/>
</surface>
```

`width`, `height` and `cell` must equal the scene's. They do not identify the
grid: use a surface file with its own scene only. Lengths are metres.

Floor relief (height changes the wheels feel):

| Element | Attributes |
|---|---|
| `tiles` | `zones`: segment letters that get this tile pattern. `x`, `y`: lattice origin. `dx`, `dy`: tile size. `stagger`: shift of every other row, as a fraction of `dx`. `depth`, `span`: depth and width of a joint as the tyre feels it |
| `drain` | `x`, `y`: drain point. `drop`: depth there. `polygon`: one convex counter-clockwise outline around it, at floor level. One per file |
| `rug` | rectangle `x`, `y` (lower left), `width`, `height`. `rise`: loaded height. `edge`: width of the inward ramp. `texture`: amplitude of the pile. One per file: a second one replaces the first |

Solids, for grid scenes only:

```xml
<platform x="1" y="0" width="2" height="2" rise=".010"/>
<skirting x="1" y="0" x2="1" y2="2" width=".012" height=".06" friction=".4"/>
<threshold high="right" x="1" y="2" x2="3" y2="2" width=".045" bevel=".015" height=".010" friction=".28"/>
```

| Element | Meaning |
|---|---|
| `platform` | a raised floor rectangle. Overlaps take the higher level; rugs and skirting sit on top. Put its steps inside walls or under a ramp |
| `skirting` | a box along the centre line (`x`, `y`)–(`x2`, `y2`). The bumper, the wall-follow sensor and the start check meet it; the LiDAR does not |
| `threshold` | a trapezoid strip with a flat crown; `bevel` is the horizontal run of a slope, less than half of `width`. With `high="right"` only the left side (seen from the first point to the second) slopes, and the right side is vertical, to meet a platform. Floor sensors see it; the LiDAR and the wall-follow sensor do not |

Glass, over a grid or a mesh:

```xml
<glass x="1" y="2" x2="2" y2="2" bottom="0" height="1.9" width=".008"/>
```

A pane on the centre line (`x`, `y`)–(`x2`, `y2`): its lower edge `bottom` (0 or
more) and its `height` in metres above the floor, `width` its thickness. These
seven attributes are required, and on a platform the pane stands on it.
`extinction` (0 or more, per metre) is the light the glass takes up or scatters
beside what its faces reflect: little for low-iron glass, more for tinted.
Without the attribute it is 30, as measured on one shower. The
bumper, the body and the start check meet it. The scanner sees through it,
in it and, close to head on, the pane itself ([physics](physics-models.md#glass)).
The wall-follow sensor and the dock's infrared pass through it.

A mesh or grid must not hold the pane as well: leave it out of the mesh's
obstacle layer and out of the grid, or the scanner finds a wall there.

Finishes, over a grid or a mesh:

```xml
<finish name="black_gloss" x="1" y="2" x2="1.2" y2="2" width=".2" bottom="0" height=".3"/>
```

A finish says what a thing is made of where a scanner may see it differently:
every surface inside the box has it. The box is given as a pane of glass is:
its centre line (`x`, `y`)–(`x2`, `y2`), its `width`, its lower edge `bottom`
and its `height`, all required, and on a platform it stands on it. It is no
solid: the thing itself is in the mesh or the grid. Draw it a little larger
than the thing, and clear of its neighbours. Where two boxes overlap, the
later one counts.

| `name` | For |
|---|---|
| `black_gloss` | glossy black, such as a bin |
| `black_matt` | matt black plastic, such as furniture legs |
| `black_window` | a dark window that light partly goes into |

Another name is an error. What a finish does is the robot's to say
([physics](physics-models.md#finishes)); a scanner without figures for it sees
any surface.

Floor regions (friction only, mesh scenes only):

- `region` has `surface`, the name of an entry in the robot's
  `sim:floor_friction`, and an outline: `x`, `y`, `width`, `height`, or
  `polygon` with at least three points.
- A floor triangle belongs to a region when all three corners, seen from above,
  are inside the outline or within 1 mm of it. Draw outlines along mesh edges. A
  triangle in two regions takes the later one.
- An unknown name, or a region that takes no triangle, is an error.

Over a mesh, `platform`, `skirting` and `threshold` are refused: put them in the
mesh. A rug or drain is also refused when it lies within 0.20 m plus the robot's
radius of a floor triangle that is not level.

## Soft body XML

```xml
<soft>
  <sack center="1.40 2 0.25" size="1 1 0.64" floor="0"/>
  <upholstery center="3.40 2 0.20" size="1.6 0.8 0.4" thickness="0.022"/>
</soft>
```

- `sack`: a movable bag (beanbag). An ellipsoid cut flat at map height `floor`,
  which must cross it and leave at least 0.01 m below its top. Put it on level
  floor: it slides, but does not roll, tip or fall.
- `upholstery`: a fixed padded box (sofa). `center` and `size` give its outside.
  The engine puts a solid core `thickness` inside the sides and top.

`center` and `size` (full lengths along the body's X, Y, Z) are required.
Values are SI, ranges inclusive:

| Attribute | Sack default | Upholstery default | Range |
|---|---|---|---|
| `center` | required | required | −1000 to 1000 |
| `size` | required | required | 0.05 to 5 |
| `yaw` | 0 | 0 | −2π to 2π |
| `floor` | 0 | — | −1000 to 1000 |
| `sink`, m | 0.036 | 0.006 | sack 0.01–0.15; upholstery 0.001–0.1, below `thickness` |
| `rim_sink`, m | 0.055 | — | 0.01 to 0.15 |
| `retained` | 0.32 | — | 0.01 to 0.9 |
| `recovery`, s | 3.5 | 0.09 | 0.01 to 600 |
| `mass`, kg | 4 | — | 0.25 to 100 |
| `pull`, N | 13 | — | 0.1 to 1000 |
| `thickness`, m | — | 0.022 | 0.002 to 0.2, below every half size |
| `damping`, s/m | 5 | 2 | 0.01 to 40 |
| `friction` | 0.30 | 0.25 | 0.01 to 2 |

The defaults are estimates, not measurements. Their meaning is in
[physics-models.md](physics-models.md#soft-bodies).

A file has at least one body, at most 1 MiB and at most 32,768 surface
triangles (a sack has 2,944, a box 3,904). Unknown elements and attributes are
errors. Bodies may touch. They may not overlap each other, grid walls, unknown
cells, the floor, surface solids or mesh triangles, or sit inside a closed mesh
solid. So leave rigid copies of the same furniture out of the mesh.

## Dock description

An SDF file with one `model`. The S50's is
[robots/s50/dock.sdf](../robots/s50/dock.sdf); its comments give the source of
each value. The dock's origin is the middle of its back edge at floor level, and
+X points into the room. A robot with a station of its own (`sim:station`,
the K10+) meets that one, in place of the file the scene names, and starts a
run seated on it unless the run says where it starts.

| Element | Content |
|---|---|
| `collision name="upright"`, `collision name="plate"`, any further `collision` | a `pose` and a `box` `size` each: the low base plate is `plate`; `upright` and every other one are the body |
| `sim:contacts` | `left`, `right`: spring contact positions at free height, `x y z` for a flat one (up) or `x y z yaw` for an upright one that faces that way; `size`: face, m; `travel`: stroke, m; `min_compression`, m; `min_overlap_m2` |
| `sim:supply` | volts and amperes |
| `sim:pilot` (optional) | pilot voltage, below the supply voltage, and start time in whole ms |
| `sim:beacon` | `timing_us`: bit cell, zero pulse, one pulse, and from one frame's start to the next; attribute `sends`, `in_turn` (the default) or `together`; `centre_overlap`, m (optional); emitters `inner_left`, `inner_right`, `outer_left`, `outer_right`, each with `code` (0–255), `position`, `yaw_rad`, `fov_rad`, `vertical_fov_rad`, `range` |

`timing_us` must satisfy zero < one < cell ≤ frame / 8, the frame being its
fourth figure.

## The default scene

[scenes/default](../scenes/default) is a whole ground floor, 14.85 × 12.75 m,
with nine rooms. It is not all one level: the sauna and its anteroom lie 7 cm
below the hall, two steps lead down to the garage, whose floor falls towards its
gate, and a stair to the basement leaves it. A robot cannot reach every room, or
come back from every place it can reach. The entrance door and the garage gate
are closed, the interior doors open.

| File | Content |
|---|---|
| `house.json` | the scene: grid, rooms, poses and the files below. A run starts seated on the S50 dock ([robots/s50/dock.sdf](../robots/s50/dock.sdf)) |
| `house.mesh` | floor and obstacles for physics and sensors; the trim layer is the angle profile under the first step of the stair |
| `surfaces.xml` | floor regions only (laminate, tile, carpet, concrete, metal door strips); no relief |
| `furniture.xml` | the beanbag (`sack`) and the sofa (`upholstery`) |
| `drawing/` | the textured drawing for the apps; walls and tall furniture are pressed down to see in |

The house is taken from a real one. The strip sizes, several heights and all
soft material values are estimates, not measurements.

The living-room rug is rigid and 7 mm thick, and its edge is a 14 mm ramp (an
estimate) in place of the pile and binding that yield on a real rug: a castor of
9 mm radius is held by a square edge of that height and cannot turn there.

## The bathroom

[scenes/bathroom](../scenes/bathroom) is a room of 3.3 × 1.5 m with a shower, a
tight and difficult place for a robot. It has no dock.

| File | Content |
|---|---|
| `bathroom.json` | the scene: grid, pose and the files below |
| `bathroom.mesh` | floor and obstacles, among them the shower's 7 mm sill and the cabinet's panel, with a 10 mm slot below it |
| `bathroom.xml` | tile joints, floor regions, the shower's two panes of [glass](physics-models.md#glass) and the [finishes](physics-models.md#finishes) of the black things |
| `drawing/` | the textured drawing for the apps; walls, glass and door are cut low to see in |

The room is taken from a real one. Its lengths were measured; the thickness of
the panel and the panes and the friction of the sill are estimates.
