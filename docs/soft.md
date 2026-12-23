# Soft furniture

A [scene](surface.md) can name one XML file of soft bodies with the
optional JSON string member `"soft": "furniture.xml"`. The path is relative
to the scene file or absolute. The equivalent command word is
`soft=furniture.xml`, with the same percent encoding and path rules as
`mesh`. The geometry works on grid floors and mesh floors, with or without
a surface file. Omit the old rigid and display copies of these objects.
Leave the floor and walls in place. A scene without this member uses the
original contact and scanner paths.

Here is a complete example for an open 5 by 4 metre grid.

```json
{"width":5,"height":4,"cell":1,"grid":"....................",
 "dockApproach":[0.45,2,0],"soft":"furniture.xml"}
```

```xml
<soft>
  <sack center="1.40 2 0.25" size="1 1 0.64" floor="0" yaw="0"
        mass="4" pull="13" sink="0.036" rim_sink="0.055"
        retained="0.32" recovery="3.5" damping="5" friction="0.30"/>
  <upholstery center="3.40 2 0.20" size="1.6 0.8 0.4" yaw="0"
              thickness="0.022" sink="0.006" recovery="0.09"
              damping="2" friction="0.25"/>
</soft>
```

## Shape and placement

Both elements require `center` and `size`, each three space-separated
numbers in map metres. Size means full lengths along the local X, Y and Z
axes. Yaw is a counterclockwise rotation about +Z in radians, default zero.
The rest pose is the initial placement. A full reset restores it. A board
restart that keeps the world preserves the current pose and dents.

* `sack` cuts an ellipsoid flat at the absolute map height `floor` (default
  zero). Put the cut where the object sits on the floor, from the bottom
  of the ellipsoid to at least 10 mm below its top. Lowering the centre
  increases the footprint until the cut reaches the equator. Equal axes
  give a ball. A smaller vertical axis gives a flattened cushion. The mass
  moves in the horizontal plane at that level, with no rolling or tipping.
  Use a level support area. The sack does not follow stairs or fall off a ledge.
* `upholstery` gives the **outside** of a fixed padded box. The engine
  supplies its solid frame, inset by `thickness` on all four sides and on
  top, flush at the base. Place its centre half a height above the floor.
  The layer must be thinner than every half size and thicker than `sink`.
  Use the depth of wood behind the base rail at bumper height. This
  simplified rail has the same foam on the side and end. Multiple boxes
  can describe sections with different padding.

## Accepted input

A named file must contain at least one body. The engine and the preview
read up to 1 MiB of UTF-8 XML plus one byte to detect overflow. The load
error names the file and element. The ranges below are inclusive, in SI
units, and require finite numbers. They describe the supported scale of
this model. Coordinates and angles may be zero or negative.

| Attribute | Sack | Upholstery |
|---|---|---|
| `center`, m per axis | −1000 to 1000 | −1000 to 1000 |
| `size`, m per axis | 0.05 to 5 | 0.05 to 5 |
| `yaw`, rad | −2π to 2π | −2π to 2π |
| `floor`, m | −1000 to 1000, subject to the cut above | — |
| `sink`, m | 0.01 to 0.15 | 0.001 to 0.1, below `thickness` |
| `rim_sink`, m | 0.01 to 0.15 | — |
| `retained`, fraction | 0.01 to 0.9 | — |
| `recovery`, s | 0.01 to 600 | 0.01 to 600 |
| `mass`, kg | 0.25 to 100 | — |
| `pull`, N | 0.1 to 1000 | — |
| `thickness`, m | — | 0.002 to 0.2, below every half size |
| `damping`, s/m | 0.01 to 40 | 0.01 to 40 |
| `friction`, ratio | 0.01 to 2 | 0.01 to 2 |

The rest envelopes may touch. The loader rejects overlap with another
body, grid walls, unknown cells and the boundary frame, platform and strip
solids, or the supporting floor. For mesh scenes it checks the mesh in
place of the grid. All three layers are tested for triangles crossing the
body and for containment in closed, consistently wound components. An open
surface has no interior. Each test contracts the queried body by a fraction
of 10⁻⁸ about an interior point to allow roundoff at tangency. Wheel-scale
textures such as rug pile modify robot support contacts only. They are
assumed to flatten beneath furniture. The preview loads the furniture
file alone. The engine checks scene overlap when the scene attaches.

## Measuring the material

**All defaults and plausible ranges below are unmeasured engineering
estimates.** Use the accepted input ranges above when authoring XML.

| Attribute | Sack default (plausible range) | Upholstery default (plausible range) | Home measurement |
|---|---|---|---|
| `sink`, m | 0.036 (0.020–0.055) | 0.006 (0.003–0.010) | Depth at a steady 9.81 N with a flat 100 mm disc, perpendicular to a fresh central patch |
| `rim_sink`, m | 0.055 (0.040–0.085) | — | Repeat under the overhanging edge with the same disc and force |
| `retained`, fraction | 0.32 (0.15–0.55) | fixed at zero | Remaining depth after 60 s divided by maximum depth |
| `recovery`, s | 3.5 (1–10) | 0.09 (0.04–0.30) | Video time for the recoverable part of the dent to shrink to 37% |
| `mass`, kg | 4 (3–7) | fixed in space | Weigh the filled sack |
| `pull`, N | 13 (8–22) | fixed in space | Pull near the floor with a luggage scale until it starts to move |
| `thickness`, m | — | 0.022 (0.012–0.040) | Distance from fabric to wood on the low front and end rails |
| `damping`, s/m | 5 (3–8) | 2 (1–4) | At the same depth, divide the fractional extra pushing force by the approach speed in m/s |
| `friction`, ratio | 0.30 (0.20–0.50) | 0.25 (0.15–0.45) | Tangential pull on a plastic sample divided by its normal load, at steady sliding speed |

A 1 kg weight on the disc supplies the reference load on a horizontal
surface. For a vertical face use a spring scale or press through a scale
until it reads 1 kg. Bridge a straightedge over the unloaded area and
measure from that reference. Measure the front and end separately, away
from seams. A thumb contacts much less area, so a thumb reading alone
cannot be substituted for the disc reading. The model approximates each
independent patch as one disc. It does not integrate a measured pressure map.

## Contact model

Each 2.5 ms step queries the model's actual collision shapes against the
rest envelope in its current pose. The shell's front/rear split is the
one used by rigid contacts. For a contact depth d, local unloaded recess p,
reference sink s and permanent fraction r, define

```text
x = max(0, min(d, limit) - p) / (s (1 - r))
F0 = 9.80665 ((1 - b) x + b x³)
P  = share × F0
c  = min(damping × P, 1 / (dt × inverse_mass))
F  = max(0, P + c × closing_speed)
```

The force is in newtons, with positive speed for compression. It is
zero across a gap and cannot pull on separation. The sack uses b = 0.42
and blends s from the central to the rim value by the squared downward
component of the outward normal. Its depth limit is 48% of the smallest
semi-axis. Foam uses b = (s / thickness)² and the thickness as its limit.
Thus one reference load gives s on a fresh isolated patch. The tangent
stiffness at zero compression for the default foam is about 1.51 kN/m,
rising to 6.42 kN/m at the wood. The frame carries further load.

For a single centred contact on a fixed sample, the link mass m gives
an explicit damping update v′ = (1 − dt c / m) v. Limiting c to m / dt
keeps this factor in [0, 1]. The engine uses each actual link's mass
and the 2.5 ms step. It evaluates the inverse mass separately along the
unit normal for compression and the unit slip direction for friction.
For either direction u the calculation is

```text
a = 1 / m + (arm × u)ᵀ I⁻¹ (arm × u)
q = (u.x² + u.y²) / sack_mass    [zero for a fixed frame]
inverse_mass = contact_count_on_link × a + contact_count_on_sack × q
```

Here I is the link's world inertia about its centre of mass and the arm
extends from there to the contact point. A force on the cap's rim, for
example, has a longer lever arm along the vertical than along the radius.
Each link and sack divides its budget among all its simultaneous contacts,
including the packed bed and contacts with other furnishings on the same
link. By Cauchy–Schwarz, the squared relative speed along u divided by
this inverse mass is at most the sum of the two bodies' shares of twice
their kinetic energy. Summing over contacts bounds each damping update
separately for the current directions. Springs, constraints, motors and
coupling between directions also affect the resulting velocities.

The sack retains a fraction of peak compression in material coordinates.
The remaining displacement decays exponentially after unloading. Each
cloth sample tracks the unloaded recess so that a second push must reach
the recovering surface. A compact squared weight (1 − distance²/radius²)²
spreads displacement out to 180 mm on cloth and 115 mm on foam. A separate
radial load inside the sack's floor footprint models compaction of supported
fill, 9.80665 (depth / central sink)² N with the same damping. The loose
overhang can fold before that bed is reached. A smaller rigid plug inside
the bed supplies a final stop. No free-flying pellet masses are integrated.

Overlapping projections of links share normal load over a 100 mm patch,
with a 3 mm exponential depth scale favouring the deeper link. Tangential
traction is zero at rest and opposes slip otherwise. Its magnitude is
the slip speed times the smaller of `friction × F / (speed + 0.02)` and
`1 / (dt × inverse_mass)` in the slip direction. The 0.02 m/s scale is
unmeasured. At high load the limit prevents an isolated friction impulse
from reversing slow slip in one step. The Coulomb ceiling still applies.
Rapier applies the force and moment to the contacted link, including the
bumper, wheels, castor, chassis and turret. Switches still depend on joint
travel and bearing. The sack takes the opposite impulse. Floor friction
removes up to `pull × dt` of horizontal momentum, scaled by the remaining
fraction of its weight after vertical contact forces. A swept convex hull
arrests slide inelastically at the first wall, trim or other furnishing.
There is no transfer of momentum between two moving sacks.

The geometry is a reduced model. The pressure calculation uses an analytic
envelope and local recess, with one contact per link collider per load
path. Skin vertices inside a robot part drape to its exit along the inward
normal, without adding another spring. The field does not enforce constant
volume, model fabric tension or simulate individual beads. The fixed-step
model targets ordinary vacuum speeds, loads and furniture dimensions.
Arbitrarily stiff input or a teleport into a body has no stability guarantee.

## Scanner, viewer and cost

The laser casts against the moving triangulated skin, interpolating its
position and vertices between physics steps at each beam deadline. The
nearest return wins against the mesh or grid. At foam edges and corners
the adjacent faces share a vertex and its recovery state. Displacement
follows the bisector of the incident face normals. The wall-follow sensor sees
the same skin at step boundaries. The static comparison map is unchanged.

A sack has 2,944 triangles, a box 3,904. One file has space for 32,768
triangles across its elements. For B bodies, C robot colliders and V total
skin vertices, each step has at most 2BC convex contact queries, O(BC²)
load sharing, O(CV) sample work, and one sweep per moving sack against
each static obstacle collider and other body. Mesh queries use Parry's
triangle hierarchy and depend on the scene. Each beam tests the bounding
boxes then at most the file's triangle count. Storage does not grow with
simulation duration.

The app reads the rest shape before a run. On attachment it reuses that
preview if the XML and runtime files still have the same identities and
modification times. Otherwise the session's runtime reloads the preview.
The app then uses the latest live copy.
The versioned functions `sweepersim_native_soft_preview_v1` and
`sweepersim_native_soft_v1` return ten Float32 values per triangle, kind (1 sack,
2 upholstery) followed by three XYZ points in map metres. Supply an
aligned Float32 buffer. A negative result invalidates the entire copy.
−2 means insufficient space or a capacity above 32,768 triangles.
−1 indicates an unavailable frame, null or misaligned output, file
error or panic. The preview reports file errors through an optional
UTF-8 callback. See `abi/native/` for the ABI.

At 50 virtual Hz the writer stores a complete frame in an atomic slot
per source, also replacing the snapshot on a scene change. Readers
take a copy or discard it on a race. Neither
their presence nor their speed affects the physics.
