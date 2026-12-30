# Add a scene

From nothing to a room of your own on the screen. A scene is one JSON file; [scene files](scene-format.md) is the reference for everything in it. All lengths are metres.

The finished room of the first three steps is [`examples/own-room/room.json`](../examples/own-room/room.json).

## 1. Draw the room

A room is a grid of square cells. Draw it in a text file, `room.txt`, one character for each cell: `#` is a wall, `.` is floor. Here a cell is 0.25 m, so 16 by 12 cells are 4 by 3 m, with a short wall at the left and a cabinet at the right.

```
################
#..............#
#..............#
#..........###.#
#..........###.#
#..............#
#..............#
#.....#........#
#.....#........#
#.....#........#
#..............#
################
```

Close the room with walls all round, and keep every line the same length.

## 2. Write the scene file

The scene file holds the grid as one string, **bottom row first**. This prints it from your drawing:

```sh
tail -r room.txt | tr -d '\n'   # macOS
tac room.txt | tr -d '\n'       # Linux
```

```powershell
$rows = Get-Content room.txt; [array]::Reverse($rows); -join $rows   # Windows
```

Put it into `room.json`:

```json
{
  "version": 1,
  "name": "My room",
  "width": 16,
  "height": 12,
  "cell": 0.25,
  "grid": "#################..............##.....#........##.....#........##.....#........##..............##..............##..........###.##..........###.##..............##..............#################",
  "dockApproach": [2.25, 1.0, 0],
  "segments": [{"id": 1, "name": "Study", "x": 2.0, "y": 2.4}]
}
```

- `width` and `height` count cells; the grid has `width` × `height` characters.
- `dockApproach` is where the robot starts: x, y and its heading in radians. The origin is the lower left corner of the drawing, x goes right, y goes up, and heading 0 faces right. Choose a place on the floor with room for a robot of about 35 cm.
- `segments` names rooms for the apps. It does not change the simulation.

## 3. Run it

First without a window, which reads the scene with the engine's own reader and reports what is wrong with it. From the repository root, build the simulator and the [smallest example firmware](../examples/README.md) as that page shows, set `fw` to the library, and run:

```sh
target/release/sweepersim run --scene examples/own-room/room.json \
  --processor "all=library:$fw" --for 30s --press-start-at 200ms --output room.ndjson
```

Put your own file after `--scene`. The robot drives ahead, meets the right wall after some 18 s and backs off; `room.ndjson` then has `"sensor":"bumper.left"` records. A wrong file ends the run with the reason, such as `LiDAR grid dimensions do not match its cell count`.

To see it, open the file in an app: **File > Open Scene…** on macOS, or **Session settings** and a scene file of your own on Windows and Linux ([session settings](user-guide.md#session-settings)). On Linux, `sweepersim-gtk --scene room.json` does the same. Start the session and press **A · Start / Clean**.

## Add more

Paths in a scene file are relative to the folder of the scene file. After each change, run step 3 again.

**Furniture.** Anything solid from the floor up is `#` cells, as the cabinet is. For a sofa or a beanbag that gives way, add `"soft": "furniture.xml"` and write that file beside the scene:

```xml
<soft>
  <upholstery center="2.3 2.35 0.20" size="0.8 0.5 0.4"/>
</soft>
```

`center` is the middle of the body, `size` its full length along x, y and z. See [soft bodies](scene-format.md#soft-body-xml).

**Floors.** For a rug, tiles, a sill or glass, add `"surface": "surfaces.xml"`. Its `width`, `height` and `cell` are those of the scene:

```xml
<surface width="16" height="12" cell="0.25">
  <rug x="2.0" y="1.9" width="0.7" height="0.6" rise="0.006" edge="0.03" texture="0.001"/>
</surface>
```

See [surfaces](scene-format.md#surface-xml).

**A charging station.** A station stands at `dock`, x, y and heading, with its back to a wall and its front into the room. `dockFile` names its description; without it the place is only marked. For a scene in `examples/own-room/`, the S50's station against the left wall is:

```json
"dock": [0.25, 1.0, 0],
"dockFile": "../../robots/s50/dock.sdf",
```

A robot with a station of its own, the K10+, uses that one at the same place and [starts seated on it](scene-format.md#dock-description).

**A mesh.** A grid has walls of one height and a flat floor. For slopes, steps or a table to drive under, give the floor and the obstacles as triangles with `"mesh": "room.mesh"`. The mesh then replaces the grid for physics and sensors, so it must hold the walls too. Its first line repeats `width`, `height`, `cell` and `grid`. This one has a floor and only the right wall:

```
mesh1 16 12 0.25 <the grid string>
2
0.25 0.25 0  3.75 0.25 0  3.75 2.75 0
0.25 0.25 0  3.75 2.75 0  0.25 2.75 0
2
3.75 0.25 0  3.75 2.75 0.3  3.75 0.25 0.3
3.75 0.25 0  3.75 2.75 0  3.75 2.75 0.3
0
```

A real one is written by a program or a 3D tool with a script. See [static mesh](scene-format.md#static-mesh), and [drawing](scene-format.md#drawing) for what the apps then show.

## Share it

To have a scene come with the apps, see [packaged scenes](scene-format.md#packaged-scenes). Publish only a place that you may show: a scene of your home is a map of your home.
