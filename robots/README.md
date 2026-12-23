# Robots

One directory per robot, holding everything about it:

```text
robots/NAME/
  robot.sdf     description: links, joints, motors, sensors and, in sim: elements, the rest
  dock.sdf      description of the station, for robots that have one (today only s50)
  robot/        mesh of the robot: scene.json, mesh.bin, diffuse-N.png
  dock/         mesh of the station, in the same format
```

| Directory | ID | Built-in name | Model |
| --- | ---: | --- | --- |
| `s50` | 1 | `roborock_s50` | Roborock S50 |
| `s6-pure` | 2 | `roborock_s6_pure` | Roborock S6 Pure |
| `mjstg1` | 4 | `xiaomi_mijia_g1_mjstg1` | Xiaomi Mijia G1 (MJSTG1) |

The directory name is only a path. `--robot`, the C interfaces, recordings and the MCP server use the built-in name or the ID. ID 3 is reserved in the code for a robot that has no directory here.

The S6 Pure and the MJSTG1 have a station mesh, drawn beside them in Mechanics, but no `dock.sdf`: nothing simulates their stations.

## Adding a robot

The robot lists are repeated in several places. To add one, go through all of them. `NAME` is the directory, `name` the SDF model name.

The directory:

1. `robots/NAME/robot.sdf`, with `<model name="name">`. `--robot robots/NAME/robot.sdf` already loads it, without any code change. See `crates/sim-core/src/robot/mod.rs` for what is read.

Engine (`crates/sim-core/src`), to make it built in:

2. `robot/selection.rs`: the `BUILT_INS` table and its length, the `RULE` text, and in the tests `MODELS`, `BUILT_INS.len()` and the expected error message.
3. `crates/sweepersim-sil/src/sil_contract.rs`: a new number in `model_id`. Never reuse one. Record it in the comment of `observe/physics_history.rs` and in `docs/firmware-interface.md`.
4. `abi/view/mod.rs`: the `brush` table, its index and the `matches!(model, 1 | 2 | 4)` guard beside it.
5. `abi/view/rig.rs`: the accepted ID range and the lamp that model 4 does not have.
6. `bin/sweepersim/mcp/adapter.rs`: `MODELS`. `bin/sweepersim/mcp/library.rs`: a `resource!` entry in `RESOURCES`. `bin/sweepersim/main.rs`: the help text.
7. Tests that embed every description: `MODELS` in `physics/dynamics/tests.rs` and `sensors/imu/tests.rs`, the lists in `physics/tests/default_scene.rs` and `host/tests.rs`.

Mac app (`gui/SwiftUI`):

8. `mechanics/MechanicsModel.swift`: the case, its directory in `file`, the SDF name in `MechanicsRig` and the `install` switch.
9. A new `mechanics/NAMEModel.swift` with the robot's shape and its station.
10. `mechanics/MechanicsStage.swift`: the station switch and the framing. `mechanics/MechanicsScreen.swift`: the title and the brush labels.
11. `scene/IdealScan.swift`: the name in `modelURL`. `scene/BrushLayer.swift`: the number of side brushes.

GTK4 and WinUI 3:

12. `gui/shared/src/assets.rs`: `NAMES`, `FILES` (indexed by ID), the accepted IDs in `Model::read` and the side-brush element name. `model.rs`: camera framing. `scene_check.rs`: texture sizes.
13. `gui/GTK4/src/main.rs`: the model choice (and the row limit in `probe.rs`). `gui/GTK4/src/render.rs` and `gui/WinUI3/src/stage.rs`, `panels.rs`: the ID range. `gui/WinUI3/src/shell.xaml`: the combo box item, and the probe in `main.rs`.

Meshes, checks and packages:

14. `tools/build/export-mechanics.sh`: the new Swift file. Then export, as described below.
15. `tools/test-desktop.sh`: the new Swift file. `tools/check/MechanicsChecks.swift`: the robot's figures. `tools/check/test_mechanics_scene.py`: `MODELS`.
16. `tools/package/stage-linux.sh` and `tools/package/installer/Stage-Rust.ps1` and `Build-Msi.ps1`: their robot lists. `tools/build-desktop.sh` takes every `robots/*/*.sdf` by itself.
17. `README.md`: the robot table. `docs/mcp.md` and `docs/firmware-interface.md`: the built-in names. This table.

The Mac run window simulates only the S50 (`RobotProfile` in `gui/SwiftUI/session/LinuxPanel.swift`); a second simulated robot there is more than an entry in a list.

## Meshes, version 1

`robot/` and `dock/` hold the two halves of one export, both in the neutral pose. The source of geometry is the Mac preview's SceneKit hierarchy, using the descriptions beside them. The meshes do not participate in simulation.

| Directory | Vertices | Triangles | Parts | Materials | PNGs |
| --- | ---: | ---: | ---: | ---: | ---: |
| `s50/robot` | 164088 | 145293 | 59 | 28 | 1 |
| `s50/dock` | 24564 | 37942 | 6 | 6 | 1 |
| `s6-pure/robot` | 204614 | 225858 | 58 | 30 | 2 |
| `s6-pure/dock` | 25268 | 38942 | 8 | 8 | 1 |
| `mjstg1/robot` | 182996 | 207252 | 49 | 18 | 1 |
| `mjstg1/dock` | 26842 | 41746 | 8 | 8 | 1 |

## Rebuild and verify

Run both commands from the project root. Exporting requires macOS with the Swift compiler, SceneKit and AppKit. The shared Rust validator runs on all supported desktop platforms.

```sh
bash tools/build/export-mechanics.sh
cargo run --release --locked --manifest-path gui/shared/Cargo.toml --bin scene-check
```

To compare without overwriting the checked-in assets, pass a fresh output directory to the export script and append `-- /path/to/that/directory` to the Cargo command (the directory then needs each robot's `robot.sdf` copied into it). The compiler builds a temporary command-line tool in `.work`. It reads only the frame declaration from the physics interface and constructs the scene without opening a window. The script selects a nonexistent label file in its own temporary directory. The S50 uses its generic, geometry-based label. Mesh text and shapes are tessellated by SceneKit. Font or framework changes between macOS versions can change the tessellation and PNGs. For cross-platform comparison use the same generated files.

The exporter tests every vertex after moving all joints together. It compares the position computed using the exported neutral pivot with the result from the live SceneKit hierarchy, leaving the station fixed. The Rust checker independently validates pivots against SDF poses, vertex and material fields, all triangle indices and winding, PNG chunks and texture references. It accepts a direct path to a directory laid out like `robots/`.

## File layout

Each mesh directory numbers its vertices, materials and textures by itself. A reader loads `robot/`, adds `dock/` if it exists and keeps the parts in the order of their bone names (`gui/shared/src/assets.rs`).

- `scene.json` contains numeric `id`, `version`, `vertexCount`, `indexCount`, `parts`, `materials` and `pivots`.
- `mesh.bin` has no header. Read `vertexCount` little-endian records of eight float32 values each, in order x, y, z, nx, ny, nz, u, v. The remaining `indexCount` little-endian uint32 values are zero-based global vertex indices. Each triple is a counterclockwise triangle seen from the outside. Degenerate triangles are skipped.
- Each part assigns a named `bone` and zero-based `material` to a range of indices. `firstIndex` counts indices from the beginning of the index array. Its byte position is `32 * vertexCount + 4 * firstIndex`. Draw `indexCount` indices from there.
- Each material contains sRGB `color` (RGBA), `emission` (RGB), `metalness`, `roughness` and a relative PNG file name in `texture` or an explicit null. All values are normalized. Use top-left UV origin, clamp to edge and multiply the sampled color by the material color. The S50 lid UVs reach slightly beyond the edge. For transparent surfaces preserve alpha and draw after opaque surfaces.
- Source Blinn materials use a roughness estimate of one minus shininess and zero metalness. Camera, light rig, dynamic lamp effects, studio reflections and floor shadows are renderer-specific. Text, logos and extrusions are part of the actual geometry or diffuse textures.

## Pose contract

Use right-handed coordinates in millimetres, with +X forward, +Y left and +Z up. Each pivot is an absolute [x,y,z] point in the neutral pose. Apply deltas as in `gui/shared/src/assets.rs`. To rotate around pivot c, use c + R(p − c). Rotate normals without translation.

| Bone | Transform before applying the robot's body pose |
| --- | --- |
| Case | No additional transform |
| Bumper, Cap | Translate along +X and +Z respectively by signed travel in mm |
| ArmL, ArmR | Translate along +Z by the respective suspension travel |
| Left, Right | Spin around +Y at the matching wheel pivot, then apply its arm travel |
| Fork | Swivel around +Z at Fork |
| Roller | Spin around +Y at Roller, then apply the Fork swivel |
| Main | Spin around +Y at Main |
| SideA, SideB | Spin around +Z at that hub. Negate the angle when its pivot has positive Y |
| Scanner, Beam | Rotate around +Z at Scanner. Show Beam only in the live spinning state |
| Dock | Independent station frame, apply only the renderer's station placement |

The robot body rolls around X, then pitches around Y, then takes its display position. Multiply travel in metres by 1000 once. Brush angles are motor-on seconds times RPM times π/30 radians, using the respective SDF speeds. SideB exists only for model 4, whose SideA is on the left. Cap, Scanner and Beam exist only for models 1–3. Dock geometry already includes the local centring of the Mac stage, including the S50's 13 mm offset. Apply the display yaw and paired layout once.
