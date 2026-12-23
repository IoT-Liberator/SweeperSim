# Shared Mechanics meshes, version 1

Each numbered directory contains a robot and its station in the neutral pose. The source of geometry is the Mac preview's SceneKit hierarchy, using the public SDFs in `robots/`. The meshes do not participate in simulation.

| ID | Model | Vertices | Triangles | Parts | Materials | PNGs |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 1 | Roborock S50 | 188652 | 183235 | 65 | 33 | 2 |
| 2 | Roborock S6 Pure | 229882 | 264800 | 66 | 38 | 3 |
| 4 | Xiaomi MJSTG1 | 209838 | 248998 | 57 | 19 | 2 |

## Rebuild and verify

Run both commands from the project root. Exporting requires macOS with the Swift compiler, SceneKit and AppKit. The shared Rust validator runs on all supported desktop platforms.

```sh
bash tools/export-mechanics.sh
cargo run --release --locked --manifest-path Desktop.Shared/Cargo.toml --bin scene-check
```

To compare without overwriting the checked-in assets, pass a fresh output directory to the export script and append `-- /path/to/that/directory` to the Cargo command. The compiler builds a temporary command-line tool in `.work`. It reads only the frame declaration from the physics interface and constructs the scene without opening a window. The script selects a nonexistent label file in its own temporary directory. The S50 uses its generic, geometry-based label. Mesh text and shapes are tessellated by SceneKit. Font or framework changes between macOS versions can change the tessellation and PNGs. For cross-platform comparison use the same generated files.

The exporter tests every vertex after moving all joints together. It compares the position computed using the exported neutral pivot with the result from the live SceneKit hierarchy, leaving the station fixed. The Rust checker independently validates pivots against SDF poses, vertex and material fields, all triangle indices and winding, PNG chunks and texture references. It accepts a direct path to the scene directory.

## File layout

- `scene.json` contains numeric `id`, `version`, `vertexCount`, `indexCount`, `parts`, `materials` and `pivots`.
- `mesh.bin` has no header. Read `vertexCount` little-endian records of eight float32 values each, in order x, y, z, nx, ny, nz, u, v. The remaining `indexCount` little-endian uint32 values are zero-based global vertex indices. Each triple is a counterclockwise triangle seen from the outside. Degenerate triangles are skipped.
- Each part assigns a named `bone` and zero-based `material` to a range of indices. `firstIndex` counts indices from the beginning of the index array. Its byte position is `32 * vertexCount + 4 * firstIndex`. Draw `indexCount` indices from there.
- Each material contains sRGB `color` (RGBA), `emission` (RGB), `metalness`, `roughness` and a relative PNG file name in `texture` or an explicit null. All values are normalized. Use top-left UV origin, clamp to edge and multiply the sampled color by the material color. The S50 lid UVs reach slightly beyond the edge. For transparent surfaces preserve alpha and draw after opaque surfaces.
- Source Blinn materials use a roughness estimate of one minus shininess and zero metalness. Camera, light rig, dynamic lamp effects, studio reflections and floor shadows are renderer-specific. Text, logos and extrusions are part of the actual geometry or diffuse textures.

## Pose contract

Use right-handed coordinates in millimetres, with +X forward, +Y left and +Z up. Each pivot is an absolute [x,y,z] point in the neutral pose. Apply deltas as in `Desktop.Shared/src/assets.rs`. To rotate around pivot c, use c + R(p − c). Rotate normals without translation.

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
