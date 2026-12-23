# Common Mechanics pose

The runtime computes robot articulation in
[rig.rs](../crates/sim-core/src/abi/view/rig.rs). Platform presenters still own
the camera, model selection, dock placement, visibility, materials and
lighting. No board, worker or simulation handle is required for this call.

Include [view.h](../crates/sim-core/src/abi/view/view.h) for the existing
232-byte physics row and the additive pose declaration in
[view-rig.h](../crates/sim-core/src/abi/view/view-rig.h). Use the portable
[mesh description](../robots/README.md) for neutral vertices and
pivots. Swift reads equivalent neutral coordinates from its SceneKit nodes.

## Calling the function

Provide a model ID in 1 through 4, a physics row and a live flag of 0 or 1.
For a preview without a run, start with a zeroed row, set abi to 1, size
to 232 and model to the selected ID. Pass the nominal main and side brush
speeds in RPM and their independent, cumulative active times in seconds.
Use nonnegative values. The native view's brush time supplies both on the
current shared cleaning signal. A paused or stopped view keeps those times.

Pass the pivot coordinates as 54 packed floats and reserve 18 matrices of
16 floats each. The capacity argument counts matrices. Use the order below,
including empty slots, and zero-fill pivots absent from the model.

    Case Bumper Cap Scanner Beam Left Right Fork Roller Main SideA SideB
    Dock Ground StationGround Indicator ArmL ArmR

Return 1 shows the beam and indicator, 0 hides them and −1 leaves the entire
output untouched. A null sample or another robot's sample resets all slots
to identity. Valid calls write exactly 18 matrices. Input pointers are
borrowed for this call. Keep all buffers separate.

## Rendering

Multiply each neutral position by its bone matrix, followed by the stand and
camera transforms. The matrices already combine parent movement, so a roller
vertex only receives Roller. Rotate normals without translation. Matrices
are column-major for column vectors. The same bytes describe row-major
matrices for row vectors in System.Numerics. Translation occupies floats
12 to 14 in millimetres. Swift scales only this column to metres. It sets
parent nodes before deriving children's local transforms in the scene graph.
No further brush spin, wheel rotation or chassis tilt should be applied.

## App and engine versions

The Mac app always loads the view functions from its packaged
`Frameworks/libsweepersim_engine.dylib`. A session may use an older engine for
its existing physics and truth readers. The app forwards those samples to
one native view per session, including for the standalone bench. The
session's engine continues to provide live deformable-body triangles and
preview geometry. Shell controls, the camera, shader setup and floor tiles
remain display responsibilities.

The native view owns retention, cursor and range selection, map alignment,
grid decoding, route assembly, brush motion time and 3D coverage. Feed
the AP lines to `clock_line` in arrival order, including each map line
before `map_line`. The fitted lag is applied once in the Rust map code.
Feed `observe_3d` with MCU timestamps in seconds. The two clocks can have
different epochs.

Only the test and export targets compile the independent Swift reference
calculations in `gui/SwiftUI/Tests/*Reference.swift`. The app has no Swift implementation
to substitute for missing native view symbols. A static hierarchy without
a runtime is reserved for the exporter and offscreen comparisons.

## Static LiDAR comparison

Call `sweepersim_native_view_scan_v1` on a background thread with the plan's
`mesh1` file, original grid and nominal scanner height in metres from the
robot SDF. No session or mutable view handle is needed. Initialize
`SweeperSimViewScanV1.size` first. A null buffer and zero capacity return the cell
count and dimensions without reading the file. Allocate that many bytes
and make the second call to project the geometry once. A negative result
indicates failure.

Rows start at the bottom of the map. Cells are 50 mm squares. A wall (1)
intersects the plane within 30 mm above or below the nominal beam. A free
cell (2) requires a surface under its centre. Heights copied from the nearest
floor can locate walls in a void while leaving other cells unknown (0). The Mac
presenter caches one task per loaded plan and discards it with the plan.
The result is a visual reference only and never enters the sensor stream.

## Checks

Run the Rust API tests with the normal dependency cache.

    cargo test --offline --locked --release -p sim-core --test view_rig

The Mac session checks compare an articulated and a neutral pose, including
the moving brushes, for the three models and their stations. They compare
the shared and original SceneKit node transforms in robot and paired views.
The same tests exercise the history ring, the native map fit, 3D sweeps and
synthetic TLM2 in one-byte fragments. They do not compare rendered pixels.
