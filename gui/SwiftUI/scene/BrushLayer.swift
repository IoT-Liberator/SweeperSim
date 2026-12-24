// SPDX-License-Identifier: Apache-2.0
import SceneKit

/// The run owns coverage so that changing screens, hiding both layers or
/// stopping the run does not discard the floor. All scene edits stay on
/// the main actor. Only the small queue receives render-thread writes.
@MainActor final class BrushLayer {
  let root = SCNNode()
  var controls: BrushControls?
  let roller = BrushFloor(side: false), tips = BrushFloor(side: true)
  private(set) var samples = BrushSamples()
  var requested: Bool { shared?.view.command() ?? false }
  private var world: (UInt32, UInt32)?
  private var shared: SharedSweeps?

  func attach(_ view: NativeView?) {
    shared = view.flatMap { $0.hasBrushes ? SharedSweeps($0) : nil }
  }
  private var look: BrushFloor.Look?
  private var showMain = false, showSide = false

  init() {
    root.addChildNode(roller.root)
    root.addChildNode(tips.root)
  }

  func fit(_ sceneFile: SceneFile) {
    let size = SIMD2(Double(sceneFile.width), Double(sceneFile.height)) * sceneFile.cell
    let grid = sceneFile.mesh == nil ? Array(sceneFile.grid.utf8) : []
    for layer in [roller, tips] {
      layer.fit(size, grid: grid, columns: sceneFile.width, cell: sceneFile.cell)
    }
  }

  func clear() {
    samples = BrushSamples()
    world = nil
    shared?.view.request(false)
    clearFloor()
  }

  private func clearFloor() {
    shared?.clear()
    roller.clear()
    tips.clear()
  }

  func request(_ key: BrushRequest) {
    // A button has no exact physics timestamp. Never backfill the interval
    // containing a request or connect across a stop and restart.
    _ = samples.take()
    shared?.view.command(key.rawValue)
  }

  /// Drain after the physics history, using only matching worker, epoch
  /// and tick. The display, not the 5 Hz POSE text, supplies the path.
  func collect(_ physics: PhysicsHistory) {
    guard controls != nil, let shared, let last = physics.latest else { return }
    let batch = samples.take(through: last)
    let id = (last.run, last.epoch)
    if world.map({ $0 != id }) ?? true {
      world = id
      clearFloor()
    }
    guard requested else { return }
    for frame in batch.frames where (frame.run, frame.epoch) == id {
      shared.view.observe(frame)
    }
    shared.collect(self, through: last)
    if let look, showMain || showSide {
      SCNTransaction.begin()
      SCNTransaction.disableActions = true
      display(look, main: showMain, side: showSide)
      SCNTransaction.commit()
    }
  }

  func brushTimes(at frame: PhysicsV1) -> (main: Double, side: Double) {
    let seconds = shared?.view.brushSeconds(at: frame.ticks) ?? 0
    return (controls?.main == true ? seconds : 0, controls?.side == true ? seconds : 0)
  }

  /// Use the native motor-on clock for the UI's estimated-motion badge.
  func moving(at frame: PhysicsV1) -> Bool {
    guard requested, controls?.side == true, let shared, frame.ticks > 0 else { return false }
    return shared.view.brushSeconds(at: frame.ticks) > shared.view.brushSeconds(at: frame.ticks - 1)
  }

  func suspend() { look = nil }

  func display(_ new: BrushFloor.Look, main: Bool, side: Bool) {
    look = new
    showMain = main
    showSide = side
    roller.display(new, visible: main)
    tips.display(new, visible: side)
  }
}

/// Retain rasterized floor tiles when the native ring evicts older geometry.
/// A reset starts a new revision. A missing interval only breaks the join.
@MainActor private final class SharedSweeps {
  private var previous = [NativeView.Sweep?](repeating: nil, count: 2)
  private var offset = [UInt64](repeating: 0, count: 2)
  private var revision: UInt64?
  private var buffer = [NativeView.Sweep](repeating: .init(), count: 256)
  let view: NativeView

  init(_ view: NativeView) { self.view = view }

  func clear() {
    previous = [nil, nil]
    offset = [0, 0]
    revision = nil
  }

  func collect(_ layer: BrushLayer, through frame: PhysicsV1) {
    for side in 0..<(MechanicsModel(rawValue: frame.model)?.record.sideBrushes ?? 1) {
      var range = NativeView.SweepRange()
      while true {
        let n = view.readSweeps(through: frame.ticks, side: side, after: offset[side],
                                into: &buffer, range: &range)
        guard n >= 0, n <= buffer.count, range.abi == 1 else { return }
        if revision != nil && revision != range.revision {
          clear()
          layer.roller.clear()
          layer.tips.clear()
          continue
        }
        revision = range.revision
        if offset[side] < range.first {
          offset[side] = range.first
          previous[side] = nil
        }
        for mark in buffer.prefix(n) {
          if mark.join != 0, let last = previous[side] {
            if side == 0, layer.controls?.main == true { layer.roller.band(last.a, last.b, mark.b, mark.a) }
            if layer.controls?.side == true { layer.tips.stroke(last.tip, mark.tip) }
          }
          previous[side] = mark
        }
        offset[side] += UInt64(n)
        if n == 0 || offset[side] >= range.end { break }
      }
    }
  }
}
