// SPDX-License-Identifier: Apache-2.0
import Foundation

extension SessionChecks {
  @MainActor static func checkPhysicsHistory(runtime url: URL, packaged: URL? = ViewRuntime.bundled) throws {
    let history = PhysicsHistory()
    history.attach(library: url, packaged: packaged)
    precondition(history.shared != nil && history.count == 0)
    var run: UInt32 = 2, epoch: UInt32 = 0, end: UInt64 = 0
    func sample(_ sequence: UInt64) -> PhysicsV1 {
      var row = PhysicsV1(abi: 1, run: run, epoch: epoch, sequence: sequence, ticks: (sequence - 1) * 180_000)
      row.angleL = Double(sequence)
      row.angleR = -row.angleL
      row.flags = 55
      row.model = 2
      return row
    }
    /// Tell the steps up to `last`, of which the first `lost` never came.
    func tell(_ last: UInt64, lost: Int = 0) {
      history.append(((end + UInt64(lost) + 1)...last).map(sample), lost: lost)
      end = last
    }
    tell(47)
    precondition(history.count == 47 && history.oldest?.ticks == 0 && history.latest == sample(47))
    let row = history.latest!
    precondition(row.hasHead && row.spinning && row.hasCap && row.hasRoller)
    precondition(row.slipL && !row.slipR && row.model == 2)
    let revision = history.revision
    history.append([], lost: 0)
    precondition(history.revision == revision && history.dropped == 0)
    tell(47 + 8192 + 17, lost: 17)
    precondition(history.count == 47 + 8192 && history.dropped == 17)
    let edges = history.samples(from: 46 * 180_000, through: 64 * 180_000)
    precondition(edges.map(\.sequence) == [47, 65])
    for _ in 0..<6 { tell(end + 8192) }
    precondition(history.count == 48_000 && history.dropped == 17)
    precondition(history.oldest?.sequence == end - 47_999 && history.latest == sample(end))
    let kept = history.samples(from: 0, through: .max)
    precondition(kept.count == 48_000)
    for (i, row) in kept.enumerated() {
      precondition(row.sequence == end - 47_999 + UInt64(i))
      precondition(row.angleL == Double(row.sequence) && row.angleR == -row.angleL)
    }
    epoch += 1
    history.append([sample(1), sample(2)], lost: 0)
    precondition(history.count == 2 && history.oldest?.epoch == 1)
    run += 1
    epoch = 0
    history.append((1...5).map(sample), lost: 0)
    precondition(history.count == 5 && history.oldest?.ticks == 0)
    history.clear()
    precondition(history.latest == nil && history.oldest == nil && history.dropped == 0)
    print("PHYSICS_HISTORY_OK late samples, losses, wrap, epoch and run")
  }
}

extension SessionChecks {
  /// Only generated samples and the public runtime are required.
  @MainActor static func checkSharedView(runtime: URL) {
    guard let view = NativeView(library: runtime), view.hasBrushes else {
      preconditionFailure("Missing common desktop view")
    }
    precondition(MemoryLayout<NativeView.Stats>.stride == 64)
    precondition(MemoryLayout<NativeView.Sweep>.stride == 120)
    precondition(MemoryLayout<NativeView.SweepRange>.stride == 32)
    var row = PhysicsV1()
    row.abi = 1
    row.run = 1
    row.model = 4
    row.flags = 128 | 256
    var truth = BrushTruth()
    truth.x = 1
    truth.y = 2
    truth.floorZ = 0.15
    truth.z = 0.05
    truth.roll = 0.2
    truth.pitch = 0.1
    var batch = [PhysicsV1]()
    for i in 1...4 {
      row.sequence = UInt64(i)
      row.ticks = UInt64(i) * PhysicsV1.stepTicks
      batch.append(row)
    }
    precondition(view.append(batch, count: batch.count, dropped: 0))
    for sample in batch {
      truth.ticks = sample.ticks
      view.observe(truth)
    }
    var buf = [NativeView.Sweep](repeating: .init(), count: 8)
    var range = NativeView.SweepRange()
    var tip = SIMD3<Double>.zero
    for side in 0...1 {
      let n = view.readSweeps(through: .max, side: side, after: 0, into: &buf, range: &range)
      precondition(n == batch.count && range.end == n && range.first == 0)
      precondition(buf.prefix(n).map(\.tick) == batch.map(\.ticks))
      precondition(buf[0].tip(0) != buf[1].tip(0))
      let last = buf[n - 1]
      precondition(last.tick == row.ticks && last.join == 3 && last.a.z > last.b.z && last.b.z > 0.1)
      if side == 0 { tip = last.tip(0) } else { precondition(tip != last.tip(0)) }
      let next = view.readSweeps(through: .max, side: side, after: range.end, into: &buf, range: &range)
      precondition(next == 0)
    }
    let driven = view.brushSeconds(at: row.ticks)
    precondition(abs(driven.x - 0.0075) < 1e-8 && abs(driven.y - 0.0075) < 1e-8)
    let previous = range.revision
    row.epoch = 1
    row.sequence += 1
    row.ticks = 0
    precondition(view.append([row], count: 1, dropped: 0))
    precondition(view.readSweeps(through: .max, side: 0, after: 0, into: &buf, range: &range) == 0)
    precondition(range.revision != previous && range.end == 0 && view.summary.count == 1)

    print("SHARED_VIEW_OK two sides, 3D sweeps and reset")
  }
}
