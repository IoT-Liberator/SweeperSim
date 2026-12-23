// SPDX-License-Identifier: Apache-2.0
import Foundation

/// A clock we can advance by several frames, or an entire ring, between
/// calls. The real symbol is tested separately, without starting a worker.
@MainActor private enum PhysicsFixture {
  static var run: UInt32 = 1
  static var epoch: UInt32 = 0
  static var end: UInt64 = 1
  static var abi: UInt32 = 1

  static let call: PhysicsReader.Call = { source, cursorRun, after, out, capacity, dropped in
    MainActor.assumeIsolated {
      let rows = out!.assumingMemoryBound(to: PhysicsV1.self)
      precondition(rows.pointee.size == 232)
      let next = after == .max ? end : (cursorRun == run ? after + 1 : 1)
      let start = max(next, max(end, 8192) - 8191)
      guard start <= end else { return 0 }
      let n = min(Int(end - start + 1), Int(capacity))
      dropped!.pointee = start - next
      for i in 0..<n {
        var row = PhysicsV1()
        row.abi = abi
        row.run = run
        row.epoch = epoch
        row.sequence = start + UInt64(i)
        row.ticks = (row.sequence - 1) * 180_000
        row.angleL = Double(row.sequence)
        row.angleR = -row.angleL
        row.flags = (source << 6) | 55
        row.model = 2
        rows[i] = row
      }
      return Int32(n)
    }
  }
}

extension SessionChecks {
  @MainActor static func checkPhysicsHistory(runtime url: URL, packaged: URL? = ViewRuntime.bundled) throws {
    typealias Layout = MemoryLayout<PhysicsV1>
    precondition(Layout.size == 232 && Layout.stride == 232 && PhysicsV1().size == 232)
    let fields: [PartialKeyPath<PhysicsV1>] = [
      \.abi, \.size, \.run, \.epoch, \.sequence, \.ticks, \.roll, \.pitch,
      \.accelX, \.accelY, \.accelZ, \.yawRate, \.suspensionL, \.suspensionR,
      \.compressionL, \.compressionR, \.angleL, \.angleR, \.speedL, \.speedR,
      \.rimL, \.rimR, \.loadL, \.loadR, \.swivel, \.roller, \.bumper, \.cap,
      \.head, \.rpm, \.flags, \.model,
    ]
    let offsets = [0, 4, 8, 12] + Array(stride(from: 16, through: 224, by: 8)) + [228]
    precondition(fields.map { Layout.offset(of: $0)! } == offsets)

    let runtime = try NativeRuntime.open(library: url)
    let history = PhysicsHistory()
    history.attach(library: url, packaged: packaged)
    precondition(history.shared != nil)
    for bench in [false, true] {
      guard let reader = runtime.physicsReader(bench: bench) else {
        preconditionFailure("no sweepersim_native_physics_v1")
      }
      history.drain(reader)
      precondition(reader.read() == nil && history.count == 0)
    }

    typealias F = PhysicsFixture
    F.run = 1; F.epoch = 0; F.end = 1; F.abi = 1
    let robot = PhysicsReader(keepAlive: runtime, call: F.call, bench: false)
    let bench = PhysicsReader(keepAlive: runtime, call: F.call, bench: true)
    history.drain(robot)
    precondition(robot.read() == nil && history.count == 0, "Previous run leaked through")
    F.run = 2
    F.end = 47
    F.abi = 2
    history.drain(robot)
    precondition(history.count == 0 && robot.read() == nil)
    F.abi = 1
    precondition(bench.read()?.flags == 119 && robot.read()?.flags == 55)
    history.drain(robot)
    precondition(history.count == 47 && history.oldest?.ticks == 0 && history.latest == robot.read())
    let sample = history.latest!
    precondition(sample.hasHead && sample.spinning && sample.hasCap && sample.hasRoller)
    precondition(sample.slipL && !sample.slipR && sample.model == 2)
    let revision = history.revision
    history.drain(robot)
    precondition(history.revision == revision && history.dropped == 0)
    F.end += 8192 + 17
    history.drain(robot)
    precondition(history.count == 47 + 8192 && history.dropped == 17)
    let edges = history.samples(from: 46 * 180_000, through: 64 * 180_000)
    precondition(edges.map(\.sequence) == [47, 65])
    for _ in 0..<6 {
      F.end += 8192
      history.drain(robot)
    }
    precondition(history.count == 48_000 && history.dropped == 17)
    precondition(history.oldest?.sequence == F.end - 47_999 && history.latest == robot.read())
    let kept = history.samples(from: 0, through: .max)
    precondition(kept.count == 48_000)
    for (i, row) in kept.enumerated() {
      precondition(row.sequence == F.end - 47_999 + UInt64(i))
      precondition(row.angleL == Double(row.sequence) && row.angleR == -row.angleL)
    }
    F.epoch += 1
    F.end += 2
    history.drain(robot)
    precondition(history.count == 2 && history.oldest?.epoch == 1)
    F.run += 1
    F.epoch = 0
    F.end = 5
    history.drain(robot)
    precondition(history.count == 5 && history.dropped == 0 && history.oldest?.ticks == 0)
    history.clear()
    precondition(history.latest == nil && history.oldest == nil)
    print("PHYSICS_HISTORY_OK layout 232, runtime symbol, late frames, drops, wrap, sources, epoch and run")
  }
}

extension SessionChecks {
  /// Only generated samples and the public runtime are required.
  @MainActor static func checkSharedView(runtime: URL) {
    guard let view = NativeView(library: runtime), view.hasBrushes, view.hasMap else {
      preconditionFailure("Missing common desktop view")
    }
    precondition(MemoryLayout<NativeView.Stats>.stride == 56)
    precondition(MemoryLayout<NativeView.Map>.stride == 112)
    precondition(MemoryLayout<NativeView.Sweep>.stride == 56)
    precondition(MemoryLayout<NativeView.SweepRange>.stride == 32)
    precondition(MemoryLayout<NativeView.Electrical>.stride == 168)
    var row = PhysicsV1()
    row.abi = 1
    row.run = 1
    row.model = 4
    row.rimL = 0.1
    var truth = TruthV1()
    truth.x = 1
    truth.y = 2
    truth.floorZ = 0.15
    truth.z = 0.05
    truth.roll = 0.2
    truth.pitch = 0.1
    view.request(true)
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
      precondition(buf[0].tip != buf[1].tip)
      let last = buf[n - 1]
      precondition(last.tick == row.ticks && last.join == 1 && last.a.z > last.b.z && last.b.z > 0.1)
      if side == 0 { tip = last.tip } else { precondition(tip != last.tip) }
      let next = view.readSweeps(through: .max, side: side, after: range.end, into: &buf, range: &range)
      precondition(next == 0)
    }
    precondition(abs(view.brushSeconds(at: row.ticks) - 0.0075) < 1e-8)
    let previous = range.revision
    row.epoch = 1
    row.sequence += 1
    row.ticks = 0
    precondition(view.append([row], count: 1, dropped: 0))
    precondition(view.readSweeps(through: .max, side: 0, after: 0, into: &buf, range: &range) == 0)
    precondition(range.revision != previous && range.end == 0 && view.summary.count == 1)

    var bytes = Data("RSimTLM2".utf8)
    func put<T: FixedWidthInteger>(_ x: T) {
      withUnsafeBytes(of: x.littleEndian) { bytes.append(contentsOf: $0) }
    }
    func record(_ kind: UInt16, _ size: UInt16) {
      put(kind); put(size); put(UInt32(1)); put(UInt64(77))
    }
    put(UInt32(72_000_000)); put(UInt32(60))
    record(5, 76)
    put(UInt32(9))
    for sample in 0..<18 { put(Float(sample).bitPattern) }
    for kind in [UInt16(6), UInt16(7)] {
      record(kind, 24)
      put(UInt64(500)); put(Int16(-5)); put(Int16(12)); put(Int16(kind))
      put(UInt8(13)); put(UInt8(33)); put(Double(12.5).bitPattern)
    }
    record(255, 0)
    for byte in bytes { precondition(view.ingest(Data([byte])) != nil) }
    let electrical = view.ingest(Data())!
    precondition(electrical.available == 15 && electrical.powerCount == 1)
    precondition(electrical.power[17] == 17 && electrical.powerTick == 77 && electrical.flags == 9)
    precondition(electrical.first.z == 6 && electrical.second.z == 7 && electrical.second.gain == 12.5)
    print("SHARED_VIEW_OK two sides, 3D sweeps, reset, local TLM2 in single bytes")
  }
}
