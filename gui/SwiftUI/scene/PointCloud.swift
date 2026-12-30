// SPDX-License-Identifier: Apache-2.0

/// The points of a run's cloud as they were handed over, in chunks of a fixed
/// size: a full chunk never changes again.
struct PointCloud {
  static let chunkSize = 16384
  private(set) var chunks = [[sweepersim_cloud_point_v1]]()
  /// Counts the clearings: chunks of another generation are other points.
  private(set) var generation = 0

  var count: Int { chunks.reduce(0) { $0 + $1.count } }

  /// The cloud as the scene draws it.
  var drawn: CloudRows {
    CloudRows(generation: generation, count: count) { [chunks] from in chunks[from / Self.chunkSize][...] }
  }

  mutating func append(_ rows: [sweepersim_cloud_point_v1]) {
    var rest = rows[...]
    while !rest.isEmpty {
      if (chunks.last?.count ?? Self.chunkSize) == Self.chunkSize { chunks.append([]) }
      let taken = rest.prefix(Self.chunkSize - chunks[chunks.count - 1].count)
      chunks[chunks.count - 1] += taken
      rest = rest.dropFirst(taken.count)
    }
  }

  mutating func clear() {
    if chunks.isEmpty { return }
    chunks = []
    generation += 1
  }
}
