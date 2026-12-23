// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What a drawing of a robot takes from its description, as the engine reads
/// it: metres and radians, x forward, y to the left, origin at the centre of
/// the shell at floor level.
struct RobotGeometry: Decodable {
  struct Wheel: Decodable {
    let position: [Double]
    let radius, width, ticksPerRev: Double
    let sampleHz: Double?
  }
  /// A floor, wall or proximity sensor.
  struct Ranger: Decodable {
    let name: String
    let position: [Double]
    let yaw: Double
    let trigger: Double?
    var isCliff: Bool { name.hasPrefix("cliff_") }
  }
  struct Lidar: Decodable {
    let position: [Double]
    let turretRadius: Double?
  }

  let radius, bumperCoverage, bumperTrigger: Double
  /// Left, right.
  let wheels: [Wheel]
  let rangers: [Ranger]
  let lidar: Lidar?
  let imu: [Double]?
  let dockReceivers: [[Double]]
}

/// The engine's list of robots (`sweepersim_catalog`).
enum RobotCatalog {
  struct Robot: Decodable {
    let name, sdf: String
    let geometry: RobotGeometry
  }

  struct Failure: LocalizedError {
    let errorDescription: String?
  }

  private typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Call = @convention(c) (UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer?) -> Int32

  /// Every built-in robot, then those `extra` names.
  static func read(library: URL, extra: [String] = []) throws -> [Robot] {
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL),
      let address = dlsym(handle, "sweepersim_catalog")
    else { throw Failure(errorDescription: dlerror().map { String(cString: $0) } ?? library.path) }
    let call = unsafeBitCast(address, to: Call.self)
    var reply = Data()
    let json = String(decoding: try JSONEncoder().encode(extra), as: UTF8.self)
    let status = withUnsafeMutablePointer(to: &reply) { reply in
      json.withCString {
        call($0, { user, bytes, count in
          guard let bytes else { return }
          user?.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
        }, reply)
      }
    }
    guard status == 0 else { throw Failure(errorDescription: String(decoding: reply, as: UTF8.self)) }
    let decoder = JSONDecoder()
    decoder.keyDecodingStrategy = .convertFromSnakeCase
    return try decoder.decode([Robot].self, from: reply)
  }

  @MainActor private static var known = [String: Result<RobotGeometry, Error>]()

  /// The geometry of the robot that `--robot value` selects, read once from the
  /// app's own engine.
  @MainActor static func geometry(of value: String) -> Result<RobotGeometry, Error> {
    if let found = known[value] { return found }
    let found = Result {
      guard let library = ViewRuntime.bundled,
        let robot = try read(library: library, extra: [value]).last
      else { throw Failure(errorDescription: String(localized: "The robot description could not be read.")) }
      return robot.geometry
    }
    known[value] = found
    return found
  }
}
