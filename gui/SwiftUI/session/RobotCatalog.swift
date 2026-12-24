// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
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
    enum Kind: String, Decodable { case floor, wall, proximity }
    let name: String
    let kind: Kind
    let position: [Double]
    let yaw: Double
    let trigger: Double?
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
  let sideBrushes: Int

  /// Where the shell's centre is for a pose, which is the drive axle's.
  func shellCentre(x: Double, y: Double, yaw: Double) -> CGPoint {
    let axle = wheels[0].position[0]
    return CGPoint(x: x - axle * cos(yaw), y: y - axle * sin(yaw))
  }
}

/// A packaged app, including the separate test bundles made by the build,
/// always uses its bundled engine. Standalone checks may supply their own.
enum ViewRuntime {
  static var bundled: URL? {
    guard Bundle.main.bundleURL.pathExtension == "app" else { return nil }
    return Bundle.main.privateFrameworksURL?.appendingPathComponent("libsweepersim_engine.dylib")
  }
}

/// The engine's list of robots (`sweepersim_catalog_v1`).
enum RobotCatalog {
  /// What may fill a processor slot.
  enum Kind: String, Decodable {
    case image
    case registerLibrary = "register_library"
    case firmwareLibrary = "firmware_library"
  }
  /// One form of an emulated processor's image.
  struct Form: Decodable, Hashable {
    /// The files it takes, the first of them needed.
    let files: [SetupFile]
    /// What to show for a chosen file.
    let warning: String?
    let mapSaving: Bool
  }
  /// The description's words: `both` navigates and drives.
  enum Role: String, Decodable { case navigation, motion, both }
  struct Processor: Decodable {
    let slot: String
    let role: Role
    /// Each nil where the engine does not know it.
    let chip, core: String?
    let linux: Bool?
    /// The forms its image comes in; none where it cannot be emulated.
    let images: [Form]
  }
  struct Robot: Decodable {
    let name, sdf: String
    let geometry: RobotGeometry
    let profile: UInt32
    let processors: [Processor]
    /// Every set of processors a session may fill, by slot.
    let choices: [[String: Kind]]
    let librariesOnly: String?
    let mcuBench: Bool
    /// The example libraries the robot is offered first, by slot.
    let offered: [String: String]
  }

  struct Failure: LocalizedError {
    let errorDescription: String?
  }

  private typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Call = @convention(c) (
    UnsafePointer<CChar>?, UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer?
  ) -> Int32

  /// The example firmware libraries the app brings.
  static let examples = [
    "libsweep_s50.dylib", "libsweep_k10plus.dylib", "libminimal_universal.dylib",
  ]

  /// Every built-in robot, then those `extra` names.
  static func read(library: URL, extra: [String] = []) throws -> [Robot] {
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL),
      let address = dlsym(handle, "sweepersim_catalog_v1")
    else { throw Failure(errorDescription: dlerror().map { String(cString: $0) } ?? library.path) }
    let call = unsafeBitCast(address, to: Call.self)
    var reply = Data()
    let json = String(decoding: try JSONEncoder().encode(extra), as: UTF8.self)
    // The example libraries lie beside the engine; it says which fits a robot.
    let folder = library.deletingLastPathComponent()
    let examples = String(
      decoding: try JSONEncoder().encode(examples.map { folder.appendingPathComponent($0).path }),
      as: UTF8.self)
    let status = withUnsafeMutablePointer(to: &reply) { reply in
      json.withCString { json in
        examples.withCString { examples in
          call(json, examples, { user, bytes, count in
            guard let bytes else { return }
            user?.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
          }, reply)
        }
      }
    }
    guard status == 0 else { throw Failure(errorDescription: String(decoding: reply, as: UTF8.self)) }
    let decoder = JSONDecoder()
    decoder.keyDecodingStrategy = .convertFromSnakeCase
    struct Catalog: Decodable {
      let version: Int
      let robots: [Robot]
    }
    let catalog = try decoder.decode(Catalog.self, from: reply)
    guard catalog.version == 1 else {
      throw Failure(errorDescription: L.errorCatalogFormat)
    }
    return catalog.robots
  }

  /// The engine that lists the robots: the app's own; checks and tools name theirs.
  nonisolated(unsafe) static var library = ViewRuntime.bundled

  /// The built-in robots, read once: a read parses every description and loads
  /// the example libraries, too long for a thread that answers clicks.
  static let builtIn: Result<[Robot], Error> = Result {
    guard let library else { throw Failure(errorDescription: L.errorRobotDescription) }
    return try read(library: library)
  }

  /// A robot's name as `robot::resolve` compares it: lower case, `_` as `-`.
  static func key(_ name: String) -> String {
    name.lowercased().replacingOccurrences(of: "_", with: "-")
  }

  /// The descriptions of the user's own, as read last.
  private static let ownLock = NSLock()
  nonisolated(unsafe) private static var own = [String: Result<Robot, Error>]()

  /// What the engine lists for `--robot value`: a built-in robot from `builtIn`,
  /// a description of the user's own as it was read last.
  static func robot(_ value: String) throws -> Robot {
    if let robot = try builtIn.get().first(where: { key($0.name) == key(value) }) { return robot }
    if let kept = ownLock.withLock({ own[value] }) { return try kept.get() }
    return try reread(value)
  }

  /// Read the user's description `value` from its file: the app does this off
  /// the thread that draws, at its start and before each session.
  @discardableResult static func reread(_ value: String) throws -> Robot {
    let result = Result {
      guard let library, let robot = try read(library: library, extra: [value]).last
      else { throw Failure(errorDescription: L.errorRobotDescription) }
      return robot
    }
    ownLock.withLock { own[value] = result }
    return try result.get()
  }

  /// The drawn figures of the robot that `--robot value` selects.
  static func geometry(of value: String) -> Result<RobotGeometry, Error> {
    Result { try robot(value).geometry }
  }
}

extension RobotCatalog {
  /// The robot `--robot` or `SWEEPERSIM_ROBOT` chose, as `robot::resolve` reads them.
  static func modelChoice(arguments: [String], environment: String?) -> String? {
    if let option = arguments.firstIndex(of: "--robot") {
      guard option + 1 < arguments.count else { return nil }
      return arguments[option + 1]
    }
    return environment.flatMap { $0.isEmpty ? nil : $0 }
  }

  static func modelURL(arguments: [String], environment: String?, robots: URL) -> URL? {
    let selected = modelChoice(arguments: arguments, environment: environment)
    if selected == nil && arguments.contains("--robot") { return nil }
    let choice = selected ?? RobotRecord.first.name
    let id = key(choice)
    for model in MechanicsModel.allCases {
      let name = model.record.name.replacingOccurrences(of: "_", with: "-")
      if id == name { return robots.appendingPathComponent(model.file + "/robot.sdf") }
    }
    return URL(fileURLWithPath: choice)
  }
}
