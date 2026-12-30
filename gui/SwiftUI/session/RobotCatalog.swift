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

  struct MainBrush: Decodable {
    let position: [Double]
    let width, rpm: Double
  }
  struct SideBrush: Decodable {
    let position: [Double]
    let sweepRadius, rpmNormal, rpmWallFollow: Double
  }

  let radius, bumperCoverage, bumperTrigger: Double
  /// Left, right.
  let wheels: [Wheel]
  let rangers: [Ranger]
  let lidar: Lidar?
  let imu: [Double]?
  let dockReceivers: [[Double]]
  /// Nil without one, or under an attached mop that covers it.
  let mainBrush: MainBrush?
  /// Left before right.
  let sideBrushes: [SideBrush]
  /// m/s forward and rad/s of turn.
  let driveLimits: [Double]?
  /// The labels of the sensor drawing: left column, then right, each from the
  /// front to the back. The library words them apart from the catalog.
  var callouts: [TwinCallout]?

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
    return Bundle.main.privateFrameworksURL?.appendingPathComponent("libsweepersim_mac.dylib")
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
    /// The files it takes, the first of them needed; none where this app does
    /// not know the needed one.
    let files: [SetupFile]
    /// What to show for a chosen file.
    let warning: String?
    let mapSaving: Bool
    /// A run tells the robot's own map and path.
    let robotMap: Bool
    /// The run's Linux console takes what is typed.
    let consoleInput: Bool

    private enum Key: CodingKey { case files, warning, mapSaving, robotMap, consoleInput }

    init(from decoder: Decoder) throws {
      let values = try decoder.container(keyedBy: Key.self)
      let names = try values.decode([String].self, forKey: .files)
      files = names.first.flatMap(SetupFile.init) == nil ? [] : names.compactMap(SetupFile.init)
      warning = try values.decodeIfPresent(String.self, forKey: .warning)
      mapSaving = try values.decode(Bool.self, forKey: .mapSaving)
      robotMap = try values.decode(Bool.self, forKey: .robotMap)
      consoleInput = try values.decode(Bool.self, forKey: .consoleInput)
    }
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
    var geometry: RobotGeometry
    let profile: UInt32
    let processors: [Processor]
    /// Every set of processors a session may fill, by slot.
    let choices: [[String: Kind]]
    let librariesOnly: String?
    /// A run of firmware libraries tells the robot's own map and path.
    let libraryRobotMap: Bool
    /// The panel keys, of `start`, `dock` and `spot`.
    let buttons: [String]
    /// The description wires them.
    let keysOnRobot: Bool
    /// The names of the board's ports, buses, timers and clock, by the word the
    /// views ask for them; none where its wiring is not described.
    let boardNames: [String: String]
    /// The heading over the keys.
    var keysTitle: String { keysOnRobot ? L.keysTitle : L.keysSoftware }
    let removable: [RemovablePart]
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
    guard let handle = AppLibrary.handle(library),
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
    guard let labels = FinishedRows(library)?.callouts(extra: extra) else {
      throw Failure(errorDescription: L.errorRobotDescription)
    }
    return catalog.robots.map { robot in
      var robot = robot
      robot.geometry.callouts = labels[robot.name]
      return robot
    }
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
}
