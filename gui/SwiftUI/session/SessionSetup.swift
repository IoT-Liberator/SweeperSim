// SPDX-License-Identifier: Apache-2.0
import Foundation

// What the three-step session screen chooses (the house is `SceneLibrary`'s
// choice; the robot and the two processors are here), and what the engine is
// asked to run for it.

/// A robot of `robots/registry.tsv`, or the one the command line names.
struct RobotChoice: Hashable {
  /// What the engine is given: a model name, or what `--robot` said.
  let value: String
  /// The SDF model name.
  let model: String
  let title: String
  let drawing: MechanicsModel
  /// What makes two choices the same robot.
  private let key: String

  init(_ record: RobotRecord, value: String? = nil) {
    self.value = value ?? record.name
    model = record.name
    title = record.title
    drawing = MechanicsModel(rawValue: record.id) ?? .s50
    key = record.name
  }

  /// A description of the user's own.
  private init(file value: String) {
    self.value = value
    let text = (try? String(contentsOfFile: value, encoding: .utf8)) ?? ""
    model = text.components(separatedBy: "<model name=\"").dropFirst().first
      .map { String($0.prefix { $0 != "\"" }) } ?? value
    let name = model
    drawing = MechanicsModel.allCases.first { $0.record.name == name } ?? .s50
    title = URL(fileURLWithPath: value).lastPathComponent
    key = value
  }

  static var all: [RobotChoice] { RobotRecord.all.map { RobotChoice($0) } }

  /// The robot of `--robot` or `SWEEPERSIM_ROBOT`; without one, the first of
  /// the list.
  static func resolve(_ value: String?) -> RobotChoice {
    guard let value else { return all[0] }
    let id = value.lowercased().replacingOccurrences(of: "_", with: "-")
    if let record = RobotRecord.all.first(where: {
      $0.name.replacingOccurrences(of: "_", with: "-") == id
    }) { return RobotChoice(record, value: value) }
    return RobotChoice(file: value)
  }

  var isS50: Bool { model == "roborock_s50" }

  static func == (a: RobotChoice, b: RobotChoice) -> Bool { a.key == b.key }
  func hash(into hasher: inout Hasher) { hasher.combine(key) }
}

enum McuSource: CaseIterable {
  case library, emulated
  var title: String {
    switch self {
    case .library: String(localized: "Native library")
    case .emulated: String(localized: "Emulated Cortex-M3, from a flash image")
    }
  }
}

enum ApSource: CaseIterable {
  case library, emulated, none
  var title: String {
    switch self {
    case .library: String(localized: "Native navigation library")
    case .emulated: String(localized: "Emulated Cortex-A7, from a Linux boot directory")
    case .none: String(localized: "Not simulated (MCU bench)")
    }
  }
}

/// What the app bundle brings: the images recorded at build time and the
/// example libraries.
struct BundledImages: Equatable {
  var firmware: String?
  var linuxRoot: String?
  var frameworks: URL?

  init(firmware: String?, linuxRoot: String?, frameworks: URL?) {
    self.firmware = firmware.flatMap { $0.isEmpty ? nil : $0 }
    self.linuxRoot = linuxRoot.flatMap { $0.isEmpty ? nil : $0 }
    self.frameworks = frameworks
  }

  init(bundle: Bundle) {
    self.init(
      firmware: bundle.object(forInfoDictionaryKey: "FirmwareReference") as? String,
      linuxRoot: bundle.object(forInfoDictionaryKey: "AllwinnerR16LinuxRoot") as? String,
      frameworks: bundle.privateFrameworksURL)
  }

  func example(_ name: String) -> URL? {
    guard let file = frameworks?.appendingPathComponent(name),
      FileManager.default.isReadableFile(atPath: file.path) else { return nil }
    return file
  }
}

/// A file the session needs.
enum SetupFile: CaseIterable {
  case mcuLibrary, navigationLibrary, flash, bootDirectory, kernel

  static let exampleLibrary = "libsweepersim_fw_s50.dylib"
  static let exampleBoardAP = "libsweepersim_node_s50_ap.dylib"
  /// The SIL example without a firmware profile.
  static let exampleAnyRobot = "libnative_firmware_example.dylib"
}

struct SessionSetup: Equatable {
  var robot: RobotChoice
  /// The S50's processors; kept while another robot is chosen.
  var mcu: McuSource
  var ap: ApSource
  /// With two libraries: each takes its processor's place on the emulated
  /// board instead of using the SIL interface.
  var libraryBoard = false
  /// The robot's "Map saving" for the next emulated run, as the phone app's
  /// setting would leave it on the data partition. Off unless the owner asks.
  var mapSaving = false

  // Chosen files; without one the bundle's is used.
  private var flash: URL?
  private var bootDirectory: URL?
  private var kernel: URL?
  /// Board processor libraries (node.h).
  private var mcuNode: URL?
  private var apNode: URL?
  /// SIL libraries, per robot.
  private var mcuSIL = [RobotChoice: URL]()
  private var navigationSIL = [RobotChoice: URL]()

  /// The emulated board when the bundle has both images, else the native
  /// example.
  init(robot: RobotChoice, bundled: BundledImages) {
    self.robot = robot
    let images = bundled.firmware != nil && bundled.linuxRoot != nil
    mcu = images ? .emulated : .library
    ap = images ? .emulated : .library
  }

  /// Other robots have native libraries only.
  var effectiveMCU: McuSource { robot.isS50 ? mcu : .library }
  var effectiveAP: ApSource { robot.isS50 ? ap : .library }
  var bothLibraries: Bool { effectiveMCU == .library && effectiveAP == .library }
  var usesSIL: Bool { bothLibraries && !(robot.isS50 && libraryBoard) }
  var isBench: Bool { effectiveAP == .none }

  /// Choose the Linux processor. The bench is the emulated STM32 alone.
  mutating func choose(ap next: ApSource) {
    ap = next
    if next == .none { mcu = .emulated }
  }

  /// The user's own file for `slot`, nil while the bundle's is used.
  subscript(chosen slot: SetupFile) -> URL? {
    get {
      switch slot {
      case .mcuLibrary: usesSIL ? mcuSIL[robot] : mcuNode
      case .navigationLibrary: usesSIL ? navigationSIL[robot] : apNode
      case .flash: flash
      case .bootDirectory: bootDirectory
      case .kernel: kernel
      }
    }
    set {
      switch slot {
      case .mcuLibrary: if usesSIL { mcuSIL[robot] = newValue } else { mcuNode = newValue }
      case .navigationLibrary: if usesSIL { navigationSIL[robot] = newValue } else { apNode = newValue }
      case .flash: flash = newValue
      case .bootDirectory: bootDirectory = newValue
      case .kernel: kernel = newValue
      }
    }
  }

  func bundledFile(_ slot: SetupFile, _ bundled: BundledImages) -> URL? {
    switch slot {
    // The S50 examples carry its firmware profile, so the engine refuses them
    // for another robot: those, SIL only, start with the example without one.
    case .mcuLibrary:
      bundled.example(robot.isS50 ? SetupFile.exampleLibrary : SetupFile.exampleAnyRobot)
    case .navigationLibrary:
      bundled.example(
        !robot.isS50
          ? SetupFile.exampleAnyRobot
          : usesSIL ? SetupFile.exampleLibrary : SetupFile.exampleBoardAP)
    case .flash: bundled.firmware.map { URL(fileURLWithPath: $0) }
    case .bootDirectory: bundled.linuxRoot.map { URL(fileURLWithPath: $0, isDirectory: true) }
    case .kernel: nil
    }
  }

  func file(_ slot: SetupFile, _ bundled: BundledImages) -> URL? {
    self[chosen: slot] ?? bundledFile(slot, bundled)
  }

  private struct Refusal: LocalizedError {
    let errorDescription: String?
    init(_ text: String) { errorDescription = text }
  }

  /// What the engine is asked to run. `scene` is the engine's scene command;
  /// `read` supplies the bench's flash image.
  func job(
    scene: String, bundled: BundledImages,
    read: (URL) throws -> Data = { try Data(contentsOf: $0) }
  ) throws -> NativeRuntime.Job {
    func need(_ slot: SetupFile, _ reason: String) throws -> URL {
      guard let url = file(slot, bundled), url.isFileURL else { throw Refusal(reason) }
      return url
    }
    let noFlash = String(localized: "Choose an STM32 flash image.")
    let noMCU = String(localized: "Choose an MCU library.")
    let noNavigation = String(localized: "Choose a navigation library.")

    if usesSIL {
      return .plugins(
        mcu: try need(.mcuLibrary, noMCU).path,
        navigation: try need(.navigationLibrary, noNavigation).path,
        sceneCommand: scene, seconds: 0, robot: robot.value)
    }
    if isBench {
      guard effectiveMCU == .emulated else {
        throw Refusal(String(
          localized: "The MCU bench runs an STM32 flash image and cannot load a native library. Choose the emulated STM32F103."))
      }
      return .bench(image: try read(need(.flash, noFlash)), ramKiB: 64)
    }

    let frameworks = bundled.frameworks ?? URL(fileURLWithPath: "/")
    var apSlot: NativeRuntime.Processor?
    var root = bundled.linuxRoot ?? ""
    if effectiveAP == .library {
      apSlot = .library(try need(.navigationLibrary, noNavigation))
    } else {
      root = try need(.bootDirectory, String(localized: "Choose a Linux boot directory.")).path
      apSlot = self[chosen: .kernel].map { .image($0) }
    }
    var mcuSlot: NativeRuntime.Processor?
    if effectiveMCU == .library {
      mcuSlot = .library(try need(.mcuLibrary, noMCU))
    } else if let flash {
      mcuSlot = .image(flash)
    } else if bundled.firmware == nil {
      throw Refusal(noFlash)
    }
    return .board(NativeRuntime.Board(
      root: root, kernel: nil, firmware: bundled.firmware ?? "", sceneCommand: scene,
      unicornLibrary: frameworks.appendingPathComponent("libunicorn.2.dylib").path,
      shimDirectory: frameworks.path, ap: apSlot, mcu: mcuSlot, robot: robot.value,
      mapSaving: mapSaving && effectiveAP == .emulated))
  }

  /// Why a session cannot start, nil when it can.
  func refusal(_ bundled: BundledImages) -> String? {
    do {
      _ = try job(scene: "", bundled: bundled, read: { _ in Data() })
      return nil
    } catch { return error.localizedDescription }
  }
}

/// The houses that come with the simulator; any other scene file is "other".
enum House: CaseIterable {
  case standard, smallRoom, other

  var title: String {
    switch self {
    case .standard: String(localized: "Default House")
    case .smallRoom: String(localized: "Small room (example)")
    case .other: String(localized: "Other scene file")
    }
  }

  /// The copy in the app bundle, else the checkout's.
  func url(resources: URL? = Bundle.main.resourceURL) -> URL? {
    let paths: (bundle: String, checkout: String)
    switch self {
    case .standard: paths = ("scenes/default/house.json", "scenes/default/house.json")
    case .smallRoom:
      paths = ("scenes/example/room.json", "examples/native-firmware/scenes/room.json")
    case .other: return nil
    }
    let candidates = [resources?.appendingPathComponent(paths.bundle), URL(fileURLWithPath: paths.checkout)]
    return candidates.compactMap { $0?.standardizedFileURL }
      .first { FileManager.default.fileExists(atPath: $0.path) }
  }

  static func of(_ scene: URL?, resources: URL? = Bundle.main.resourceURL) -> House {
    guard let path = scene?.standardizedFileURL.path else { return .other }
    return [standard, smallRoom].first { $0.url(resources: resources)?.path == path } ?? .other
  }
}
