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
  /// What the engine lists for it; nil when its description cannot be read,
  /// with the engine's reason.
  let engine: RobotCatalog.Robot?
  private(set) var problem: String?
  /// What makes two choices the same robot.
  private let key: String

  private init(_ record: RobotRecord, value: String? = nil, listed: [RobotCatalog.Robot]) {
    self.value = value ?? record.name
    model = record.name
    title = record.title
    drawing = MechanicsModel(rawValue: record.id) ?? .s50
    engine = listed.first { $0.name == record.name }
    key = record.name
  }

  /// A description of the user's own.
  private init(file value: String) {
    self.value = value
    var listed: RobotCatalog.Robot?
    do {
      listed = try RobotCatalog.library.map { try RobotCatalog.read(library: $0, extra: [value]) }?.last
    } catch { problem = error.localizedDescription }
    engine = listed
    model = listed?.name ?? value
    drawing = listed.flatMap { MechanicsModel(rawValue: $0.profile) } ?? .s50
    title = URL(fileURLWithPath: value).lastPathComponent
    key = value
  }

  private static func listed() -> [RobotCatalog.Robot] {
    RobotCatalog.library.flatMap { try? RobotCatalog.read(library: $0) } ?? []
  }

  static var all: [RobotChoice] {
    let listed = listed()
    return RobotRecord.all.map { RobotChoice($0, listed: listed) }
  }

  /// The robot of `--robot` or `SWEEPERSIM_ROBOT`; without one, the first of
  /// the list.
  static func resolve(_ value: String?) -> RobotChoice {
    guard let value else { return all[0] }
    let id = value.lowercased().replacingOccurrences(of: "_", with: "-")
    if let record = RobotRecord.all.first(where: {
      $0.name.replacingOccurrences(of: "_", with: "-") == id
    }) { return RobotChoice(record, value: value, listed: listed()) }
    return RobotChoice(file: value)
  }

  /// The navigating processor, and the one that only drives, if there is one.
  var linux: RobotCatalog.Processor? { engine?.processors.first { $0.role != .motion } }
  var motion: RobotCatalog.Processor? { engine?.processors.first { $0.role == .motion } }

  /// The engine's sets as the screen's two pickers show them, and the bench.
  var offered: [Processors] {
    guard let engine else { return [] }
    var sets = [Processors]()
    for choice in engine.choices {
      let set = Processors(
        mcu: motion.flatMap { choice[$0.slot] } == .image ? .emulated : .library,
        ap: linux.flatMap { choice[$0.slot] } == .image ? .emulated : .library)
      if !sets.contains(set) { sets.append(set) }
    }
    if engine.mcuBench { sets.append(Processors(mcu: .emulated, ap: .none)) }
    return sets
  }

  /// The engine takes one library as the whole robot.
  var wholeLibrary: Bool { engine?.choices.contains { $0.keys.contains("all") } ?? false }

  /// Libraries may take the processors' places on the emulated board.
  var boardLibraries: Bool {
    engine?.choices.contains { $0.values.allSatisfy { $0 == .processorLibrary } } ?? false
  }

  /// Some of the engine's sets run on an emulated board.
  var emulatedBoard: Bool {
    engine?.choices.contains { $0.values.contains { $0 != .firmwareLibrary } } ?? false
  }

  static func == (a: RobotChoice, b: RobotChoice) -> Bool { a.key == b.key }
  func hash(into hasher: inout Hasher) { hasher.combine(key) }
}

/// What fills the two processors.
struct Processors: Equatable {
  var mcu: McuSource
  var ap: ApSource
  static let libraries = Processors(mcu: .library, ap: .library)
}

enum McuSource: CaseIterable {
  case library, emulated
  var title: String {
    switch self {
    case .library: L.settingsNativeLibrary
    case .emulated: L.settingsEmulatedMcu
    }
  }
}

enum ApSource: CaseIterable {
  case library, emulated, none
  func title(_ files: [SetupFile]) -> String {
    switch self {
    case .library: L.settingsNativeLibrary
    case .emulated:
      files.contains(.linuxImage)
        ? L.settingsEmulatedMcu
        : L.settingsEmulatedCpu
    case .none: L.settingsNotSimulated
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
enum SetupFile: String, CaseIterable, Decodable {
  case robotLibrary, mcuLibrary, navigationLibrary, kernel
  case mcuImage = "flash"
  case bootDirectory = "boot_directory"
  case linuxImage = "flash_image"

  /// The examples that stand in for the processors of the S50's board.
  static let exampleBoardMCU = "libsweepersim_fw_s50.dylib"
  static let exampleBoardAP = "libsweepersim_node_s50_ap.dylib"
}

/// A line of the Linux processor's picker: an image comes in one of its forms.
struct LinuxOption: Hashable {
  let source: ApSource
  var form: RobotCatalog.Form?
  var files: [SetupFile] { form?.files ?? [] }
}

struct SessionSetup: Equatable {
  var robot: RobotChoice
  /// The processors chosen; kept while a robot that lacks them is chosen.
  var mcu: McuSource
  var ap: ApSource
  /// With two libraries: one library for the whole robot, where the engine
  /// takes it; nil as the offered example is.
  var wholeRobot: Bool?
  /// With two libraries: each takes its processor's place on the emulated
  /// board instead of running as firmware.
  var libraryBoard = false
  /// The robot's "Map saving" for the next emulated run, as the phone app's
  /// setting would leave it on the data partition. Off unless the owner asks.
  var mapSaving = false

  // Chosen files; without one the bundle's is used.
  private var mcuImage: URL?
  private var bootDirectory: URL?
  private var kernel: URL?
  private var linuxImage: URL?
  /// The form of the Linux image chosen; nil takes the engine's first.
  private var linuxForm: RobotCatalog.Form?
  /// Board processor libraries (node.h).
  private var mcuNode: URL?
  private var apNode: URL?
  /// Firmware libraries, per robot.
  private var robotFirmware = [RobotChoice: URL]()
  private var mcuFirmware = [RobotChoice: URL]()
  private var navigationFirmware = [RobotChoice: URL]()

  /// The emulated board when the bundle has both images, else the native
  /// example.
  init(robot: RobotChoice, bundled: BundledImages) {
    self.robot = robot
    let images = bundled.firmware != nil && bundled.linuxRoot != nil
    mcu = images ? .emulated : .library
    ap = images ? .emulated : .library
  }

  /// The choice, or two libraries where the robot does not offer it.
  private var effective: Processors {
    let chosen = Processors(mcu: mcu, ap: ap)
    let offered = robot.offered
    if offered.contains(chosen) { return chosen }
    return offered.contains(.libraries) ? .libraries : offered.first ?? .libraries
  }
  var effectiveMCU: McuSource { effective.mcu }
  var effectiveAP: ApSource { effective.ap }
  var bothLibraries: Bool { effective == .libraries }
  var offersWholeRobot: Bool { bothLibraries && robot.wholeLibrary }
  /// One library is the whole robot.
  var usesWholeRobot: Bool {
    offersWholeRobot && (wholeRobot ?? (robot.engine?.offered["all"] != nil))
  }
  var offersLibraryBoard: Bool { bothLibraries && !usesWholeRobot && robot.boardLibraries }
  /// The libraries run as firmware, without an emulated board.
  var usesFirmware: Bool { bothLibraries && !(offersLibraryBoard && libraryBoard) }
  var isBench: Bool { effectiveAP == .none }

  var mcuOptions: [McuSource] {
    McuSource.allCases.filter { source in robot.offered.contains { $0.mcu == source } }
  }
  var apOptions: [LinuxOption] {
    let offered = robot.offered
    return ApSource.allCases.filter { source in offered.contains { $0.ap == source } }
      .flatMap { source in
        source == .emulated
          ? (robot.linux?.images ?? []).map { LinuxOption(source: source, form: $0) }
          : [LinuxOption(source: source)]
      }
  }
  private var linuxChoice: RobotCatalog.Form? {
    guard effectiveAP == .emulated, let images = robot.linux?.images else { return nil }
    return images.first { $0 == linuxForm } ?? images.first
  }
  var linuxOption: LinuxOption { LinuxOption(source: effectiveAP, form: linuxChoice) }

  /// The files the chosen forms take.
  var mcuFiles: [SetupFile] {
    // One field for both processors, under the first.
    if usesWholeRobot { return [.robotLibrary] }
    return effectiveMCU == .library ? [.mcuLibrary] : robot.motion?.images.first?.files ?? []
  }
  var linuxFiles: [SetupFile] {
    if usesWholeRobot { return [] }
    return effectiveAP == .library ? [.navigationLibrary] : linuxChoice?.files ?? []
  }
  var offersMapSaving: Bool { linuxChoice?.mapSaving == true }

  mutating func choose(_ option: LinuxOption) {
    linuxForm = option.form
    choose(ap: option.source)
  }

  /// Choose the Linux processor; the MCU follows where the two must match.
  mutating func choose(ap next: ApSource) {
    ap = next
    let offered = robot.offered
    if !offered.contains(Processors(mcu: mcu, ap: ap)), let set = offered.first(where: { $0.ap == next }) {
      mcu = set.mcu
    }
  }

  /// Choose the MCU; the Linux processor follows where the two must match.
  mutating func choose(mcu next: McuSource) {
    mcu = next
    let offered = robot.offered
    if !offered.contains(Processors(mcu: mcu, ap: ap)), let set = offered.first(where: { $0.mcu == next }) {
      ap = set.ap
    }
  }

  /// What the screen says about the image chosen for the Linux processor.
  var flashWarning: String? {
    linuxFiles.first.flatMap { self[chosen: $0] } != nil ? linuxChoice?.warning : nil
  }

  /// The user's own file for `slot`, nil while the bundle's is used.
  subscript(chosen slot: SetupFile) -> URL? {
    get {
      switch slot {
      case .robotLibrary: robotFirmware[robot]
      case .mcuLibrary: usesFirmware ? mcuFirmware[robot] : mcuNode
      case .navigationLibrary: usesFirmware ? navigationFirmware[robot] : apNode
      case .mcuImage: mcuImage
      case .bootDirectory: bootDirectory
      case .linuxImage: linuxImage
      case .kernel: kernel
      }
    }
    set {
      switch slot {
      case .robotLibrary: robotFirmware[robot] = newValue
      case .mcuLibrary: if usesFirmware { mcuFirmware[robot] = newValue } else { mcuNode = newValue }
      case .navigationLibrary:
        if usesFirmware { navigationFirmware[robot] = newValue } else { apNode = newValue }
      case .mcuImage: mcuImage = newValue
      case .bootDirectory: bootDirectory = newValue
      case .linuxImage: linuxImage = newValue
      case .kernel: kernel = newValue
      }
    }
  }

  func bundledFile(_ slot: SetupFile, _ bundled: BundledImages) -> URL? {
    /// The example firmware the engine offers for this slot.
    func offered(_ slot: String?) -> URL? {
      slot.flatMap { robot.engine?.offered[$0] }.map { URL(fileURLWithPath: $0) }
    }
    let single = robot.motion == nil
    return switch slot {
    case .robotLibrary: offered("all")
    case .mcuLibrary:
      usesFirmware ? offered(robot.motion?.slot) : bundled.example(SetupFile.exampleBoardMCU)
    case .navigationLibrary:
      usesFirmware
        ? offered(robot.linux?.slot) : single ? nil : bundled.example(SetupFile.exampleBoardAP)
    case .mcuImage: bundled.firmware.map { URL(fileURLWithPath: $0) }
    case .bootDirectory: bundled.linuxRoot.map { URL(fileURLWithPath: $0, isDirectory: true) }
    case .linuxImage, .kernel: nil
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
    let noFlash = L.errorNoFlash
    let noMCU = L.errorNoMcuLibrary
    let noNavigation = L.errorNoNavLibrary

    guard robot.engine != nil else {
      throw Refusal(robot.problem ?? L.errorRobotDescription)
    }
    if usesFirmware {
      var libraries = [NativeRuntime.Library]()
      if usesWholeRobot {
        libraries.append(.init(slot: "all", path: try need(.robotLibrary, L.errorNoRobotLibrary).path))
      } else {
        if let motion = robot.motion {
          libraries.append(.init(slot: motion.slot, path: try need(.mcuLibrary, noMCU).path))
        }
        if let linux = robot.linux {
          libraries.append(.init(slot: linux.slot, path: try need(.navigationLibrary, noNavigation).path))
        }
      }
      return .firmware(libraries, sceneCommand: scene, seconds: 0, robot: robot.value)
    }
    if isBench {
      return .bench(image: try read(need(.mcuImage, noFlash)), ramKiB: 64, robot: robot.value)
    }

    let frameworks = bundled.frameworks ?? URL(fileURLWithPath: "/")
    var apSlot: NativeRuntime.Processor?
    var root = bundled.linuxRoot ?? ""
    var image: String?
    if effectiveAP == .library {
      apSlot = .library(try need(.navigationLibrary, noNavigation))
    } else {
      if linuxFiles.contains(.linuxImage) {
        image = try need(.linuxImage, L.errorNoLinuxImage).path
        root = ""
      } else {
        root = try need(.bootDirectory, L.errorNoBoot).path
      }
      if linuxFiles.contains(.kernel) { apSlot = self[chosen: .kernel].map { .image($0) } }
    }
    var mcuSlot: NativeRuntime.Processor?
    if effectiveMCU == .library {
      mcuSlot = .library(try need(.mcuLibrary, noMCU))
    } else if let mcuImage {
      mcuSlot = .image(mcuImage)
    } else if bundled.firmware == nil {
      throw Refusal(noFlash)
    }
    return .board(NativeRuntime.Board(
      root: root, kernel: nil, firmware: bundled.firmware ?? "", sceneCommand: scene,
      unicornLibrary: frameworks.appendingPathComponent("libunicorn.2.dylib").path,
      shimDirectory: frameworks.path, ap: apSlot, mcu: mcuSlot, robot: robot.value,
      mapSaving: mapSaving && offersMapSaving, linuxImage: image))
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
    case .standard: L.settingsSceneDefault
    case .smallRoom: L.settingsSceneRoom
    case .other: L.settingsSceneOther
    }
  }

  /// The copy in the app bundle, else the checkout's.
  func url(resources: URL? = Bundle.main.resourceURL) -> URL? {
    let paths: (bundle: String, checkout: String)
    switch self {
    case .standard: paths = ("scenes/default/house.json", "scenes/default/house.json")
    case .smallRoom:
      paths = ("scenes/room.json", "scenes/room.json")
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
