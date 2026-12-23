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
    case .library: String(localized: "Native library")
    case .emulated: String(localized: "Emulated, from a flash image")
    }
  }
}

enum ApSource: CaseIterable {
  case library, emulated, none
  func title(_ files: [SetupFile]) -> String {
    switch self {
    case .library: String(localized: "Native navigation library")
    case .emulated:
      files.contains(.linuxImage)
        ? String(localized: "Emulated, from a flash image")
        : String(localized: "Emulated, from a Linux boot directory")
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
  /// The firmware profile the SIL example of the first library says it is for.
  var exampleProfile: UInt32?

  init(firmware: String?, linuxRoot: String?, frameworks: URL?, exampleProfile: UInt32? = nil) {
    self.firmware = firmware.flatMap { $0.isEmpty ? nil : $0 }
    self.linuxRoot = linuxRoot.flatMap { $0.isEmpty ? nil : $0 }
    self.frameworks = frameworks
    self.exampleProfile =
      exampleProfile ?? example(SetupFile.exampleLibrary).flatMap(BundledImages.profile)
  }

  private static func profile(of library: URL) -> UInt32? {
    typealias Profile = @convention(c) () -> UInt32
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL) else { return nil }
    defer { dlclose(handle) }
    return dlsym(handle, "sweepersim_fw_profile_v1").map { unsafeBitCast($0, to: Profile.self)() }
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
  case mcuLibrary, navigationLibrary, kernel
  case mcuImage = "flash"
  case bootDirectory = "boot_directory"
  case linuxImage = "flash_image"

  static let exampleLibrary = "libsweepersim_fw_s50.dylib"
  static let exampleBoardAP = "libsweepersim_node_s50_ap.dylib"
  /// The SIL example without a firmware profile.
  static let exampleAnyRobot = "libnative_firmware_example.dylib"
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
  /// With two libraries: each takes its processor's place on the emulated
  /// board instead of using the SIL interface.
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
  var usesSIL: Bool { bothLibraries && !(robot.boardLibraries && libraryBoard) }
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
    effectiveMCU == .library ? [.mcuLibrary] : robot.motion?.images.first?.files ?? []
  }
  var linuxFiles: [SetupFile] {
    effectiveAP == .library ? [.navigationLibrary] : linuxChoice?.files ?? []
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
      case .mcuLibrary: usesSIL ? mcuSIL[robot] : mcuNode
      case .navigationLibrary: usesSIL ? navigationSIL[robot] : apNode
      case .mcuImage: mcuImage
      case .bootDirectory: bootDirectory
      case .linuxImage: linuxImage
      case .kernel: kernel
      }
    }
    set {
      switch slot {
      case .mcuLibrary: if usesSIL { mcuSIL[robot] = newValue } else { mcuNode = newValue }
      case .navigationLibrary: if usesSIL { navigationSIL[robot] = newValue } else { apNode = newValue }
      case .mcuImage: mcuImage = newValue
      case .bootDirectory: bootDirectory = newValue
      case .linuxImage: linuxImage = newValue
      case .kernel: kernel = newValue
      }
    }
  }

  func bundledFile(_ slot: SetupFile, _ bundled: BundledImages) -> URL? {
    // The SIL example of the first library carries a firmware profile, which
    // the engine refuses for another: such a robot starts with the one without.
    let fits = !usesSIL || robot.engine?.profile == bundled.exampleProfile
    // The examples have no part for one processor that does everything.
    let single = robot.motion == nil
    return switch slot {
    case .mcuLibrary:
      bundled.example(fits ? SetupFile.exampleLibrary : SetupFile.exampleAnyRobot)
    case .navigationLibrary:
      single
        ? nil
        : bundled.example(
          !usesSIL ? SetupFile.exampleBoardAP : fits ? SetupFile.exampleLibrary : SetupFile.exampleAnyRobot)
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
    let noFlash = String(localized: "Choose an MCU flash image.")
    let noMCU = String(localized: "Choose an MCU library.")
    let noNavigation = String(localized: "Choose a navigation library.")

    guard robot.engine != nil else {
      throw Refusal(robot.problem ?? String(localized: "The robot description could not be read."))
    }
    if usesSIL {
      return .plugins(
        mcu: robot.motion == nil ? nil : try need(.mcuLibrary, noMCU).path,
        navigation: try need(.navigationLibrary, noNavigation).path,
        sceneCommand: scene, seconds: 0, robot: robot.value)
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
        image = try need(.linuxImage, String(localized: "Choose a flash image.")).path
        root = ""
      } else {
        root = try need(.bootDirectory, String(localized: "Choose a Linux boot directory.")).path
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
