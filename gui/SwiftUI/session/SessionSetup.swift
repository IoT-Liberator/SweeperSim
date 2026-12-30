// SPDX-License-Identifier: Apache-2.0
import Foundation

// What the three-step session screen chooses (the scene is `SceneLibrary`'s
// choice; the robot and the two processors are here), and what the session is
// asked to run for it.

/// What a session is asked to run: the settings of `sweepersim_app_do_v1`'s
/// "start".
struct SessionRequest: Equatable, Sendable {
  enum Kind: Sendable {
    /// The emulated board.
    case board
    /// Firmware libraries on this computer.
    case firmware
    /// The MCU alone, driven by hand.
    case bench
  }
  var kind: Kind
  var robot: String
  var scene: URL
  /// The maker's or the user's own MCU image.
  var flash: URL?
  /// The emulated Linux: its boot directory and kernel, or its flash image.
  var boot, kernel, linuxImage: URL?
  /// Libraries: one for the whole robot, or each in its processor's place.
  var whole, mcu, nav: URL?
  /// The navigation library takes the Linux processor's place on the board.
  var linuxLibrary = false
  var mapSaving = false
  /// A new telemetry file of the user's own; nil records where runs are recorded.
  var record: URL?
  /// The electrical channels of an emulated board too.
  var recordPower = false

  var json: [String: Any] {
    var json: [String: Any] = [
      "robot": robot, "scene": scene.path, "linux_library": linuxLibrary, "map_saving": mapSaving,
      "power": recordPower,
    ]
    let files = [
      ("flash", flash), ("boot", boot), ("kernel", kernel), ("linux_image", linuxImage), ("whole", whole),
      ("mcu", mcu), ("nav", nav), ("record", record),
    ]
    for (key, file) in files { json[key] = file?.path }
    return json
  }
}

/// A robot of `robots/registry.tsv`, or the one the command line names.
struct RobotChoice: Hashable {
  /// What the engine is given: a model name, or what `--robot` said.
  let value: String
  /// The SDF model name.
  let model: String
  let title: String
  /// The description's file, beside which its mesh files lie.
  let description: URL
  /// What the engine lists for it; nil when its description cannot be read,
  /// with the engine's reason.
  let engine: RobotCatalog.Robot?
  private(set) var problem: String?
  /// The description of the user's own, nil for a built-in robot.
  private(set) var file: String?
  /// What makes two choices the same robot.
  private let key: String

  private init(_ record: RobotRecord, value: String? = nil, listed: [RobotCatalog.Robot]) {
    self.value = value ?? record.name
    model = record.name
    title = record.title
    description = record.description
    engine = listed.first { $0.name == record.name }
    key = record.name
  }

  /// A description of the user's own.
  private init(file value: String) {
    self.value = value
    file = value
    var listed: RobotCatalog.Robot?
    do {
      listed = try RobotCatalog.robot(value)
    } catch { problem = error.localizedDescription }
    engine = listed
    model = listed?.name ?? value
    description = URL(fileURLWithPath: value)
    title = URL(fileURLWithPath: value).lastPathComponent
    key = value
  }

  private static func listed() -> [RobotCatalog.Robot] {
    (try? RobotCatalog.builtIn.get()) ?? []
  }

  static var all: [RobotChoice] {
    let listed = listed()
    return RobotRecord.all.map { RobotChoice($0, listed: listed) }
  }

  /// The robot of `--robot` or `SWEEPERSIM_ROBOT`; without one, the first of
  /// the list.
  static func resolve(_ value: String?) -> RobotChoice {
    guard let value else { return all[0] }
    if let record = RobotRecord.all.first(where: { RobotCatalog.key($0.name) == RobotCatalog.key(value) }) { return RobotChoice(record, value: value, listed: listed()) }
    return RobotChoice(file: value)
  }

  /// The navigating processor, and the one that only drives, if there is one.
  var linux: RobotCatalog.Processor? { engine?.processors.first { $0.role != .motion } }
  /// The forms of the Linux processor's image this app knows.
  var linuxImages: [RobotCatalog.Form] { (linux?.images ?? []).filter { !$0.files.isEmpty } }
  var motion: RobotCatalog.Processor? { engine?.processors.first { $0.role == .motion } }

  /// The engine's sets as the screen's two pickers show them. One that leaves the
  /// Linux processor out runs the MCU alone, on the bench.
  var offered: [Processors] {
    guard let engine else { return [] }
    var sets = [Processors]()
    for choice in engine.choices {
      let alone = choice["all"] == nil && linux.map { choice[$0.slot] == nil } == true
      let set = Processors(
        mcu: motion.flatMap { choice[$0.slot] } == .image ? .emulated : .library,
        ap: alone ? .none : linux.flatMap { choice[$0.slot] } == .image ? .emulated : .library)
      if !sets.contains(set) { sets.append(set) }
    }
    return sets
  }

  /// The engine takes one library as the whole robot.
  var wholeLibrary: Bool { engine?.choices.contains { $0.keys.contains("all") } ?? false }

  /// Libraries may take the processors' places on the emulated board.
  var boardLibraries: Bool {
    engine?.choices.contains { $0.values.allSatisfy { $0 == .registerLibrary } } ?? false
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

enum McuSource: String, CaseIterable, Codable {
  case library, emulated
  var title: String {
    switch self {
    case .library: L.settingsNativeLibrary
    case .emulated: L.settingsEmulatedMcu
    }
  }
}

enum ApSource: String, CaseIterable, Codable {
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

/// What the app bundle brings: the images recorded at build time.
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
}

/// A file the session needs.
enum SetupFile: String, CaseIterable, Codable {
  case robotLibrary, mcuLibrary, navigationLibrary, kernel
  case mcuImage = "flash"
  case bootDirectory = "boot_directory"
  case linuxImage = "flash_image"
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
  /// A new telemetry file for the next run; nil records where runs are recorded.
  var record: URL?
  /// The electrical channels of an emulated board too.
  var recordPower = false

  /// The session runs on the emulated board.
  var isBoard: Bool { !usesFirmware && !isBench }

  // Chosen files; without one the bundle's is used.
  private var mcuImage: URL?
  private var bootDirectory: URL?
  private var kernel: URL?
  /// The Linux image chosen, per robot: an image is a robot's own.
  private var linuxImage = [RobotChoice: URL]()
  /// The form of the Linux image chosen; nil takes the engine's first.
  private var linuxForm: RobotCatalog.Form?
  /// Register libraries on the emulated board.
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
          ? robot.linuxImages.map { LinuxOption(source: source, form: $0) }
          : [LinuxOption(source: source)]
      }
  }
  private var linuxChoice: RobotCatalog.Form? {
    guard effectiveAP == .emulated else { return nil }
    let images = robot.linuxImages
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
      case .linuxImage: linuxImage[robot]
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
      case .linuxImage: linuxImage[robot] = newValue
      case .kernel: kernel = newValue
      }
    }
  }

  func bundledFile(_ slot: SetupFile, _ bundled: BundledImages) -> URL? {
    /// The example firmware the engine offers for this slot.
    func offered(_ slot: String?) -> URL? {
      slot.flatMap { robot.engine?.offered[$0] }.map { URL(fileURLWithPath: $0) }
    }
    // On the emulated board the fields take register libraries, of which there
    // is no example.
    return switch slot {
    case .robotLibrary: offered("all")
    case .mcuLibrary: usesFirmware ? offered(robot.motion?.slot) : nil
    case .navigationLibrary: usesFirmware ? offered(robot.linux?.slot) : nil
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

  /// What the session is asked to run in `scene`.
  func request(scene: URL, bundled: BundledImages) throws -> SessionRequest {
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
    var request = SessionRequest(kind: .board, robot: robot.value, scene: scene)
    if isBench && record != nil { throw Refusal(L.errorBenchNoRecord) }
    request.record = record
    request.recordPower = recordPower && isBoard
    if usesFirmware {
      request.kind = .firmware
      if usesWholeRobot {
        request.whole = try need(.robotLibrary, L.errorNoRobotLibrary)
      } else {
        if robot.motion != nil { request.mcu = try need(.mcuLibrary, noMCU) }
        if robot.linux != nil { request.nav = try need(.navigationLibrary, noNavigation) }
      }
      return request
    }
    if isBench {
      request.kind = .bench
      if robot.motion != nil { request.flash = try need(.mcuImage, noFlash) }
      return request
    }

    request.mapSaving = mapSaving && offersMapSaving
    if robot.linux != nil {
      if effectiveAP == .library {
        request.nav = try need(.navigationLibrary, noNavigation)
        request.linuxLibrary = true
      } else if linuxFiles.contains(.linuxImage) {
        request.linuxImage = try need(.linuxImage, L.errorNoLinuxImage)
      } else {
        request.boot = try need(.bootDirectory, L.errorNoBoot)
        request.kernel = linuxFiles.contains(.kernel) ? self[chosen: .kernel] : nil
      }
    }
    if robot.motion != nil {
      if effectiveMCU == .library {
        request.mcu = try need(.mcuLibrary, noMCU)
      } else {
        request.flash = try need(.mcuImage, noFlash)
      }
    }
    return request
  }

  /// Why a session cannot start, nil when it can.
  func refusal(_ bundled: BundledImages) -> String? {
    do {
      _ = try request(scene: URL(fileURLWithPath: "/"), bundled: bundled)
      return nil
    } catch { return error.localizedDescription }
  }
}

/// The board's files and processors as "Save paths" keeps them for the account.
struct SavedBoard: Codable {
  var robot: String
  var mcu: McuSource
  var ap: ApSource
  /// The files of the Linux image's form, which tell the forms apart.
  var form: [SetupFile]
  var libraryBoard: Bool
  var mapSaving: Bool
  /// The user's own files; the bundled ones are not kept.
  var files: [SetupFile: URL]
  var scene: URL?

  init(_ setup: SessionSetup, scene: URL?) {
    robot = setup.robot.value
    mcu = setup.effectiveMCU
    ap = setup.effectiveAP
    form = setup.linuxOption.files
    libraryBoard = setup.libraryBoard
    mapSaving = setup.mapSaving
    files = [:]
    for slot in SetupFile.allCases { files[slot] = setup[chosen: slot] }
    self.scene = scene
  }

  @MainActor func setup(bundled: BundledImages) -> SessionSetup {
    var setup = SessionSetup(robot: .resolve(robot), bundled: bundled)
    setup.libraryBoard = libraryBoard
    setup.mapSaving = mapSaving
    // Only what differs from the preselection is chosen, which stays otherwise.
    if setup.effectiveMCU != mcu { setup.choose(mcu: mcu) }
    if setup.linuxOption.source != ap || setup.linuxOption.files != form {
      if let option = setup.apOptions.first(where: { $0.source == ap && $0.files == form }) {
        setup.choose(option)
      }
    }
    for (slot, file) in files { setup[chosen: slot] = file }
    return setup
  }

  /// Where the app keeps them.
  static var file: URL {
    let support = FileManager.default.urls(for: .applicationSupportDirectory, in: .userDomainMask)[0]
    return support.appendingPathComponent(Bundle.main.bundleIdentifier ?? "SweeperSim", isDirectory: true)
      .appendingPathComponent("board.json")
  }

  func save(to file: URL) throws {
    try FileManager.default.createDirectory(
      at: file.deletingLastPathComponent(), withIntermediateDirectories: true)
    try JSONEncoder().encode(self).write(to: file, options: .atomic)
  }

  static func load(from file: URL) throws -> SavedBoard {
    try JSONDecoder().decode(SavedBoard.self, from: Data(contentsOf: file))
  }
}
