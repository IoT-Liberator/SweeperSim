// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// The next session in three steps: house, robot, processors. It is reached
/// from the robot's name in the window title and from the Simulation menu.
/// Nothing changes until "Start session".
struct SessionSetupSheet: View {
  let ui: RobotUI
  /// Not observed: a run publishes many times a second, and a redraw each time
  /// would disturb an open menu.
  let run: LinuxRun
  @State private var running: Bool
  @ObservedObject var scenes: SceneLibrary
  @Environment(\.dismiss) private var dismiss
  @State private var draft: SessionSetup
  /// A scene picked here; nil keeps the app's choice.
  @State private var scene: URL?
  /// "Other scene file" chosen, before a file is picked.
  @State private var choosingOther = false

  private enum L {
    static let title = Strings.sessionSettings
    static let house = String(localized: "1 · House")
    static let housePicker = String(localized: "House")
    static let sceneFile = String(localized: "Scene file")
    static let noScene = String(localized: "No scene selected")
    static let robot = String(localized: "2 · Robot")
    static let robotPicker = String(localized: "Robot model")
    static let processors = String(localized: "3 · Processors")
    static let mcu = String(localized: "MCU · STM32F103 (Cortex-M3)")
    static let ap = String(localized: "Linux processor · Allwinner R16 (Cortex-A7)")
    static let librariesOnly = String(
      localized: "This robot runs native libraries only; emulated processors exist for the Roborock S50.")
    static let libraryBoard = String(localized: "Connect the libraries through the emulated board")
    static let libraryBoardNote = String(
      localized: "Off: the libraries use the SIL interface. On: each takes its processor's place on the S50 board.")
    static let mcuLibrary = String(localized: "MCU library")
    static let navigationLibrary = String(localized: "Navigation library")
    static let flash = String(localized: "STM32 flash image")
    static let boot = String(localized: "Linux boot directory")
    static let kernel = String(localized: "Linux kernel (optional)")
    static let kernelDefault = String(localized: "The boot directory's own")
    static let none = String(localized: "None selected")
    static let browse = String(localized: "Browse…")
    static let useBundled = String(localized: "Use Bundled")
    static let useDefault = String(localized: "Use Default")
    static func bundled(_ name: String) -> String { String(localized: "Bundled: \(name)") }
    static func example(_ name: String) -> String { String(localized: "Bundled example: \(name)") }
    static let mapSaving = String(localized: "Map saving")
    static let mapSavingNote = String(
      localized: "The robot keeps its map and divides it into rooms after a full cleaning that ends on the dock.")
    static let goesOn = String(localized: "The current simulation continues until you start a new session.")
    static let cancel = String(localized: "Cancel")
    static let start = String(localized: "Start session")
  }

  init(ui: RobotUI, run: LinuxRun, scenes: SceneLibrary) {
    self.ui = ui
    self.run = run
    self.scenes = scenes
    _draft = State(initialValue: run.setup)
    _running = State(initialValue: run.running)
  }

  private var chosenScene: URL? { scene ?? scenes.current }

  private var house: Binding<House> {
    Binding(
      get: { choosingOther ? .other : House.of(chosenScene) },
      set: { next in
        choosingOther = next == .other
        if let url = next.url() { scene = url }
      })
  }

  private var robots: [RobotChoice] {
    let list = RobotChoice.all
    // A robot of the command line's own stays offered.
    return list.contains(run.robot) ? list : list + [run.robot]
  }

  var body: some View {
    let refusal = draft.refusal(run.bundled)
    VStack(spacing: 0) {
      Text(L.title).font(.title2.bold())
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding([.horizontal, .top], 20)
        .accessibilityAddTraits(.isHeader)
      Form {
        Section(L.house) {
          Picker(L.housePicker, selection: house) {
            ForEach(House.allCases, id: \.self) { house in
              Text(house.title).tag(house)
                .selectionDisabled(house != .other && house.url() == nil)
            }
          }
          if house.wrappedValue == .other {
            row(L.sceneFile, chosenScene?.path ?? L.noScene) {
              Button(L.browse) { browse(L.sceneFile, type: .json) { scene = $0; choosingOther = false } }
                .accessibilityLabel(Text("\(L.browse) \(L.sceneFile)"))
            }
          }
        }
        Section(L.robot) {
          Picker(L.robotPicker, selection: $draft.robot) {
            ForEach(robots, id: \.self) { Text($0.title).tag($0) }
          }
        }
        Section(L.processors) { processors }
      }
      .formStyle(.grouped)
      Divider()
      HStack(spacing: 12) {
        Text(refusal ?? (running ? L.goesOn : ""))
          .font(.caption).foregroundStyle(.secondary)
          .fixedSize(horizontal: false, vertical: true)
          .frame(maxWidth: .infinity, alignment: .leading)
        Button(L.cancel) { dismiss() }.keyboardShortcut(.cancelAction)
        Button(L.start) {
          ui.startSession(draft, scene: scene)
          dismiss()
        }
        .keyboardShortcut(.defaultAction)
        .disabled(refusal != nil)
      }
      .padding(.horizontal, 20).padding(.vertical, 14)
    }
    .frame(width: 700, height: 660)
    .onReceive(run.$running.removeDuplicates()) { running = $0 }
  }

  @ViewBuilder private var processors: some View {
    let s50 = draft.robot.isS50
    if !s50 {
      Text(L.librariesOnly).font(.caption).foregroundStyle(.secondary)
    }
    Picker(L.mcu, selection: Binding(get: { draft.effectiveMCU }, set: { draft.mcu = $0 })) {
      ForEach(McuSource.allCases, id: \.self) { Text($0.title).tag($0) }
    }
    .disabled(!s50)
    fileRow(draft.effectiveMCU == .library ? .mcuLibrary : .flash)
    Picker(L.ap, selection: Binding(get: { draft.effectiveAP }, set: { draft.choose(ap: $0) })) {
      ForEach(ApSource.allCases, id: \.self) { Text($0.title).tag($0) }
    }
    .disabled(!s50)
    switch draft.effectiveAP {
    case .library: fileRow(.navigationLibrary)
    case .emulated:
      fileRow(.bootDirectory)
      fileRow(.kernel)
      Toggle(isOn: $draft.mapSaving) {
        Text(L.mapSaving)
        Text(L.mapSavingNote)
      }
    case .none: EmptyView()
    }
    if s50 && draft.bothLibraries {
      Toggle(isOn: $draft.libraryBoard) {
        Text(L.libraryBoard)
        Text(L.libraryBoardNote)
      }
    }
  }

  private func fileRow(_ slot: SetupFile) -> some View {
    let title =
      switch slot {
      case .mcuLibrary: L.mcuLibrary
      case .navigationLibrary: L.navigationLibrary
      case .flash: L.flash
      case .bootDirectory: L.boot
      case .kernel: L.kernel
      }
    let library = slot == .mcuLibrary || slot == .navigationLibrary
    let chosen = draft[chosen: slot]
    let bundled = draft.bundledFile(slot, run.bundled)
    let shown =
      chosen?.path
      ?? bundled.map { library ? L.example($0.lastPathComponent) : L.bundled($0.lastPathComponent) }
      ?? (slot == .kernel ? L.kernelDefault : L.none)
    return row(title, shown, help: (chosen ?? bundled)?.path) {
      if chosen != nil {
        Button(bundled == nil ? L.useDefault : L.useBundled) { draft[chosen: slot] = nil }
          .accessibilityLabel(Text("\(bundled == nil ? L.useDefault : L.useBundled): \(title)"))
      }
      Button(L.browse) {
        browse(
          title, type: library ? UTType(filenameExtension: "dylib") : nil,
          directory: slot == .bootDirectory
        ) { draft[chosen: slot] = $0 }
      }
      .accessibilityLabel(Text("\(L.browse) \(title)"))
    }
  }

  private func row(
    _ title: String, _ value: String, help: String? = nil, @ViewBuilder buttons: () -> some View
  ) -> some View {
    LabeledContent {
      HStack(spacing: 8) { buttons() }
    } label: {
      Text(title)
      Text(value).lineLimit(1).truncationMode(.middle).help(help ?? value)
    }
  }

  private func browse(
    _ title: String, type: UTType?, directory: Bool = false, use: (URL) -> Void
  ) {
    let panel = NSOpenPanel()
    panel.title = title
    panel.message = title
    panel.allowsMultipleSelection = false
    panel.canChooseFiles = !directory
    panel.canChooseDirectories = directory
    if let type { panel.allowedContentTypes = [type] }
    if panel.runModal() == .OK, let url = panel.url { use(url) }
  }
}
