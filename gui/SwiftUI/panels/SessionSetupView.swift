// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// The next session in three steps: house, robot, processors. It is reached
/// from the robot's name in the window title and from the Simulation menu.
/// Nothing changes until "Start session".
struct SessionSetupSheet: View {
  let ui: RobotUI
  let run: RobotRun
  @ObservedObject var scenes: SceneLibrary
  @Environment(\.dismiss) private var dismiss
  @State private var draft: SessionSetup
  /// A scene picked here; nil keeps the app's choice.
  @State private var scene: URL?
  /// "Other scene file" chosen, before a file is picked.
  @State private var choosingOther = false
  /// From the robots read at the start: the window builds this view anew with
  /// each of its own updates.
  private let robots: [RobotChoice]

  init(ui: RobotUI, run: RobotRun, scenes: SceneLibrary) {
    self.ui = ui
    self.run = run
    self.scenes = scenes
    _draft = State(initialValue: run.setup)
    let list = RobotChoice.all
    // A robot of the command line's own stays offered.
    robots = list.contains(run.robot) ? list : list + [run.robot]
  }

  private var chosenScene: URL? { scene ?? scenes.current }

  /// The scenes that come with the app, and those it was built with.
  private var houses: [SceneLibrary.Entry] { scenes.entries.filter(\.configured) }

  /// The path of one of `houses`; nil is "Other scene file".
  private var house: Binding<String?> {
    Binding(
      get: {
        let path = chosenScene?.path
        return choosingOther || !houses.contains { $0.url.path == path } ? nil : path
      },
      set: { next in
        choosingOther = next == nil
        if let next { scene = URL(fileURLWithPath: next, isDirectory: false) }
      })
  }

  var body: some View {
    let refusal = draft.refusal(run.bundled)
    VStack(spacing: 0) {
      Text(L.settingsTitle).font(.title2.bold())
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding([.horizontal, .top], 20)
        .accessibilityAddTraits(.isHeader)
      Form {
        Section(L.settingsSceneHeading) {
          Picker(L.settingsScene, selection: house) {
            ForEach(houses) { Text($0.title).tag(String?.some($0.url.path)) }
            Text(L.settingsSceneOther).tag(String?.none)
          }
          if house.wrappedValue == nil {
            row(L.settingsSceneFile, chosenScene?.path ?? L.statusNoScene) {
              Button(L.btnBrowse) { browse(L.settingsSceneFile, type: .json) { scene = $0; choosingOther = false } }
                .accessibilityLabel(Text(L.btnBrowseFor(field: L.settingsSceneFile)))
            }
          }
        }
        Section(L.settingsRobotHeading) {
          Picker(L.settingsRobotModel, selection: $draft.robot) {
            ForEach(robots, id: \.self) { Text($0.title).tag($0) }
          }
        }
        Section(L.settingsProcessorsHeading) { processors }
      }
      .formStyle(.grouped)
      Divider()
      HStack(spacing: 12) {
        Text(refusal ?? (run.running ? L.settingsGoesOn : ""))
          .font(.caption).foregroundStyle(.secondary)
          .fixedSize(horizontal: false, vertical: true)
          .frame(maxWidth: .infinity, alignment: .leading)
        Button(L.btnCancel) { dismiss() }.keyboardShortcut(.cancelAction)
        Button(L.btnStartSession) {
          ui.startSession(draft, scene: scene)
          dismiss()
        }
        .keyboardShortcut(.defaultAction)
        .disabled(refusal != nil)
      }
      .padding(.horizontal, 20).padding(.vertical, 14)
    }
    .frame(width: 700, height: 660)
  }

  /// The title of a processor's picker, from what the engine tells of it.
  private func processorTitle(_ p: RobotCatalog.Processor) -> String {
    let name =
      switch p.linux {
      case true?: L.termLinuxCpu
      case false?: L.termMcu
      case nil: L.settingsProcessor(slot: p.slot)
      }
    let chip = [p.chip, p.core.map { "(\($0))" }].compactMap { $0 }.joined(separator: " ")
    return chip.isEmpty ? name : "\(name) · \(chip)"
  }

  @ViewBuilder private var processors: some View {
    if let only = draft.robot.engine?.librariesOnly {
      Text(only).font(.caption).foregroundStyle(.secondary)
    }
    if draft.offersWholeRobot {
      Toggle(
        L.settingsWholeLibrary,
        isOn: Binding(get: { draft.usesWholeRobot }, set: { draft.wholeRobot = $0 }))
    }
    if let motion = draft.robot.motion {
      Picker(processorTitle(motion), selection: Binding(get: { draft.effectiveMCU }, set: { draft.choose(mcu: $0) })) {
        ForEach(draft.mcuOptions, id: \.self) { Text($0.title).tag($0) }
      }
      .disabled(draft.mcuOptions.count < 2)
      ForEach(draft.mcuFiles, id: \.self) { fileRow($0) }
    }
    if let linux = draft.robot.linux {
      Picker(processorTitle(linux), selection: Binding(get: { draft.linuxOption }, set: { draft.choose($0) })) {
        ForEach(draft.apOptions, id: \.self) { Text($0.source.title($0.files)).tag($0) }
      }
      .disabled(draft.apOptions.count < 2)
    }
    if draft.effectiveAP != .none {
      ForEach(draft.linuxFiles, id: \.self) { fileRow($0) }
    }
    if draft.offersMapSaving {
      Toggle(isOn: $draft.mapSaving) {
        Text(L.settingsMapSaving)
        Text(L.settingsMapSavingNote)
      }
    }
    if draft.offersLibraryBoard {
      Toggle(isOn: $draft.libraryBoard) {
        Text(L.settingsLibraryBoard)
        Text(L.settingsLibraryBoardNote)
      }
    }
  }

  private func fileRow(_ slot: SetupFile) -> some View {
    let title =
      switch slot {
      case .robotLibrary: L.settingsRobotLibrary
      case .mcuLibrary: L.settingsMcuLibrary
      case .navigationLibrary: L.settingsLinuxLibrary
      case .mcuImage: L.settingsMcuFlash
      case .bootDirectory: L.settingsBootDirectory
      case .linuxImage: L.settingsLinuxFlash
      case .kernel: L.settingsKernel
      }
    let library = slot == .robotLibrary || slot == .mcuLibrary || slot == .navigationLibrary
    let chosen = draft[chosen: slot]
    let bundled = draft.bundledFile(slot, run.bundled)
    let shown =
      chosen?.path
      ?? bundled.map { library ? L.settingsBundledExample(name: $0.lastPathComponent) : L.settingsBundled(name: $0.lastPathComponent) }
      ?? (slot == .kernel ? L.settingsKernelDefault : L.settingsNoneSelected)
    let warning = slot == .linuxImage ? draft.flashWarning : nil
    return row(title, shown, help: (chosen ?? bundled)?.path, warning: warning) {
      if chosen != nil {
        // The kernel alone has a default that is not a bundled file.
        let reset = bundled != nil ? L.btnUseBundled : slot == .kernel ? L.btnUseDefault : L.btnClear
        Button(reset) { draft[chosen: slot] = nil }
          .accessibilityLabel(Text("\(reset): \(title)"))
      }
      Button(L.btnBrowse) {
        browse(
          title, type: library ? UTType(filenameExtension: "dylib") : nil,
          directory: slot == .bootDirectory
        ) { draft[chosen: slot] = $0 }
      }
      .accessibilityLabel(Text(L.btnBrowseFor(field: title)))
    }
  }

  private func row(
    _ title: String, _ value: String, help: String? = nil, warning: String? = nil,
    @ViewBuilder buttons: () -> some View
  ) -> some View {
    LabeledContent {
      HStack(spacing: 8) { buttons() }
    } label: {
      Text(title)
      Text(value).lineLimit(1).truncationMode(.middle).help(help ?? value)
      if let warning {
        Label(warning, systemImage: "exclamationmark.triangle")
          .fixedSize(horizontal: false, vertical: true)
      }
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
