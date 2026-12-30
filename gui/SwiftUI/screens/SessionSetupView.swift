// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// The next session in three steps: scene, robot, processors. It is reached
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
  /// Saved board paths exist, and the last word about them.
  @State private var hasSaved = false
  @State private var pathsNote = ""
  @State private var confirmingRemoval = false
  /// The chosen files that are gone.
  @State private var gone = Set<String>()
  /// From the robots read at the start: the window builds this view anew with
  /// each of its own updates.
  private let robots: [RobotChoice]

  init(ui: RobotUI, run: RobotRun, scenes: SceneLibrary) {
    self.ui = ui
    self.run = run
    self.scenes = scenes
    var first = run.setup
    if let picked = ui.pickedRobot { first.robot = picked }
    // A recording is one run's.
    first.record = nil
    _draft = State(initialValue: first)
    let list = RobotChoice.all
    // A robot of the command line's own stays offered.
    robots = [run.robot, ui.pickedRobot].compactMap { $0 }.reduce(list) { $0.contains($1) ? $0 : $0 + [$1] }
  }

  private var chosenPaths: [String] { SetupFile.allCases.compactMap { draft[chosen: $0]?.path } }

  /// A file of this session's that is gone, in words.
  private var missing: String? {
    (draft.mcuFiles + draft.linuxFiles).compactMap { draft[chosen: $0]?.path }
      .first { gone.contains($0) }.map { L.errorMissingFile(file: $0) }
  }

  private func warn(_ text: String) -> some View {
    Label(text, systemImage: "exclamationmark.triangle").fixedSize(horizontal: false, vertical: true)
  }

  private var chosenScene: URL? { scene ?? scenes.current }

  /// The scenes that come with the app, and those it was built with.
  private var offeredScenes: [SceneLibrary.Entry] { scenes.entries.filter(\.configured) }

  /// The path of one of `offeredScenes`; nil is "Other scene file".
  private var offeredScene: Binding<String?> {
    Binding(
      get: {
        let path = chosenScene?.path
        return choosingOther || !offeredScenes.contains { $0.url.path == path } ? nil : path
      },
      set: { next in
        choosingOther = next == nil
        if let next { scene = URL(fileURLWithPath: next, isDirectory: false) }
      })
  }

  var body: some View {
    let refusal = draft.refusal(run.bundled) ?? missing
    VStack(spacing: 0) {
      Text(L.settingsTitle).font(.title2.bold())
        .frame(maxWidth: .infinity, alignment: .leading)
        .padding([.horizontal, .top], 20)
        .accessibilityAddTraits(.isHeader)
      Form {
        Section(L.settingsSceneHeading) {
          if let lost = scenes.gone { warn(L.errorMissingFile(file: lost.path)) }
          Picker(L.settingsScene, selection: offeredScene) {
            ForEach(offeredScenes) { Text($0.title).tag(String?.some($0.url.path)) }
            Text(L.settingsSceneOther).tag(String?.none)
          }
          if offeredScene.wrappedValue == nil {
            row(L.settingsSceneFile, chosenScene?.path ?? L.statusNoScene) {
              Button(L.btnBrowse) { browse(L.settingsSceneFile, type: .json) { scene = $0; choosingOther = false } }
                .accessibilityLabel(Text(L.btnBrowseFor(field: L.settingsSceneFile)))
            }
          }
        }
        Section(L.settingsRobotHeading) {
          if let lost = ui.goneRobot { warn(L.errorMissingFile(file: lost)) }
          Picker(L.settingsRobotModel, selection: $draft.robot) {
            ForEach(robots, id: \.self) { Text($0.title).tag($0) }
          }
        }
        Section(L.settingsProcessorsHeading) { processors }
        // A file chosen before the bench was picked must stay removable.
        if !draft.isBench || draft.record != nil { recording }
        savedPaths
      }
      .formStyle(.grouped)
      .task(id: chosenPaths) {
        let paths = chosenPaths
        gone = await Task.detached { LastSession.gone(paths) }.value
      }
      .task { hasSaved = await Task.detached { FileManager.default.fileExists(atPath: SavedBoard.file.path) }.value }
      .confirmationDialog(L.settingsPathsConfirm, isPresented: $confirmingRemoval) {
        Button(L.settingsPathsRemovePreset, role: .destructive) { removePaths() }
        Button(L.settingsPathsKeep, role: .cancel) {}
      } message: {
        Text(L.settingsPathsKeepsFiles)
      }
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
    .onDisappear { ui.pickedRobot = nil }
  }

  private var recording: some View {
    Section(L.settingsRecording) {
      row(L.settingsNewRecording, draft.record?.path ?? L.settingsRecordAutomatic, help: draft.record?.path) {
        if draft.record != nil {
          Button(L.btnUseDefault) { draft.record = nil }
            .accessibilityLabel(Text("\(L.btnUseDefault): \(L.settingsNewRecording)"))
        }
        Button(L.btnBrowse) { chooseRecording() }
          .accessibilityLabel(Text(L.btnBrowseFor(field: L.settingsNewRecording)))
      }
      if draft.isBoard {
        Picker(L.settingsDetail, selection: $draft.recordPower) {
          Text(L.settingsDetailStandard).tag(false)
          Text(L.settingsRecordPower).tag(true)
        }
      }
    }
  }

  private var savedPaths: some View {
    Section {
      if draft.isBoard {
        row(L.settingsPathsRow, L.settingsPathsSaveTip) {
          Button(L.settingsPathsSave) { savePaths() }.disabled(draft.refusal(run.bundled) != nil)
        }
      }
      if hasSaved {
        row(L.settingsPathsTitle, L.settingsPathsRemoving) {
          Button(L.btnLoad) { loadPaths() }
          Button(L.settingsPathsRemovePresetMenu) { confirmingRemoval = true }
        }
      }
    } footer: {
      if !pathsNote.isEmpty { Text(pathsNote) }
    }
  }

  private func savePaths() {
    let board = SavedBoard(draft, scene: chosenScene)
    Task {
      do {
        try await Task.detached { try board.save(to: SavedBoard.file) }.value
        hasSaved = true
        pathsNote = L.settingsPathsSaved
      } catch { pathsNote = error.localizedDescription }
    }
  }

  private func loadPaths() {
    Task {
      do {
        let board = try await Task.detached { try SavedBoard.load(from: SavedBoard.file) }.value
        draft = board.setup(bundled: run.bundled)
        if let saved = board.scene { scene = saved }
        choosingOther = false
        pathsNote = L.settingsPathsLoaded
      } catch { pathsNote = error.localizedDescription }
    }
  }

  private func removePaths() {
    Task {
      do {
        try await Task.detached { try FileManager.default.removeItem(at: SavedBoard.file) }.value
        hasSaved = false
        pathsNote = L.settingsPathsRemoved
      } catch { pathsNote = error.localizedDescription }
    }
  }

  private func chooseRecording() {
    let panel = NSSavePanel()
    panel.title = L.settingsNewRecording
    panel.message = L.settingsRecordHint
    FinishedRows.bundled?.shell()?.recording.offer(in: panel)
    // The panel holds its delegate weakly.
    let newOnly = NewRecordingOnly()
    panel.delegate = newOnly
    defer { withExtendedLifetime(newOnly) {} }
    if panel.runModal() == .OK, let url = panel.url { draft.record = url }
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
    let lost = chosen.map { gone.contains($0.path) ? L.errorMissingFile(file: $0.path) : nil } ?? nil
    let warning = lost ?? (slot == .linuxImage ? draft.flashWarning : nil)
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
