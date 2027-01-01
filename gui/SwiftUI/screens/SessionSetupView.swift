// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// The next session in three steps: scene, robot, processors. It is reached
/// from the robot's name in the window title and from the Simulation menu.
/// Nothing changes until "Start session". The robot's and processors' rows are
/// the run's to say (`SetupForm`); this draws them.
struct SessionSetupSheet: View {
  let ui: RobotUI
  let run: RobotRun
  @ObservedObject var scenes: SceneLibrary
  @Environment(\.dismiss) private var dismiss
  @State private var form: SetupForm?
  /// Why the last change was refused.
  @State private var problem: String?
  /// A scene picked here; nil keeps the app's choice.
  @State private var scene: URL?
  /// "Other scene file" chosen, before a file is picked.
  @State private var choosingOther = false
  /// Saved board paths exist, and the last word about them.
  @State private var hasSaved = false
  @State private var pathsNote = ""
  @State private var confirmingRemoval = false
  @State private var showsChipId = false
  /// The chosen files that are gone.
  @State private var gone = Set<String>()

  private var chosenPaths: [String] { (form?.files ?? []).map(\.path).filter { !$0.isEmpty } }

  /// A file of this session's that is gone, in words.
  private var missing: String? {
    chosenPaths.first { gone.contains($0) }.map { L.errorMissingFile(file: $0) }
  }

  private func change(_ change: Any) {
    do {
      try run.changeForm(change)
      problem = nil
    } catch { problem = error.localizedDescription }
    form = run.form
  }

  /// A new draft, with the robot's description that was dropped on the window.
  private func open() {
    change("open")
    guard let picked = ui.pickedRobot else { return }
    if let why = picked.problem {
      problem = why
    } else {
      change(["robot_file": picked.path])
    }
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

  /// A toggle or picker of the draft, whose setting is a change.
  private func binding<T>(_ value: T, _ change: @escaping (T) -> Any) -> Binding<T> {
    Binding(get: { value }, set: { self.change(change($0)) })
  }

  var body: some View {
    let refusal = form?.refusal ?? missing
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
        if let form {
          Section(L.settingsRobotHeading) {
            if let lost = form.goneRobot { warn(lost) }
            Picker(L.settingsRobotModel, selection: binding(form.robot) { ["robot": $0] }) {
              ForEach(form.robots.indices, id: \.self) { Text(form.robots[$0]).tag($0) }
            }
          }
          Section(L.settingsProcessorsHeading) { processors(form) }
          // A file chosen before the bench was picked must stay removable.
          if !form.bench || !form.record.isEmpty { recording(form) }
          savedPaths(form)
        }
      }
      .formStyle(.grouped)
      .task(id: chosenPaths) {
        let paths = chosenPaths
        gone = await Task.detached { Set(paths.filter { !FileManager.default.fileExists(atPath: $0) }) }.value
      }
      .task(id: form?.chipId?.unread) {
        guard form?.chipId?.unread != nil, await job("chip_id") != nil else { return }
        change("chip_id_looked")
      }
      .task { hasSaved = await job(["board": "present"]).map { $0 == "true" } ?? false }
      .confirmationDialog(L.settingsPathsConfirm, isPresented: $confirmingRemoval) {
        Button(L.settingsPathsRemovePreset, role: .destructive) { removePaths() }
        Button(L.settingsPathsKeep, role: .cancel) {}
      } message: {
        Text(L.settingsPathsKeepsFiles)
      }
      Divider()
      HStack(spacing: 12) {
        Text(problem ?? refusal ?? (run.running ? L.settingsGoesOn : ""))
          .font(.caption).foregroundStyle(.secondary)
          .fixedSize(horizontal: false, vertical: true)
          .frame(maxWidth: .infinity, alignment: .leading)
        Button(L.btnCancel) { dismiss() }.keyboardShortcut(.cancelAction)
        Button(L.btnStartSession) {
          ui.startSession(scene: scene)
          dismiss()
        }
        .keyboardShortcut(.defaultAction)
        .disabled(form == nil || refusal != nil)
      }
      .padding(.horizontal, 20).padding(.vertical, 14)
    }
    .frame(width: 700, height: 660)
    .onAppear { open() }
    .onDisappear { ui.pickedRobot = nil }
  }

  private func recording(_ form: SetupForm) -> some View {
    Section(L.settingsRecording) {
      let chosen = form.record.isEmpty ? nil : form.record
      row(L.settingsNewRecording, chosen ?? L.settingsRecordAutomatic, help: chosen) {
        if chosen != nil {
          Button(L.btnUseDefault) { change(["record": ""]) }
            .accessibilityLabel(Text("\(L.btnUseDefault): \(L.settingsNewRecording)"))
        }
        Button(L.btnBrowse) { chooseRecording() }
          .accessibilityLabel(Text(L.btnBrowseFor(field: L.settingsNewRecording)))
      }
      if form.board {
        Picker(L.settingsDetail, selection: binding(form.power) { ["power": $0] }) {
          Text(L.settingsDetailStandard).tag(false)
          Text(L.settingsRecordPower).tag(true)
        }
      }
    }
  }

  private func savedPaths(_ form: SetupForm) -> some View {
    Section {
      if form.board {
        row(L.settingsPathsRow, L.settingsPathsSaveTip) {
          Button(L.settingsPathsSave) { savePaths() }.disabled(form.refusal != nil)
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

  /// Work on files, done off the main thread; a refusal is said under the
  /// saved paths.
  private func job(_ what: Any) async -> String? {
    guard let job = run.handle.job(what) else { return nil }
    switch await Task.detached(operation: { job.result() }).value {
    case .success(let text): return text
    case .failure(let why):
      pathsNote = why.localizedDescription
      return nil
    }
  }

  private func savePaths() {
    guard let scene = chosenScene else { return pathsNote = L.errorNoScene }
    Task {
      guard await job(["board": ["save": ["scene": scene.path]]]) != nil else { return }
      hasSaved = true
      pathsNote = L.settingsPathsSaved
    }
  }

  private func loadPaths() {
    Task {
      guard let text = await job(["board": "load"]) else { return }
      let saved = (try? JSONSerialization.jsonObject(with: Data(text.utf8))) as? [String: Any]
      // A built-in robot was read at the start; why a file cannot be read,
      // the form says when it takes the paths.
      if let robot = saved?["robot"] as? String, !robot.isEmpty, RobotRecord.named(robot) == nil {
        _ = await run.readDescription(robot)
      }
      change(["loaded": text])
      if let path = saved?["scene"] as? String, !path.isEmpty { scene = URL(fileURLWithPath: path) }
      choosingOther = false
      if problem == nil { pathsNote = L.settingsPathsLoaded }
    }
  }

  private func removePaths() {
    Task {
      guard await job(["board": "remove"]) != nil else { return }
      hasSaved = false
      pathsNote = L.settingsPathsRemoved
    }
  }

  private func chooseRecording() {
    let panel = NSSavePanel()
    panel.title = L.settingsNewRecording
    panel.message = L.settingsRecordHint
    LibraryWords.bundled?.shell()?.recording.offer(in: panel)
    // The panel holds its delegate weakly.
    let newOnly = NewRecordingOnly()
    panel.delegate = newOnly
    defer { withExtendedLifetime(newOnly) {} }
    if panel.runModal() == .OK, let url = panel.url { change(["record": url.path]) }
  }

  @ViewBuilder private func processors(_ form: SetupForm) -> some View {
    if let only = form.librariesOnly {
      Text(only).font(.caption).foregroundStyle(.secondary)
    }
    if let whole = form.wholeRobot {
      Toggle(L.settingsWholeLibrary, isOn: binding(whole) { ["whole_robot": $0] })
    }
    ForEach(Array(form.rows.enumerated()), id: \.offset) { index, processor in
      Picker(processor.title, selection: binding(processor.selected) { ["processor": [index, $0]] }) {
        ForEach(processor.options.indices, id: \.self) { Text(processor.options[$0]).tag($0) }
      }
      .disabled(processor.options.count < 2)
      ForEach(form.files.filter { $0.row == index }) { fileRow($0) }
      if let cpu = form.cpu, !processor.motion { cpuRow(cpu) }
      // The ID is the Linux chip's: under its image or directory.
      if let chip = form.chipId, !processor.motion { chipIdRow(chip) }
    }
    if let saving = form.mapSaving {
      Toggle(isOn: binding(saving) { ["map_saving": $0] }) {
        Text(L.settingsMapSaving)
        Text(L.settingsMapSavingNote)
      }
    }
    if let onBoard = form.libraryBoard {
      Toggle(isOn: binding(onBoard) { ["library_board": $0] }) {
        Text(L.settingsLibraryBoard)
        Text(L.settingsLibraryBoardNote)
      }
    }
  }

  @ViewBuilder private func cpuRow(_ cpu: SetupForm.Cpu) -> some View {
    Picker(selection: binding(cpu.selected) { ["cpu": $0] }) {
      ForEach(cpu.options.indices, id: \.self) { Text(cpu.options[$0]).tag($0) }
    } label: {
      Text(cpu.title)
      Text(cpu.help).fixedSize(horizontal: false, vertical: true)
      if let refused = cpu.refused {
        Text(refused).fixedSize(horizontal: false, vertical: true)
      }
    }
  }

  private func chipIdRow(_ chip: SetupForm.ChipId) -> some View {
    let text = binding(chip.text) { ["chip_id": $0] }
    return LabeledContent {
      HStack(spacing: 8) {
        Group {
          if showsChipId {
            TextField(L.settingsChipId, text: text)
          } else {
            SecureField(L.settingsChipId, text: text)
          }
        }
        .labelsHidden()
        .font(.body.monospaced())
        .textFieldStyle(.roundedBorder)
        .frame(width: 280)
        Toggle(isOn: $showsChipId) {
          Image(systemName: showsChipId ? "eye.slash" : "eye")
        }
        .toggleStyle(.button)
        .help(L.settingsChipIdShow)
        .accessibilityLabel(Text(L.settingsChipIdShow))
      }
    } label: {
      Text(L.settingsChipId)
      if chip.wrong {
        Label(chip.note, systemImage: "exclamationmark.triangle")
          .fixedSize(horizontal: false, vertical: true)
      } else if !chip.note.isEmpty {
        Text(chip.note).fixedSize(horizontal: false, vertical: true)
      }
    }
  }

  private func fileRow(_ field: SetupForm.Field) -> some View {
    let lost = gone.contains(field.path) ? L.errorMissingFile(file: field.path) : nil
    return row(field.title, field.value, help: field.path.isEmpty ? nil : field.path, warning: lost ?? field.warning) {
      if let back = field.back {
        Button(back) { change(["back": field.file]) }
          .accessibilityLabel(Text("\(back): \(field.title)"))
      }
      Button(L.btnBrowse) {
        browse(
          field.title, type: field.library ? UTType(filenameExtension: "dylib") : nil,
          directory: field.directory
        ) { change(["file": [field.file, $0.path]]) }
      }
      .accessibilityLabel(Text(L.btnBrowseFor(field: field.title)))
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
