// SPDX-License-Identifier: Apache-2.0
import AppKit
import Foundation
import UniformTypeIdentifiers

/// The scenes the app offers and the one in use. Configured into the bundle
/// at build time: `DefaultScene` (the default), the packaged scenes of
/// `scenes/packaged.txt` and the optional `SceneReferences` list. Added at run time with Open Scene…, remembered
/// between launches in the app's defaults, as is the choice (the Linux and Windows
/// apps keep theirs in gui/shared/src/preferences.rs). A copy of the
/// app run outside a bundle (the command-line checks) takes `SWEEPERSIM_SCENE`
/// as its default scene.
@MainActor final class SceneLibrary: ObservableObject {
  struct Entry: Identifiable, Hashable, Sendable {
    let url: URL
    /// Configured into the bundle, or opened by the user.
    let configured: Bool
    /// The scene's `name` member, else its file name.
    let title: String
    var id: String { url.path }

    nonisolated init(url: URL, configured: Bool, name: String? = nil) {
      self.url = url
      self.configured = configured
      title = name.flatMap { $0.isEmpty ? nil : $0 } ?? url.deletingPathExtension().lastPathComponent
    }
  }

  static let shared = SceneLibrary(recents: .shared)
  static let currentKey = "SceneCurrent"
  static let openedKey = "SceneOpened"
  /// Opened scenes kept in the list, newest first.
  static let openedLimit = 12

  @Published private(set) var entries = [Entry]()
  @Published private(set) var current: URL?
  /// The scene that was in use and whose file is gone, for the settings to say.
  @Published private(set) var gone: URL?
  /// The scenes the system remembers as opened lately, newest first.
  @Published private(set) var recent = [URL]()
  private let recents: NSDocumentController?
  /// Where the scenes of the bundle lie: one of them is remembered without
  /// where the app is, which may move.
  private let packagedFolder: String?
  private(set) var refresh: Task<Void, Never>?
  private let configured: [URL]
  private let defaults: UserDefaults

  init(
    bundle: Bundle = .main, defaults: UserDefaults = .standard,
    environment: [String: String] = ProcessInfo.processInfo.environment,
    recents: NSDocumentController? = nil
  ) {
    self.defaults = defaults
    self.recents = recents
    let folder = bundle.url(forResource: "packaged", withExtension: "txt", subdirectory: "scenes")?
      .deletingLastPathComponent().standardizedFileURL.path
    packagedFolder = folder
    recent = recents?.recentDocumentURLs ?? []
    var list = [URL]()
    func add(_ path: String?) {
      guard let path, !path.isEmpty else { return }
      let url = URL(fileURLWithPath: path, isDirectory: false).standardizedFileURL
      if !list.contains(url) { list.append(url) }
    }
    if let path = bundle.object(forInfoDictionaryKey: "DefaultScene") as? String, !path.isEmpty {
      add(path)
    } else {
      add(environment["SWEEPERSIM_SCENE"])
    }
    for url in Self.packaged(bundle) { add(url.path) }
    for path in bundle.object(forInfoDictionaryKey: "SceneReferences") as? [String] ?? [] { add(path) }
    configured = list
    rebuild()
    let remembered = defaults.string(forKey: Self.currentKey).map { kept in
      let path = kept.hasPrefix("/") ? kept : folder.map { "\($0)/\(kept)" } ?? kept
      return URL(fileURLWithPath: path, isDirectory: false).standardizedFileURL
    }
    current = remembered.flatMap { url in entries.contains { $0.url == url } ? url : nil } ?? configured.first
  }

  /// The scene files of the bundle's `scenes/packaged.txt`, the default first.
  private static func packaged(_ bundle: Bundle) -> [URL] {
    guard let list = bundle.url(forResource: "packaged", withExtension: "txt", subdirectory: "scenes"),
      let text = try? String(contentsOf: list, encoding: .utf8)
    else { return [] }
    return text.split(whereSeparator: \.isNewline).filter { !$0.hasPrefix("#") }
      .map { list.deletingLastPathComponent().appendingPathComponent(String($0)) }
  }

  private var opened: [URL] {
    (defaults.stringArray(forKey: Self.openedKey) ?? []).map { URL(fileURLWithPath: $0, isDirectory: false) }
  }

  private func rebuild() {
    refresh?.cancel()
    let list = configured.map { Entry(url: $0, configured: true) }
      + opened.filter { !configured.contains($0) }.map { Entry(url: $0, configured: false) }
    entries = list
    // A remembered path can point to a sleeping network volume. Present
    // filenames immediately and discard late updates after a list change.
    refresh = Task { [weak self] in
      let result = await Task.detached(priority: .utility) {
        var available = Set<URL>()
        var items = [Entry]()
        for entry in list {
          let url = entry.url
          guard FileManager.default.fileExists(atPath: url.path) else {
            if entry.configured { items.append(entry) }
            continue
          }
          available.insert(url)
          let members = (try? Data(contentsOf: url)).flatMap { try? JSONSerialization.jsonObject(with: $0) }
          let name = (members as? [String: Any])?["name"] as? String
          items.append(Entry(url: url, configured: entry.configured, name: name))
        }
        return (items, available)
      }.value
      guard !Task.isCancelled, let self else { return }
      entries = result.0
      if let current, !result.1.contains(current) {
        gone = current
        let fallback = configured.first ?? entries.first?.url
        if current != fallback { self.current = fallback }
      }
    }
  }

  func select(_ url: URL) {
    guard url != current else { return }
    current = url
    gone = nil
    var kept = url.path
    if let packagedFolder, kept.hasPrefix(packagedFolder + "/") { kept.removeFirst(packagedFolder.count + 1) }
    defaults.set(kept, forKey: Self.currentKey)
  }

  /// Add a scene file to the list (remembered) and use it.
  func open(_ file: URL) {
    let url = file.standardizedFileURL
    if !configured.contains(url) {
      let paths = [url.path] + opened.map(\.path).filter { $0 != url.path }
      defaults.set(Array(paths.prefix(Self.openedLimit)), forKey: Self.openedKey)
      rebuild()
      recents?.noteNewRecentDocumentURL(url)
      recent = recents?.recentDocumentURLs ?? []
    }
    select(url)
  }

  /// Take an opened scene off the list; the one in use falls back to the
  /// default. Configured scenes stay.
  func remove(_ url: URL) {
    guard !configured.contains(url) else { return }
    defaults.set(opened.map(\.path).filter { $0 != url.path }, forKey: Self.openedKey)
    rebuild()
    if current == url {
      if let first = entries.first?.url { select(first) }
      else { current = nil; defaults.removeObject(forKey: Self.currentKey) }
    }
  }

  /// Open Recent: a scene that is gone is said to be, not opened.
  func openRecent(_ url: URL) {
    Task {
      let there = await Task.detached { FileManager.default.fileExists(atPath: url.path) }.value
      guard !there else { return open(url) }
      let alert = NSAlert()
      alert.messageText = L.errorMissingFile(file: url.path)
      alert.runModal()
    }
  }

  func clearRecent() {
    recents?.clearRecentDocuments(nil)
    recent = []
  }

  /// Open Scene…: a file panel for a scene JSON.
  func chooseFile() {
    let panel = NSOpenPanel()
    panel.title = L.openPanelTitle
    panel.message = L.openPanelMessage
    panel.prompt = L.openPanelOpen
    panel.allowedContentTypes = [.json]
    panel.canChooseDirectories = false
    panel.allowsMultipleSelection = false
    panel.directoryURL = current?.deletingLastPathComponent()
    if panel.runModal() == .OK, let url = panel.url { open(url) }
  }
}
