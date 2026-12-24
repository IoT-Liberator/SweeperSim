// SPDX-License-Identifier: Apache-2.0
import AppKit
import Foundation
import UniformTypeIdentifiers

/// The scenes the app offers and the one in use. Configured into the bundle
/// at build time: `DefaultScene` (the default) and the optional
/// `SceneReferences` list. Added at run time with Open Scene…, remembered
/// between launches in the app's defaults, as is the choice. A copy of the
/// app run outside a bundle (the command-line checks) takes `SWEEPERSIM_SCENE`
/// as its default scene.
@MainActor final class SceneLibrary: ObservableObject {
  struct Entry: Identifiable, Hashable {
    let url: URL
    /// Configured into the bundle, or opened by the user.
    let configured: Bool
    /// The scene's `name` member, else its file name.
    let title: String
    var id: String { url.path }

    init(url: URL, configured: Bool) {
      self.url = url
      self.configured = configured
      let members = (try? Data(contentsOf: url)).flatMap { try? JSONSerialization.jsonObject(with: $0) }
      let name = (members as? [String: Any])?["name"] as? String
      title = name.flatMap { $0.isEmpty ? nil : $0 } ?? url.deletingPathExtension().lastPathComponent
    }
  }

  static let shared = SceneLibrary()
  static let currentKey = "SceneCurrent"
  static let openedKey = "SceneOpened"
  /// Opened scenes kept in the list, newest first.
  static let openedLimit = 12

  @Published private(set) var entries = [Entry]()
  @Published private(set) var current: URL?
  private let configured: [URL]
  private let defaults: UserDefaults

  init(
    bundle: Bundle = .main, defaults: UserDefaults = .standard,
    environment: [String: String] = ProcessInfo.processInfo.environment
  ) {
    self.defaults = defaults
    var list = [URL]()
    func add(_ path: String?) {
      guard let path, !path.isEmpty else { return }
      let url = URL(fileURLWithPath: path).standardizedFileURL
      if !list.contains(url) { list.append(url) }
    }
    if let path = bundle.object(forInfoDictionaryKey: "DefaultScene") as? String, !path.isEmpty {
      add(path)
    } else {
      add(environment["SWEEPERSIM_SCENE"])
      add(bundle.url(forResource: "house", withExtension: "json", subdirectory: "scenes/default")?.path)
    }
    for path in bundle.object(forInfoDictionaryKey: "SceneReferences") as? [String] ?? [] { add(path) }
    configured = list
    rebuild()
    let remembered = defaults.string(forKey: Self.currentKey).map { URL(fileURLWithPath: $0) }
    if let remembered, entries.contains(where: { $0.url == remembered }),
      FileManager.default.fileExists(atPath: remembered.path)
    {
      current = remembered
    } else {
      current = configured.first
    }
  }

  private var opened: [URL] {
    (defaults.stringArray(forKey: Self.openedKey) ?? []).map { URL(fileURLWithPath: $0) }
  }

  private func rebuild() {
    entries =
      configured.map { Entry(url: $0, configured: true) }
      + opened.filter { !configured.contains($0) && FileManager.default.fileExists(atPath: $0.path) }
      .map { Entry(url: $0, configured: false) }
  }

  func select(_ url: URL) {
    guard url != current else { return }
    current = url
    defaults.set(url.path, forKey: Self.currentKey)
  }

  /// Add a scene file to the list (remembered) and use it.
  func open(_ file: URL) {
    let url = file.standardizedFileURL
    if !configured.contains(url) {
      let paths = [url.path] + opened.map(\.path).filter { $0 != url.path }
      defaults.set(Array(paths.prefix(Self.openedLimit)), forKey: Self.openedKey)
      rebuild()
    }
    select(url)
  }

  /// Take an opened scene off the list; the one in use falls back to the
  /// default. Configured scenes stay.
  func remove(_ url: URL) {
    guard !configured.contains(url) else { return }
    defaults.set(opened.map(\.path).filter { $0 != url.path }, forKey: Self.openedKey)
    rebuild()
    if current == url, let first = configured.first ?? entries.first?.url { select(first) }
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
