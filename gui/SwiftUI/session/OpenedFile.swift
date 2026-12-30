// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What a file dropped on the window, or handed to the app, is opened as.
enum OpenedFile: Equatable {
  case scene(URL), robot(URL)

  init?(_ url: URL) {
    guard url.isFileURL else { return nil }
    switch url.pathExtension.lowercased() {
    case "json": self = .scene(url)
    case "sdf": self = .robot(url)
    default: return nil
    }
  }
}
