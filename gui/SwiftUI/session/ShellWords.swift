// SPDX-License-Identifier: Apache-2.0
import AppKit
import UniformTypeIdentifiers

/// What the menus and file panels share with the other apps, as the library
/// words it (gui/mac/words.h).
struct ShellWords: Decodable {
  struct NewFile: Decodable {
    let `extension`: String
    /// The name a new file is offered under.
    let name: String

    @MainActor func offer(in panel: NSSavePanel) {
      panel.nameFieldStringValue = name
      if let type = UTType(filenameExtension: `extension`) { panel.allowedContentTypes = [type] }
    }
  }
  /// The getting-started guide of this version.
  let guide: String
  let recording, scan, transfers: NewFile
}
