// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The robot and its processors' files as the last session had them, offered
/// again at the next start and never started by itself. Kept as "Save paths"
/// keeps a board, in a file of its own.
struct LastSession {
  let board: SavedBoard
  /// The robot's description of the user's own that is gone.
  let goneRobot: String?

  static var file: URL { SavedBoard.file.deletingLastPathComponent().appendingPathComponent("last-session.json") }

  /// Reads the disk, the user's description too: not for the thread that draws.
  /// Nil without one, or with one that cannot be read.
  static func read(from file: URL) -> LastSession? {
    guard let board = try? SavedBoard.load(from: file) else { return nil }
    let builtIn = RobotRecord.all.contains { RobotCatalog.key($0.name) == RobotCatalog.key(board.robot) }
    if !builtIn {
      guard FileManager.default.fileExists(atPath: board.robot) else {
        return LastSession(board: board, goneRobot: board.robot)
      }
      _ = try? RobotCatalog.reread(board.robot)
    }
    return LastSession(board: board, goneRobot: nil)
  }

  /// What to offer; nil where the robot is gone.
  @MainActor func setup(bundled: BundledImages) -> SessionSetup? {
    goneRobot == nil ? board.setup(bundled: bundled) : nil
  }

  /// Keep `setup` for the next start. The scene is remembered by the scenes.
  @discardableResult static func keep(_ setup: SessionSetup, in file: URL) -> Task<Void, Never> {
    let board = SavedBoard(setup, scene: nil)
    return Task.detached(priority: .utility) { try? board.save(to: file) }
  }

  /// Those of the files chosen that are gone. Reads the disk: not for the
  /// thread that draws.
  static func gone(_ paths: [String]) -> Set<String> {
    Set(paths.filter { !FileManager.default.fileExists(atPath: $0) })
  }
}
