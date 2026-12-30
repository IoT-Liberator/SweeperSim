// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The two answers of the app's library that need no run (gui/mac/words.h): the
/// labels of every robot's sensor drawing, and what the menus and file panels
/// share with the other apps.
struct FinishedRows: @unchecked Sendable {
  typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Robots = @convention(c) (
    UnsafePointer<CChar>, UnsafePointer<CChar>, Output, UnsafeMutableRawPointer
  ) -> Int32
  private typealias Shell = @convention(c) (Output, UnsafeMutableRawPointer) -> Int32

  private let robots: Robots
  private let shellCall: Shell

  /// The app's own; nil for checks, which name theirs.
  static let bundled = RobotCatalog.library.flatMap(FinishedRows.init)

  init?(_ library: URL) {
    guard let handle = AppLibrary.handle(library) else { return nil }
    func symbol<T>(_ name: String, as: T.Type) -> T? {
      dlsym(handle, "sweepersim_words_\(name)_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let robots = symbol("robots", as: Robots.self), let shell = symbol("shell", as: Shell.self)
    else { return nil }
    self.robots = robots
    shellCall = shell
  }

  /// The answer of one call, decoded; nil if it was refused.
  private func answer<T: Decodable>(_ type: T.Type, _ call: (Output, UnsafeMutableRawPointer) -> Int32) -> T? {
    var reply = Data()
    let status = withUnsafeMutablePointer(to: &reply) { reply in
      call({ user, bytes, count in
        guard let bytes else { return }
        user?.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
      }, reply)
    }
    return status == 0 ? try? JSONDecoder().decode(type, from: reply) : nil
  }

  /// The labels of every robot's sensor drawing, those of `extra` descriptions
  /// too. Reads every description: not for the thread that draws.
  func callouts(extra: [String]) -> [String: [TwinCallout]]? {
    let language = Bundle.main.preferredLocalizations.first ?? "en"
    guard let data = try? JSONEncoder().encode(extra) else { return nil }
    return answer([String: [TwinCallout]].self) { out, user in
      String(decoding: data, as: UTF8.self).withCString { json in
        language.withCString { robots(json, $0, out, user) }
      }
    }
  }

  /// What the menus and file panels share with the other apps.
  func shell() -> ShellWords? { answer(ShellWords.self) { shellCall($0, $1) } }
}
