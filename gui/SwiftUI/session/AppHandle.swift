// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Where the app's files are, as the run's library is told them.
struct AppPlaces: Sendable {
  /// `libsweepersim_mac.dylib`.
  var library: URL
  /// The folder with `scenes`, `robots` and `Viewer`.
  var resources: URL
  /// The example libraries, and the ARM emulator with its shims.
  var libraries: URL
  /// Where runs without a chosen file are recorded.
  var recordings: URL
  /// Where the robot and files last chosen and the saved board paths are
  /// kept; nil keeps none.
  var preferences: URL?

  /// What the checks set in place of the bundle's. The folders of the first
  /// open hold for the process.
  nonisolated(unsafe) static var override: AppPlaces?

  static func current() throws -> AppPlaces {
    if let override { return override }
    guard let frameworks = Bundle.main.privateFrameworksURL, let resources = Bundle.main.resourceURL else {
      throw AppRefusal(L.errorIncompleteApp)
    }
    return AppPlaces(
      library: frameworks.appendingPathComponent("libsweepersim_mac.dylib"), resources: resources,
      libraries: frameworks, recordings: try Recordings.directory(),
      preferences: try Recordings.appFolder())
  }
}

struct AppRefusal: LocalizedError {
  let errorDescription: String?
  init(_ text: String) { errorDescription = text }
}

/// The functions of `app.h`, loaded once from the app's library.
private struct AppCalls: Sendable {
  typealias Write = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  typealias Open = @convention(c) (
    UnsafePointer<CChar>, UnsafeMutablePointer<OpaquePointer?>, Write, UnsafeMutableRawPointer?) -> Int32
  typealias Poll = @convention(c) (OpaquePointer, UnsafeMutableRawPointer) -> Void
  typealias Told = @convention(c) (OpaquePointer, UnsafePointer<CChar>, Write, UnsafeMutableRawPointer?) -> Int32
  typealias Rows = @convention(c) (OpaquePointer, UInt32, UInt64, UnsafeMutablePointer<UInt32>) -> UnsafeRawPointer?
  typealias Transfers = @convention(c) (
    OpaquePointer, UInt32, UInt64, UnsafeMutableRawPointer?, UInt32, UnsafeMutablePointer<UInt64>) -> UInt32
  typealias Pointer = @convention(c) (OpaquePointer) -> OpaquePointer?
  typealias Truth = @convention(c) (OpaquePointer, UnsafeMutablePointer<UInt64>, UnsafeMutableRawPointer) -> Int32
  typealias Free = @convention(c) (OpaquePointer) -> Void
  typealias Job = @convention(c) (OpaquePointer, UnsafePointer<CChar>) -> OpaquePointer?
  typealias Finish = @convention(c) (OpaquePointer, Write, UnsafeMutableRawPointer?) -> Int32
  typealias Read = @convention(c) (OpaquePointer?, UnsafePointer<CChar>, Write, UnsafeMutableRawPointer?) -> Int32
  typealias Diagram = @convention(c) (
    OpaquePointer?, UnsafePointer<CChar>, McuMeasure, UnsafeMutableRawPointer?, Write, UnsafeMutableRawPointer?
  ) -> Int32

  let open: Open, poll: Poll, act: Told, rows: Rows, transfers: Transfers, read: Read, diagram: Diagram
  let view: Pointer, watch: Pointer, truth: Truth, watchFree: Free, job: Job, finish: Finish, free: Free

  init(library: URL) throws {
    guard EngineLibrary.handle(library) != nil else {
      let detail = dlerror().map { String(cString: $0) } ?? library.path
      throw AppRefusal(L.errorLibrary(detail: detail))
    }
    func symbol<T>(_ name: String, _: T.Type) throws -> T {
      guard let function = EngineLibrary.symbol(name, in: library, as: T.self)
      else { throw AppRefusal(L.errorLibrary(detail: name)) }
      return function
    }
    open = try symbol("sweepersim_app_open_v1", Open.self)
    poll = try symbol("sweepersim_app_poll_v1", Poll.self)
    act = try symbol("sweepersim_app_do_v1", Told.self)
    rows = try symbol("sweepersim_app_rows_v1", Rows.self)
    transfers = try symbol("sweepersim_app_transfers_v1", Transfers.self)
    read = try symbol("sweepersim_app_read_v1", Read.self)
    diagram = try symbol("sweepersim_app_diagram_v1", Diagram.self)
    view = try symbol("sweepersim_app_view_v1", Pointer.self)
    watch = try symbol("sweepersim_app_watch_v1", Pointer.self)
    truth = try symbol("sweepersim_watch_truth_v1", Truth.self)
    watchFree = try symbol("sweepersim_watch_free_v1", Free.self)
    job = try symbol("sweepersim_app_job_v1", Job.self)
    finish = try symbol("sweepersim_job_finish_v1", Finish.self)
    free = try symbol("sweepersim_app_free_v1", Free.self)
  }

  /// What the library writes to it is appended to the `Data` behind `user`.
  static let collect: Write = { user, bytes, count in
    guard let user, let bytes, count > 0 else { return }
    user.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
  }

  /// A call that answers through `collect`.
  static func answer(_ call: (Write, UnsafeMutableRawPointer) -> Int32) -> (status: Int32, data: Data) {
    var data = Data()
    let status = withUnsafeMutablePointer(to: &data) { call(collect, $0) }
    return (status, data)
  }
}

/// The app's one handle over the session that the Linux and Windows apps run
/// on too. It belongs to the main thread, and none of its calls waits.
@MainActor final class AppHandle {
  private let calls: AppCalls
  fileprivate var handle: OpaquePointer?

  private struct Opened: @unchecked Sendable {
    let calls: AppCalls
    let handle: OpaquePointer
  }

  private init(_ opened: Opened) {
    calls = opened.calls
    handle = opened.handle
  }

  deinit { if let handle { calls.free(handle) } }

  /// Open it off the main thread; it reads the robots. `robot` is what
  /// `--robot` named.
  static func open(_ places: AppPlaces, robot: String?, bundled: BundledImages) async throws -> AppHandle {
    let language = Bundle.main.preferredLocalizations.first ?? "en"
    let opened = try await Task.detached(priority: .userInitiated) { () -> Opened in
      let calls = try AppCalls(library: places.library)
      var told = [
        "resources": places.resources.path, "libraries": places.libraries.path,
        "recordings": places.recordings.path, "language": language,
      ]
      told["preferences"] = places.preferences?.path
      told["robot"] = robot
      told["flash"] = bundled.firmware
      told["boot"] = bundled.linuxRoot
      let config = try JSONSerialization.data(withJSONObject: told)
      var made: OpaquePointer?
      let (status, why) = AppCalls.answer { out, user in
        String(decoding: config, as: UTF8.self).withCString { calls.open($0, &made, out, user) }
      }
      guard status == 0, let made else { throw AppRefusal(String(decoding: why, as: UTF8.self)) }
      return Opened(calls: calls, handle: made)
    }.value
    return AppHandle(opened)
  }

  /// Free it: a run that still goes on is told to stop.
  func close() {
    if let handle { calls.free(handle) }
    handle = nil
  }

  func poll() -> sweepersim_app_state {
    var state = sweepersim_app_state()
    if let handle { withUnsafeMutableBytes(of: &state) { calls.poll(handle, $0.baseAddress!) } }
    return state
  }

  /// One action of `sweepersim_app_do_v1`; the sentence of a refusal is thrown.
  func act(_ action: Any) throws {
    guard let handle else { return }
    let json = try JSONSerialization.data(withJSONObject: action, options: .fragmentsAllowed)
    let (status, why) = AppCalls.answer { out, user in
      String(decoding: json, as: UTF8.self).withCString { calls.act(handle, $0, out, user) }
    }
    guard status == 0 else { throw AppRefusal(String(decoding: why, as: UTF8.self)) }
  }

  /// Nil once the handle is closed, or for a refusal.
  func read<T: Decodable>(_ type: T.Type, _ what: some Encodable) -> T? {
    handle.flatMap { AppWords.read(type, what, of: $0) }
  }

  /// A copy of the rows of `kind` from the index `from` on, `Row` being the
  /// layout `app.h` gives the kind. The library lends them until the next call.
  func rows<Row>(_ kind: UInt32, from: Int = 0, as _: Row.Type = Row.self) -> [Row] {
    guard let handle else { return [] }
    var count: UInt32 = 0
    let first = calls.rows(handle, kind, UInt64(from), &count)
    return Array(UnsafeBufferPointer(start: first?.assumingMemoryBound(to: Row.self), count: Int(count)))
  }

  /// The newest `limit` transfers of a channel up to a tick, and how many are
  /// kept up to it.
  func transfers(_ channel: Int, upTo tick: UInt64, limit: Int) -> (rows: [sweepersim_transfer], upto: Int) {
    guard let handle else { return ([], 0) }
    var upto: UInt64 = 0
    _ = calls.transfers(handle, UInt32(channel), tick, nil, 0, &upto)
    let most = min(limit, Int(upto))
    guard most > 0 else { return ([], Int(upto)) }
    let rows = [sweepersim_transfer](unsafeUninitializedCapacity: most) { buffer, initialized in
      initialized = Int(
        calls.transfers(handle, UInt32(channel), tick, buffer.baseAddress, UInt32(most), &upto))
    }
    return (rows, Int(upto))
  }

  /// The run's physics view, for the reading functions of view.h; lent until
  /// the next call.
  var view: OpaquePointer? { handle.flatMap(calls.view) }

  /// The true place of whatever run the app has, for the thread that draws.
  func watch() -> TruthWatch? {
    handle.flatMap(calls.watch).map { TruthWatch(calls: calls, watch: $0) }
  }

  /// Work on files (`app.h`): a copy of what it needs, to be finished on any
  /// thread.
  func job(_ what: Any) -> AppJob? {
    guard let handle, let json = try? JSONSerialization.data(withJSONObject: what, options: .fragmentsAllowed)
    else { return nil }
    let job = String(decoding: json, as: UTF8.self).withCString { calls.job(handle, $0) }
    return job.map { AppJob(calls: calls, job: $0) }
  }
}

/// The advance width of a text of the diagram: the text, its size and its role.
typealias McuMeasure = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<CChar>?, Double, UInt32) -> Double

/// What the library words (`sweepersim_app_read_v1`), asked by name. Without a
/// handle there is no run: what is worded before the first one needs none.
enum AppWords {
  private static let calls = RobotCatalog.library.flatMap { try? AppCalls(library: $0) }

  /// The words called `name`, of what `ask` holds, before the first run.
  static func read<T: Decodable, Ask: Encodable>(_ type: T.Type, _ name: String, _ ask: Ask) -> T? {
    read(type, [name: ask], of: nil as OpaquePointer?)
  }

  /// The same of the run that `ask` numbers.
  @MainActor static func read<T: Decodable, Ask: Encodable>(
    _ type: T.Type, _ name: String, _ ask: Ask, of app: AppHandle?
  ) -> T? {
    read(type, [name: ask], of: app?.handle)
  }

  /// The MCU's diagram with its texts fitted by `measure`.
  @MainActor static func diagram<T: Decodable>(
    _ type: T.Type, _ ask: some Encodable, measure: McuMeasure, of app: AppHandle?
  ) -> T? {
    answer(type, ask) { calls, json, out, user in calls.diagram(app?.handle, json, measure, nil, out, user) }
  }

  fileprivate static func read<T: Decodable>(_ type: T.Type, _ what: some Encodable, of handle: OpaquePointer?) -> T? {
    answer(type, what) { calls, json, out, user in calls.read(handle, json, out, user) }
  }

  private static func answer<T: Decodable>(
    _ type: T.Type, _ what: some Encodable,
    _ call: (AppCalls, UnsafePointer<CChar>, AppCalls.Write, UnsafeMutableRawPointer) -> Int32
  ) -> T? {
    guard let calls, let json = try? JSONEncoder().encode(what) else { return nil }
    let (status, said) = AppCalls.answer { out, user in
      String(decoding: json, as: UTF8.self).withCString { call(calls, $0, out, user) }
    }
    return status == 0 ? try? JSONDecoder().decode(type, from: said) : nil
  }
}

/// A watch of the true place. Any thread may ask it: the library guards what
/// it reads.
final class TruthWatch: TruePlace, @unchecked Sendable {
  private let calls: AppCalls
  private let watch: OpaquePointer

  fileprivate init(calls: AppCalls, watch: OpaquePointer) {
    (self.calls, self.watch) = (calls, watch)
  }

  deinit { calls.watchFree(watch) }

  var truth: BrushTruth? {
    var run: UInt64 = 0
    var row = sweepersim_truth_v1()
    let told = withUnsafeMutableBytes(of: &row) { calls.truth(watch, &run, $0.baseAddress!) }
    return told == 1 ? BrushTruth(row, run: UInt32(truncatingIfNeeded: run)) : nil
  }
}

/// Work taken on the main thread. It owns its copy, which one thread finishes,
/// once.
final class AppJob: @unchecked Sendable {
  private let calls: AppCalls
  private var job: OpaquePointer?

  fileprivate init(calls: AppCalls, job: OpaquePointer) {
    (self.calls, self.job) = (calls, job)
  }

  deinit { _ = finish() }

  func finish() -> String? { try? result().get() }

  /// The text, or why there is none.
  func result() -> Result<String, AppRefusal> {
    guard let taken = job else { return .failure(AppRefusal("")) }
    job = nil
    let (status, said) = AppCalls.answer { calls.finish(taken, $0, $1) }
    let text = String(decoding: said, as: UTF8.self)
    return status == 0 ? .success(text) : .failure(AppRefusal(text))
  }
}
