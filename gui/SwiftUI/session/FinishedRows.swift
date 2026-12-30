// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The finished rows of the app's library (gui/mac/words.h): the values the
/// window shows, worded as the Linux and Windows apps word them. No call waits
/// or reads a file, but the one for the labels.
struct FinishedRows: @unchecked Sendable {
  typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Robots = @convention(c) (
    UnsafePointer<CChar>, UnsafePointer<CChar>, Output, UnsafeMutableRawPointer
  ) -> Int32
  private typealias Column = @convention(c) (
    UnsafeRawPointer?, UnsafeRawPointer?, UInt32, UInt64, UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer
  ) -> Int32
  private typealias JointsCall = @convention(c) (UnsafeRawPointer, UInt32, Output, UnsafeMutableRawPointer) -> Int32
  private typealias Page = @convention(c) (UnsafeRawPointer, Output, UnsafeMutableRawPointer) -> Int32

  private typealias Names = @convention(c) (UnsafePointer<CChar>, UInt32, Output, UnsafeMutableRawPointer) -> Int32

  private let robots: Robots
  private let mcuCall: Page
  private typealias FromJSON = @convention(c) (UnsafePointer<CChar>, Output, UnsafeMutableRawPointer) -> Int32
  private let runCall, mapCall: FromJSON
  private let namesCall: Names
  private typealias Shell = @convention(c) (Output, UnsafeMutableRawPointer) -> Int32
  private let shellCall: Shell
  private let columnCall: Column
  private let jointsCall: JointsCall
  private let pageCall: Page

  /// The app's own; nil for checks, which name theirs.
  static let bundled = RobotCatalog.library.flatMap(FinishedRows.init)

  init?(_ library: URL) {
    guard let handle = AppLibrary.handle(library) else { return nil }
    func symbol<T>(_ name: String, as: T.Type) -> T? {
      dlsym(handle, "sweepersim_words_\(name)_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let robots = symbol("robots", as: Robots.self), let column = symbol("column", as: Column.self),
      let joints = symbol("joints", as: JointsCall.self), let page = symbol("page", as: Page.self),
      let names = symbol("names", as: Names.self), let mcu = symbol("mcu", as: Page.self),
      let run = symbol("run", as: FromJSON.self), let map = symbol("map", as: FromJSON.self),
      let shell = symbol("shell", as: Shell.self)
    else { return nil }
    (self.robots, columnCall, jointsCall, pageCall, namesCall, mcuCall) = (robots, column, joints, page, names, mcu)
    (runCall, mapCall) = (run, map)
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

  /// What the channels and peripherals of a robot are called.
  func names(_ board: [String: String], lidar: Bool) -> ChannelNames? {
    answer(ChannelNames.self) { out, user in
      json(board).withCString { namesCall($0, lidar ? 1 : 0, out, user) }
    }
  }

  func column(
    live: sweepersim_live_v1?, bench: BenchState?, drdy: Int, recordWhole: Bool, imuBus: String?,
    dataReady: Bool, lidar: Bool
  ) -> ColumnRows? {
    var flags: UInt32 = lidar ? SWEEPERSIM_WORDS_LIDAR : 0
    if dataReady { flags |= SWEEPERSIM_WORDS_DATA_READY }
    if recordWhole { flags |= SWEEPERSIM_WORDS_RECORD_WHOLE }
    return answer(ColumnRows.self) { out, user in
      withOptionalPointer(live) { live in
        withOptionalPointer(bench?.row) { mcu in
          (imuBus ?? "").withCString { columnCall(live, mcu, flags, UInt64(drdy), $0, out, user) }
        }
      }
    }
  }

  func joints(_ sample: PhysicsV1, lidar: Bool) -> Joints {
    let flags: UInt32 = lidar ? SWEEPERSIM_WORDS_LIDAR : 0
    return answer(Joints.self) { out, user in
      withUnsafeBytes(of: sample) { jointsCall($0.baseAddress!, flags, out, user) }
    } ?? Joints()
  }

  /// A page of the details window.
  func page(_ page: DetailsPage, lidar: Bool) -> String {
    var input = sweepersim_words_page()
    input.flags = lidar ? SWEEPERSIM_WORDS_LIDAR : 0
    var (name, list) = ("", "")
    var live: sweepersim_live_v1?, bench: BenchState?, truth: sweepersim_truth_v1?
    var physics: PhysicsV1?, electrical: Electrical?
    switch page {
    case .chassis(let count, let lost, let events, let sample):
      (name, physics) = ("chassis", sample)
      (input.count, input.lost, input.events) = (UInt64(count), lost, events)
    case .motors(let row, let alone):
      (name, live, bench) = ("motors", row, alone)
    case .imu(let row, let alone, let sample, let pose):
      (name, live, bench, physics) = ("imu", row, alone, sample)
      var told = sweepersim_truth_v1()
      (told.head, told.pose.2, told.scanner_z) = (pose.head, pose.yaw, pose.scannerZ)
      (told.bin, told.bins) = (pose.bin, pose.bins)
      truth = told
    case .sensors(let row, let alone, let callouts):
      (name, live, bench) = ("sensors", row, alone)
      list = json(callouts.map { [$0.name, $0.part] })
    case .counters(let counters):
      (name, list) = ("processors", json(counters))
    case .power(let record):
      (name, electrical) = ("power", record)
    }
    return answer(String.self) { out, user in
      name.withCString { name in
        list.withCString { list in
          withOptionalPointer(live) { live in
            withOptionalPointer(bench?.row) { mcu in
              withOptionalPointer(truth) { truth in
                withOptionalPointer(physics) { physics in
                  withOptionalPointer(electrical?.bytes) { electrical in
                    (input.page, input.list_json, input.live, input.mcu) =
                      (name, list, live?.assumingMemoryBound(to: sweepersim_live_v1.self),
                       mcu?.assumingMemoryBound(to: sweepersim_mcu_v1.self))
                    input.truth = truth?.assumingMemoryBound(to: sweepersim_truth_v1.self)
                    (input.physics, input.electrical) = (physics, electrical)
                    return withUnsafeBytes(of: input) { pageCall($0.baseAddress!, out, user) }
                  }
                }
              }
            }
          }
        }
      }
    } ?? L.sensorValueNoSignal
  }

  /// A part of the MCU's screens; nil if it was refused.
  func mcu<T: Decodable>(_ type: T.Type, _ input: McuInput) -> T? {
    let facts = json(input.facts)
    let part = input.part.rawValue, chosen = input.selection
    return answer(type) { out, user in
      part.withCString { part in
        chosen.withCString { chosen in
          facts.withCString { facts in
            withOptionalPointer(input.live) { live in
              withOptionalPointer(input.bench?.row) { mcu in
                input.counts.withUnsafeBufferPointer { counts in
                  input.events.withUnsafeBytes { events in
                    var said = sweepersim_words_mcu()
                    (said.part, said.selection, said.facts_json) = (part, chosen, facts)
                    said.live = live?.assumingMemoryBound(to: sweepersim_live_v1.self)
                    said.mcu = mcu?.assumingMemoryBound(to: sweepersim_mcu_v1.self)
                    said.counts = counts.baseAddress
                    said.events = events.baseAddress?.assumingMemoryBound(to: (UInt64, UInt64, UInt64, UInt64).self)
                    said.events_len = UInt64(input.events.count)
                    (said.lamp_pct, said.flags) = (input.lamp ?? -1, input.flags)
                    if input.size != .zero {
                      (said.width, said.height, said.measure) = (input.size.width, input.size.height, mcuMeasure)
                    }
                    return withUnsafeBytes(of: said) { mcuCall($0.baseAddress!, out, user) }
                  }
                }
              }
            }
          }
        }
      }
    }
  }

  func run(_ input: RunInput) -> RunRows? {
    answer(RunRows.self) { out, user in json(input).withCString { runCall($0, out, user) } }
  }

  func map(_ input: MapInput) -> MapRows? {
    answer(MapRows.self) { out, user in json(input).withCString { mapCall($0, out, user) } }
  }

  private func json(_ value: some Encodable) -> String {
    (try? JSONEncoder().encode(value)).map { String(decoding: $0, as: UTF8.self) } ?? ""
  }
}

/// What a page of the details window is made of.
enum DetailsPage {
  case chassis(count: Int, lost: UInt64, events: UInt64, sample: PhysicsV1)
  case motors(sweepersim_live_v1?, bench: BenchState?)
  case imu(sweepersim_live_v1?, bench: BenchState?, sample: PhysicsV1?, truth: BrushTruth)
  case sensors(sweepersim_live_v1?, bench: BenchState?, callouts: [TwinCallout])
  case counters([String: String])
  case power(Electrical)
}

/// `body` with where `value` lies, or nil without one. An array lends its
/// elements.
private func withOptionalPointer<T, R>(_ value: T?, _ body: (UnsafeRawPointer?) -> R) -> R {
  guard let value else { return body(nil) }
  if let list = value as? [UInt64] { return list.withUnsafeBytes { body($0.baseAddress) } }
  return withUnsafeBytes(of: value) { body($0.baseAddress) }
}
