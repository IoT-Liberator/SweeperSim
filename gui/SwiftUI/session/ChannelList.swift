// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The analyzer's channels, the peripherals they belong to and the rows of the
/// CPU card: gui/shared/data/channels.json, which the Linux and Windows apps
/// read too.
struct ChannelList: Decodable {
  struct Entry: Decodable, Identifiable {
    let id: String
    private let name: String?
    private let text: String?
    /// The engine's pin channel; MOSI and MISO are the two bytes of one.
    let source: Int
    private let reply: Bool?
    private let level: Bool?
    private let linux: Bool?
    let peripheral: String

    var isReply: Bool { reply ?? false }
    var isLinux: Bool { linux ?? false }
    var channel: Channel { Channel(rawValue: source)! }
    var title: String { ChannelList.word(name, text) }
  }

  struct Group: Decodable, Identifiable {
    let id: String
    private let name: String?
    private let text: String?
    var title: String { ChannelList.word(name, text) }
  }

  let channels: [Entry]
  let peripherals: [Group]
  let cpu: [String]
  let registers: [String]

  static let shared: ChannelList = {
    do { return try JSONDecoder().decode(ChannelList.self, from: Data(SharedData.channels.utf8)) }
    catch { preconditionFailure("data/channels.json: \(error)") }
  }()

  func channels(of peripheral: String) -> [Entry] { channels.filter { $0.peripheral == peripheral } }

  private static func word(_ name: String?, _ text: String?) -> String {
    if let name { return name }
    switch text {
    case "drdy": return L.analyzerChannelDrdy
    case "encoder_left": return L.analyzerChannelEncoderLeft
    case "encoder_right": return L.analyzerChannelEncoderRight
    case "buttons": return L.analyzerChannelButtons
    case "bumper": return L.analyzerChannelBumper
    case "scanner": return L.analyzerChannelScanner
    case "linux_cpu": return L.termLinuxCpu
    default: preconditionFailure("data/channels.json names no string: \(text ?? "")")
    }
  }

  /// The name of a pin channel, where one row holds what two channels show:
  /// that of the peripheral's bus.
  func name(of channel: Channel) -> String {
    let of = channels.filter { $0.source == channel.rawValue }
    guard of.count > 1 else { return of.first?.title ?? "" }
    return String(of[0].title.prefix { $0 != " " })
  }

  /// Whether a run can tell anything on the channel: the Linux ones need a
  /// Linux, the keys and bumpers only the motion processor.
  static func carries(_ channel: Channel, linux: Bool, mcu: Bool, motor: Bool) -> Bool {
    switch channel {
    case .uart0Tx, .uart0Rx, .scanner: linux
    case .keys, .bumper: motor
    default: mcu
    }
  }
}
