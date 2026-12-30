// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The analyzer's channels and the peripherals they belong to, of
/// gui/shared/data/channels.json, which the Linux and Windows apps read too. What they are called is in `ChannelNames`.
struct ChannelList: Decodable {
  struct Entry: Decodable, Identifiable {
    let id: String
    /// The engine's pin channel; MOSI and MISO are the two bytes of one.
    let source: Int
    private let reply: Bool?
    private let level: Bool?
    private let linux: Bool?
    let peripheral: String

    var isReply: Bool { reply ?? false }
    var isLinux: Bool { linux ?? false }
    var channel: Channel { Channel(rawValue: source)! }
  }

  struct Group: Decodable, Identifiable {
    let id: String
  }

  let channels: [Entry]
  let peripherals: [Group]

  static let shared: ChannelList = {
    do { return try JSONDecoder().decode(ChannelList.self, from: Data(SharedData.channels.utf8)) }
    catch { preconditionFailure("data/channels.json: \(error)") }
  }()

  func channels(of peripheral: String) -> [Entry] { channels.filter { $0.peripheral == peripheral } }
}

/// What the chosen robot's channels and peripherals are called, as the app's
/// library words them; a nil name is of a thing the robot does not have.
struct ChannelNames: Decodable {
  struct Name: Decodable { let title, listed: String? }
  var channels = [String: Name]()
  var peripherals = [String: String?]()
  var sources = [String: String]()

  func title(_ id: String) -> String? { channels[id]?.title }
  /// The name in the list of peripherals.
  func listed(_ id: String) -> String? { channels[id]?.listed }
  func peripheral(_ id: String) -> String? { peripherals[id] ?? nil }
  /// The name of a pin channel, where one row holds what two channels show.
  func of(_ channel: Channel) -> String { sources[String(channel.rawValue)] ?? "" }
}
