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
    func title(_ board: BoardNames) -> String? { ChannelList.word(name, text, board) }
    /// The name in the list of peripherals; nil for the scanner's channel of
    /// a robot without a scanner.
    func listed(_ board: BoardNames, lidar: Bool) -> String? {
      lidar || text != "scanner" ? title(board) : nil
    }
  }

  struct Group: Decodable, Identifiable {
    let id: String
    private let name: String?
    private let text: String?
    func title(_ board: BoardNames) -> String? { ChannelList.word(name, text, board) }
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

  /// A row's name: the board's names where it tells them all, else the part.
  /// Nil for a port or bus of a board that does not name it.
  private static func word(_ name: String?, _ text: String?, _ board: BoardNames) -> String? {
    if let named = name.flatMap(board.fill) { return named }
    guard let text else { return nil }
    switch text {
    case "drdy": return L.analyzerChannelDrdy
    case "encoder_left": return board.encoder(left: true)
    case "encoder_right": return board.encoder(left: false)
    case "buttons": return L.analyzerChannelButtons
    case "bumper": return L.analyzerChannelBumper
    case "scanner": return board["linux_port"] != nil ? L.analyzerChannelScanner : L.sensorLidar
    case "console": return L.panelMcuConsole
    case "link": return L.mcuNodeLink(port: L.termLinuxCpu)
    case "imu": return L.sensorImu
    case "motors": return L.mcuNodeMotors
    case "lines": return L.mcuNodeLines
    case "linux_cpu": return L.termLinuxCpu
    default: preconditionFailure("data/channels.json names no string: \(text)")
    }
  }

  /// A peripheral of the list; nil where the robot has no such thing.
  func title(of group: Group, _ board: BoardNames, lidar: Bool) -> String? {
    // The Linux CPU is listed for its channels alone.
    let listed = group.id != "linux" || channels(of: group.id).contains { $0.listed(board, lidar: lidar) != nil }
    return listed ? group.title(board) : nil
  }

  /// The name of each row of the list, each peripheral before its channels.
  func rowNames(_ board: BoardNames, lidar: Bool) -> [String?] {
    peripherals.flatMap { group in
      [title(of: group, board, lidar: lidar)] + channels(of: group.id).map { $0.listed(board, lidar: lidar) }
    }
  }

  /// The name of a pin channel, where one row holds what two channels show:
  /// that of the peripheral's bus.
  func name(of channel: Channel, _ board: BoardNames) -> String {
    let of = channels.filter { $0.source == channel.rawValue }
    let first = of.first?.title(board) ?? ""
    return of.count > 1 ? String(first.prefix { $0 != " " }) : first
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
