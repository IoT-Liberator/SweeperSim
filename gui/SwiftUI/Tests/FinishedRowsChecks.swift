// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The library's words as the window asks for them, before the first run. What
/// they say of a run is held by the tests of gui/mac and gui/shared.
@MainActor func checkFinishedRows(runtime: URL) async throws {
  let robot = try RobotCatalog.read(library: runtime)[0]
  let callouts = robot.geometry.callouts ?? []
  precondition(callouts.count == 11 && callouts.filter(\.left).count > 4, "\(callouts.map(\.name))")
  let bumper = callouts.first { $0.part == "bumper" }!
  precondition(abs(bumper.target.x - bumper.target.y) < 1e-6 && bumper.detail.contains("180"), bumper.detail)

  // What is worded before the first run, asked by name as the window asks.
  struct Names: Encodable {
    let board: [String: String]
    let lidar: Bool
  }
  let names = AppWords.read(ChannelNames.self, "names", Names(board: robot.boardNames, lidar: true))!
  precondition(names.title("spi2_mosi") == "SPI2 MOSI" && names.of(.spi) == "SPI2", "\(names)")
  precondition(names.listed("scanner") != nil && names.peripheral("usart1") == "USART1", "\(names)")

  // The MCU's screens of an S50 alone that has not run.
  var told = McuAsk()
  (told.bench, told.emulated, told.motor, told.has_board) = (true, true, true, true)
  told.board = robot.boardNames
  func said<T: Decodable>(_ type: T.Type, _ part: McuPart, _ selection: String = "") -> T {
    told.selection = selection
    return AppWords.read(type, part.rawValue, told)!
  }
  let card = said(McuCard.self, .card)
  precondition(card.rows.first { $0.id == "flash" }?.value == "256 KiB", card.title)
  precondition(card.registers == nil)
  precondition(said([McuLine].self, .detail, "usart2").contains { $0.name == "SR" })
  precondition(said([String].self, .latest, "spi2").isEmpty)
  _ = said(String.self, .dump)
  (told.width, told.height) = (434, 480)
  let diagram = AppWords.diagram(McuDiagram.self, told, measure: mcuMeasure, of: nil)!
  precondition(diagram.nodes.count == 9 && diagram.fit != nil && diagram.nodes[0].fit != nil)

  // The column, a page, the status bar and the map before the first run.
  let run = try await RobotRun.open()
  let readings = run.readings(sample: nil)
  precondition(callouts.allSatisfy { readings.reading($0).state == .noSignal }, "\(callouts.map(readings.reading))")
  precondition(readings.tiles.count == 6 && readings.tiles[0].value == nil, "\(readings.tiles)")
  precondition(run.joints(at: .max, lidar: true).single.isEmpty)
  precondition(run.words().counted.isEmpty && run.words().time == nil)

  var status = RunInput()
  (status.board, status.motor, status.running, status.asked, status.reached) = (true, true, true, 0, 7.5)
  (status.gap_ms, status.seconds, status.tick, status.clock) = (0.5, 61.5, 7_200, "72")
  let worded = AppWords.read(RunRows.self, "sync", status)!
  precondition(worded.chip.speed == "7.50×" && worded.chip.marks.count == 2 && worded.tick == "7200", "\(worded)")
  precondition(worded.time == "01:01.500" && worded.modelled == L.statusModelledTime(clock: "72"), "\(worded)")
  var map = MapInput()
  (map.status, map.width, map.height, map.pairs) = (SWEEPERSIM_MAP_OK, 2, 2, 2)
  precondition(AppWords.read(MapRows.self, "map", map)!.alignment == L.mapPosesWanted(n: 2, m: 5))
  let angles = [Units.degrees(-348 * .pi / 180), Units.degrees(-.pi), Units.metres(-0.001), Units.analyzerMilliseconds(72_000)]
  precondition(angles == ["12.0", "180.0", "0.00", "1.000"], "\(angles)")
  print("FINISHED_ROWS_OK names, column, MCU screens and status of the library")
}
