// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The library's finished rows as the window gets them: the rows handed over,
/// the answers read. What they say is held by the tests of gui/shared.
func checkFinishedRows(runtime: URL) throws {
  let words = FinishedRows(runtime)!
  let robot = try RobotCatalog.read(library: runtime)[0]
  let callouts = robot.geometry.callouts ?? []
  precondition(callouts.count == 11 && callouts.filter(\.left).count > 4, "\(callouts.map(\.name))")
  let bumper = callouts.first { $0.part == "bumper" }!
  precondition(abs(bumper.target.x - bumper.target.y) < 1e-6 && bumper.detail.contains("180"), bumper.detail)

  let names = words.names(robot.boardNames, lidar: true)!
  precondition(names.title("spi2_mosi") == "SPI2 MOSI" && names.of(.spi) == "SPI2", "\(names)")
  precondition(names.listed("scanner") != nil && names.peripheral("usart1") == "USART1", "\(names)")

  // The MCU's screens, of an S50 alone that has told one transfer.
  var told = McuInput(part: .card)
  told.facts.board = robot.boardNames
  told.facts.registers = ["pc": 0x800_0000]
  told.bench = BenchState(row: sweepersim_mcu_v1())
  told.flags = SWEEPERSIM_WORDS_BENCH | SWEEPERSIM_WORDS_EMULATED | SWEEPERSIM_WORDS_MCU_RUN | SWEEPERSIM_WORDS_TRACED
  let card = words.mcu(McuCard.self, told)!
  precondition(card.rows.first { $0.id == "flash" }?.value == "256 KiB", card.title)
  precondition(card.registers?.first?.value == "0x08000000" && card.counts["usart1_tx"] == "0 B")
  (told.part, told.selection) = (.detail, "usart2")
  precondition(words.mcu([McuLine].self, told)!.contains { $0.name == "SR" })
  (told.part, told.selection) = (.latest, "spi2")
  told.events = [TraceLibrary.Row(tick: 72_000, channel: 4, a: 0x75, b: 0xD1)]
  let latest = words.mcu([String].self, told)!
  precondition(latest.count == 1 && latest[0].hasSuffix("75 D1"), "\(latest)")
  told.part = .diagram
  precondition(words.mcu(McuDiagram.self, told)!.nodes.count == 9)
  told.part = .dump
  precondition(words.mcu(String.self, told)!.hasPrefix("R0"))

  var row = sweepersim_live_v1()
  row.sequence = 1
  row.flags = 0xF00 | 1 | 2 | 16
  row.pose = (1.25, -4.5, .pi / 2)
  row.rim = (0.125, -0.25)
  row.bumper = 2
  row.imu_hz = 100
  let readings = RobotReadings(
    words: words, running: true, sample: row, drdy: 3, imuBus: "SPI2", dataReady: true, lidar: true)
  let said = Dictionary(uniqueKeysWithValues: callouts.map { ($0.part, readings.reading($0)) })
  precondition(said["bumper"]?.state == .alert && said["imu"]?.rate == "100 Hz", "\(said)")
  precondition(said["wheel0"]!.text.hasPrefix("+125 mm/s"), said["wheel0"]!.text)
  precondition(readings.tiles.count == 6 && readings.tiles[0].value == "1.25 · -4.50 m", "\(readings.tiles)")
  precondition(readings.tiles[4].help!.hasSuffix(L.sensorValueEdges(n: 3)) && readings.bumperContact == 2)
  // A lost span of the transfers takes their count away.
  let lost = RobotReadings(
    words: words, running: true, sample: row, drdy: 3, recordWhole: false, imuBus: nil, dataReady: true, lidar: false)
  precondition(lost.tiles.count == 5 && !lost.tiles[4].help!.contains("DRDY edges"), "\(lost.tiles[4])")
  let stopped = RobotReadings(words: words, running: false, sample: row, imuBus: "SPI2", dataReady: true, lidar: true)
  precondition(callouts.allSatisfy { stopped.reading($0) == TwinReading.none } && stopped.tiles[0].value == nil)

  var step = PhysicsV1()
  step.ticks = 72_000_000
  step.flags = 1
  let joints = words.joints(step, lidar: true)
  precondition(joints.single.count == 9 && joints.paired.count == 4 && joints.paired[0].right != nil, "\(joints)")

  func page(_ page: DetailsPage) -> String { words.page(page, lidar: true) }
  let chassis = page(.chassis(count: 2, lost: 5, events: 0, sample: step))
  precondition(chassis.hasPrefix("T+1.0000 s\n\(L.physicsSamples(n: 2))   \(L.physicsSamplesLost(n: 5))"), chassis)
  precondition(page(.motors(row, bench: nil)).contains("1.25"), page(.motors(row, bench: nil)))
  precondition(page(.motors(nil, bench: nil)) == L.sensorValueNoSignal)
  var truth = BrushTruth()
  (truth.bin, truth.bins) = (7, 360)
  let imu = page(.imu(row, bench: nil, sample: step, truth: truth))
  precondition(imu.hasPrefix("IMU 100 Hz") && imu.contains("7.0 / 360"), imu)
  precondition(page(.sensors(row, bench: nil, callouts: callouts)).contains(bumper.name))
  precondition(page(.counters(["b": "2", "a": "1"])).hasPrefix("a"))
  precondition(page(.power(Electrical())).hasPrefix(L.inspectorPowerEpoch))

  var run = RunInput()
  (run.board, run.motor, run.running, run.asked, run.reached) = (true, true, true, 0, 7.5)
  (run.gap_ms, run.seconds, run.tick, run.clock) = (0.5, 61.5, 7_200, "72")
  let worded = words.run(run)!
  precondition(worded.chip.speed == "7.50×" && worded.chip.marks.count == 2 && worded.tick == "7200", "\(worded)")
  precondition(worded.time == "01:01.500" && worded.modelled == L.statusModelledTime(clock: "72"), "\(worded)")
  var map = MapInput()
  (map.status, map.width, map.height, map.pairs) = (SWEEPERSIM_MAP_OK, 2, 2, 2)
  precondition(words.map(map)!.alignment == L.mapPosesWanted(n: 2, m: 5))
  // What the views ask while a run goes on, timed with one call each.
  var mcu = McuInput(part: .card)
  mcu.facts.board = robot.boardNames
  mcu.bench = BenchState(row: sweepersim_mcu_v1())
  mcu.events = (0..<104).map { TraceLibrary.Row(tick: UInt64($0), channel: UInt64($0 % 12 + 1), a: 1, b: 2) }
  func time(_ name: String, _ call: () -> Void) {
    let start = ContinuousClock.now
    for _ in 0..<200 { call() }
    print("TIME", name, (ContinuousClock.now - start) / 200)
  }
  time("run") { _ = words.run(run) }
  for part in [McuPart.card, .detail, .latest, .diagram] {
    mcu.part = part
    mcu.selection = part == .detail || part == .latest ? "usart2" : ""
    time("mcu \(part.rawValue)") {
      switch part {
      case .card: _ = words.mcu(McuCard.self, mcu)
      case .diagram: _ = words.mcu(McuDiagram.self, mcu)
      case .detail: _ = words.mcu([McuLine].self, mcu)
      default: _ = words.mcu([String].self, mcu)
      }
    }
  }
  let angles = [Units.degrees(-348 * .pi / 180), Units.degrees(-.pi), Units.metres(-0.001), Units.analyzerMilliseconds(72_000)]
  precondition(angles == ["12.0", "180.0", "0.00", "1.000"], "\(angles)")
  print("FINISHED_ROWS_OK column, joints and pages of the library")
}
