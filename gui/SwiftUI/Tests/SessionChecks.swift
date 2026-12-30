// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Runs the production Swift session against the worker packaged for the GUI.
@main
struct SessionChecks {
  @MainActor static func main() async throws {
    signal(SIGPIPE, SIG_IGN)
    let viewLibrary = CommandLine.arguments.dropFirst().first.map { URL(fileURLWithPath: $0) }
    RobotCatalog.library = viewLibrary
    if let viewLibrary {
      guard let trace = TraceLibrary.load(viewLibrary) else { throw CocoaError(.executableLink) }
      checkRobotLive()
      try checkFinishedRows(runtime: viewLibrary)
      try checkDrawnSensors(runtime: viewLibrary)
      try await checkEditedRobot(runtime: viewLibrary)
      try checkFrontWordIsClear(runtime: viewLibrary)
      checkConsolesAndScanner(api: trace)
      checkQuietRun(api: trace)
      try checkRobotsReadOnce()
      checkTransferDoor(api: trace)
      try checkPinChannels(api: trace)
      try checkTraceRetention(api: trace)
      try checkBrushes(api: trace, runtime: viewLibrary)
      try checkRobotOverFloor(runtime: viewLibrary)
      checkTrailShape()
    }
    await checkCSVWrite()
    try checkRecordingChoice()
    if let viewLibrary { try await checkBrokenTelemetry(runtime: viewLibrary) }
    checkRobotMap()
    checkSceneCamera()
    checkSceneMarks()
    checkSceneLayerList()
    checkTileGrid()
    checkRaysOnPaleFloor()
    checkMapLayer()
    checkRooms()
    checkMapRows()
    checkUnplacedMap()
    checkTraceDemand()
    checkMiddleMap()
    try checkReferenceScan(runtime: viewLibrary)
    if let viewLibrary { try await checkComparisonScan(runtime: viewLibrary) }
    try checkFollowFrames()
    try checkLidarDepth()
    try checkSmoothing()
    checkScreens()
    checkPhysicsPanel()
    try await checkAppFiles(runtime: viewLibrary)
    if let viewLibrary {
      try checkMechanics(runtime: viewLibrary)
      try checkRobotNobodyNamed(runtime: viewLibrary)
      try checkBrokenMesh(runtime: viewLibrary)
      try checkRemovableParts(runtime: viewLibrary)
    }
    checkMapContrast()
    let args = CommandLine.arguments
    if args.count >= 2 { checkSharedView(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkPhysicsHistory(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkSoftSkin(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkSceneFrames(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkTiltedRays(runtime: URL(fileURLWithPath: args[1])) }
    try checkPointCloud()
    if args.count >= 2 { try await checkSceneRobot(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try await checkSceneStation(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try await checkScenes(runtime: URL(fileURLWithPath: args[1])) }
    try await checkSessionSetup()
    if let viewLibrary { try checkEveryChoiceOpens(runtime: viewLibrary) }
    if let viewLibrary { try await checkProcessorSelection(runtime: viewLibrary) }
    if let viewLibrary { try await checkRecordedFailures(runtime: viewLibrary) }
    checkConsoleRows()
    if let viewLibrary { try await checkLostRows(runtime: viewLibrary) }
    if let viewLibrary { try await checkFilesClosedAtQuit(runtime: viewLibrary) }
    if let viewLibrary { try await checkRunControls(runtime: viewLibrary) }
    if let viewLibrary, let command = ProcessInfo.processInfo.environment["SWEEPERSIM_CLI"] {
      try await checkRecordingEqualsCommandLine(runtime: viewLibrary, command: URL(fileURLWithPath: command))
    }
    if let viewLibrary { try await checkBench(runtime: viewLibrary) }
    // With the runtime library alone, only the checks that need no firmware.
    guard args.count >= 3 else {
      print("SKIPPED the board and MCU firmware checks: SWEEPERSIM_FIRMWARE is not set")
      if let viewLibrary { try await checkHungLibrary(runtime: viewLibrary) }
      return
    }
    if args.count == 7 {
      try await checkBoard(
        frameworks: URL(fileURLWithPath: args[3]), root: args[4], firmware: args[2],
        scene: URL(fileURLWithPath: args[5]), recordings: URL(fileURLWithPath: args[6]))
    }
    try await checkBenchFirmware(
      runtime: URL(fileURLWithPath: args[1]), image: URL(fileURLWithPath: args[2]),
      house: URL(fileURLWithPath: ProcessInfo.processInfo.environment["SWEEPERSIM_SCENE"]!))
    // Last: the system's loader is held from here on.
    if let viewLibrary { try await checkHungLibrary(runtime: viewLibrary) }
  }
}
