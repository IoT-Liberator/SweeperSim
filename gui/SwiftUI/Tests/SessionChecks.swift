// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Runs the production Swift session against the worker packaged for the GUI.
@main
struct SessionChecks {
  @MainActor static func main() async throws {
    signal(SIGPIPE, SIG_IGN)
    let viewLibrary = CommandLine.arguments.dropFirst().first.map { URL(fileURLWithPath: $0) }
    RobotCatalog.library = viewLibrary
    let args = CommandLine.arguments
    let scratch = FileManager.default.temporaryDirectory.appendingPathComponent("checks-\(UUID().uuidString)")
    defer { try? FileManager.default.removeItem(at: scratch) }
    if let viewLibrary {
      guard let projection = ScanProjection(viewLibrary) else { throw CocoaError(.executableLink) }
      // The checks run beside the sources, with the libraries of the bundle.
      AppPlaces.override = AppPlaces(
        library: viewLibrary, resources: URL(fileURLWithPath: FileManager.default.currentDirectoryPath),
        libraries: viewLibrary.deletingLastPathComponent(),
        recordings: args.count == 7 ? URL(fileURLWithPath: args[6]) : scratch,
        // Nothing is remembered between checks but where one says so.
        preferences: nil)
      checkRobotLive()
      try await checkFinishedRows(runtime: viewLibrary)
      try checkDrawnSensors(runtime: viewLibrary)
      try await checkEditedRobot(runtime: viewLibrary)
      try checkFrontWordIsClear(runtime: viewLibrary)
      checkScanProjection(api: projection)
      try await checkQuietRun(runtime: viewLibrary)
      try checkRobotsReadOnce()
      try await checkBrushes(runtime: viewLibrary)
      try checkRobotOverFloor(runtime: viewLibrary)
      checkTrailShape()
    }
    checkShownConsole()
    await checkCSVWrite()
    try checkRecordingChoice()
    try await checkRobotMap()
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
    if args.count >= 2 { try checkSoftSkin(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkSceneFrames(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkTiltedRays(runtime: URL(fileURLWithPath: args[1])) }
    try checkPointCloud()
    if args.count >= 2 { try await checkSceneRobot(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try await checkSceneStation(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try await checkScenes(runtime: URL(fileURLWithPath: args[1])) }
    try await checkSessionSetup()
    if let viewLibrary { try await checkEveryChoiceOpens(runtime: viewLibrary) }
    if let viewLibrary { try await checkProcessorSelection(runtime: viewLibrary) }
    if let viewLibrary { try await checkRecordedFailures(runtime: viewLibrary) }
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
        scene: URL(fileURLWithPath: args[5]))
    }
    try await checkBenchFirmware(
      runtime: URL(fileURLWithPath: args[1]), image: URL(fileURLWithPath: args[2]),
      house: URL(fileURLWithPath: ProcessInfo.processInfo.environment["SWEEPERSIM_SCENE"]!))
    // Last: the system's loader is held from here on.
    if let viewLibrary { try await checkHungLibrary(runtime: viewLibrary) }
  }
}
