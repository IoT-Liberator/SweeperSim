// SPDX-License-Identifier: Apache-2.0
import Foundation
import ImageIO

/// A robot as the engine says to draw it (`sweepersim_native_view_model_v1`):
/// the mesh files beside its description, else a mesh made from its collision
/// shapes. The engine reads and checks the files (`robots/README.md`); what it
/// hands over is drawn as it is.
struct RobotMesh: Sendable {
  struct Material: Decodable, Sendable {
    let color, emission: [Float]
    let metalness, roughness: Float
    let texture: String?
    /// The optional look: highlight level, reflected studio, softbox
    /// highlights, and the emission while the scanner's lamp is lit.
    let specular, reflection, softbox: Float?
    let lamp: [Float]?
  }
  struct Part: Decodable, Sendable {
    let bone: String
    let material, firstIndex, indexCount: Int
    /// The bristles of the main brush, which bend at the floor.
    let bristles: Bool?
    /// The generic rating plate, which the user's own artwork replaces.
    let plate: Bool?
    /// The id of a removable part: drawn only while that is on, or off.
    let with, without: String?
    /// Whether the part is drawn while the parts `fitted` are on the robot.
    func drawn(_ fitted: Set<String>) -> Bool {
      with.map(fitted.contains) ?? without.map { !fitted.contains($0) } ?? true
    }
  }
  struct Plate: Decodable, Sendable {
    let center, size: [Float]
  }
  struct Manifest: Decodable, Sendable {
    let vertexCount, indexCount: Int
    let parts: [Part]
    let materials: [Material]
    let pivots: [String: [Float]]
    let plate: Plate?
    /// The dark appearance's studio behind a robot that a plain one hides.
    let backdrop: [[Float]]?
    /// The file names of its textures, in the order their contents follow.
    let textures: [String]
  }
  /// One mesh: the robot, its station, or a scene's drawing.
  struct Half: Sendable {
    let manifest: Manifest
    /// The vertices, then the indices, as `mesh.bin` has them.
    let data: Data
    /// Each texture, decoded, by its file name.
    let textures: [String: CGImage]
  }

  /// The number the run's samples of this robot carry.
  let profile: UInt32
  /// Millimetres.
  let radius, height: Float
  /// Of the main and the side brushes.
  let rpm: [Double]
  /// The ids of the removable parts that are on when a run starts.
  let fittedAtStart: Set<String>
  let robot: Half
  let station: Half?
  /// Why a mesh file is not drawn.
  let fault: String?

  struct Failure: LocalizedError {
    let errorDescription: String?
  }

  private typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Call = @convention(c) (
    UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias ModelCall = @convention(c) (
    UnsafePointer<CChar>?, UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer?
  ) -> Int32

  private struct Head: Decodable {
    let profile: UInt32
    let radius, height: Float
    let rpm: [Double]
    let fitted: Set<String>
    let fault: String?
    let meshes: [Manifest]
  }

  /// `station` describes the scene's station, from whose shapes a robot without
  /// a drawing of its station gets one. Reads files and decodes textures: never
  /// on the thread that draws.
  static func read(_ description: URL, station: URL? = nil, library: URL) throws -> RobotMesh {
    var replies = try replies("sweepersim_native_view_model_v1", library: library) { address, output, user in
      let call = unsafeBitCast(address, to: ModelCall.self)
      return description.path.withCString { path in
        guard let station else { return call(path, nil, output, user) }
        return station.path.withCString { call(path, $0, output, user) }
      }
    }
    let head = try JSONDecoder().decode(Head.self, from: try next(&replies))
    let halves = try head.meshes.map { try half($0, from: &replies) }
    guard let robot = halves.first, head.rpm.count == 2 else { throw Failure(errorDescription: L.errorModel) }
    return RobotMesh(profile: head.profile, radius: head.radius, height: head.height, rpm: head.rpm,
      fittedAtStart: head.fitted, robot: robot, station: halves.dropFirst().first, fault: head.fault)
  }

  /// A scene's drawing in the format of a robot's mesh: its directory or its
  /// `scene.json`. Its vertices are map metres. Reads files, as `read` does.
  static func drawing(_ url: URL, library: URL) throws -> Half {
    var replies = try replies("sweepersim_native_view_drawing_v1", library: library) { address, output, user in
      url.path.withCString { unsafeBitCast(address, to: Call.self)($0, output, user) }
    }
    return try half(try JSONDecoder().decode(Manifest.self, from: try next(&replies)), from: &replies)
  }

  /// What the engine's `symbol`, run by `call`, hands over, else why it hands
  /// over nothing.
  private static func replies(
    _ symbol: String, library: URL,
    call: (UnsafeMutableRawPointer, Output, UnsafeMutableRawPointer?) -> Int32
  ) throws -> ArraySlice<Data> {
    guard let handle = AppLibrary.handle(library), let address = dlsym(handle, symbol) else {
      throw Failure(errorDescription: dlerror().map { String(cString: $0) })
    }
    var replies = [Data]()
    let status = withUnsafeMutablePointer(to: &replies) { replies in
      call(address, { user, bytes, count in
        guard let bytes else { return }
        user?.assumingMemoryBound(to: [Data].self).pointee.append(Data(bytes: bytes, count: count))
      }, replies)
    }
    guard status == 0 else {
      throw Failure(errorDescription: replies.first.map { String(decoding: $0, as: UTF8.self) })
    }
    return replies[...]
  }

  private static func next(_ replies: inout ArraySlice<Data>) throws -> Data {
    guard let data = replies.popFirst() else { throw Failure(errorDescription: L.errorModel) }
    return data
  }

  private static func half(_ manifest: Manifest, from replies: inout ArraySlice<Data>) throws -> Half {
    let data = try next(&replies)
    var textures = [String: CGImage]()
    for name in manifest.textures {
      let now = [kCGImageSourceShouldCacheImmediately: true] as CFDictionary
      let source = CGImageSourceCreateWithData(try next(&replies) as CFData, nil)
      textures[name] = source.flatMap { CGImageSourceCreateImageAtIndex($0, 0, now) }
    }
    return Half(manifest: manifest, data: data, textures: textures)
  }
}
