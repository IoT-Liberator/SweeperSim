// SPDX-License-Identifier: Apache-2.0
import Foundation

/// A robot as the engine says to draw it (`sweepersim_native_view_model_v1`):
/// the mesh files beside its description, else a mesh made from its collision
/// shapes. The format is described in `robots/README.md`.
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
  }
  struct Plate: Decodable, Sendable {
    let center, size: [Float]
  }
  struct Manifest: Decodable, Sendable {
    let version: Int
    let vertexCount, indexCount: Int
    let parts: [Part]
    let materials: [Material]
    let pivots: [String: [Float]]
    let plate: Plate?
    /// The dark appearance's studio behind a robot that a plain one hides.
    let backdrop: [[Float]]?
  }
  /// One mesh: the robot, or its station.
  struct Half: Sendable {
    let manifest: Manifest
    /// `mesh.bin`: the vertices, then the indices.
    let data: Data
    /// The contents of each texture, by its file name.
    let textures: [String: Data]
  }

  /// The number the run's samples of this robot carry.
  let profile: UInt32
  /// Millimetres.
  let radius, height: Float
  /// Of the main and the side brushes.
  let rpm: [Double]
  let robot: Half
  let station: Half?

  struct Failure: LocalizedError {
    let errorDescription: String?
  }

  private typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Call = @convention(c) (
    UnsafePointer<CChar>?, Output, UnsafeMutableRawPointer?
  ) -> Int32

  private struct Head: Decodable {
    struct Mesh: Decodable {
      let folder: String?
      let made: Manifest?
    }
    let profile: UInt32
    let radius, height: Float
    let rpm: [Double]
    let meshes: [Mesh]
  }

  /// Reads files: never on the thread that draws.
  static func read(_ description: URL, library: URL) throws -> RobotMesh {
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL) else {
      throw Failure(errorDescription: dlerror().map { String(cString: $0) })
    }
    defer { dlclose(handle) }
    guard let address = dlsym(handle, "sweepersim_native_view_model_v1") else {
      throw Failure(errorDescription: dlerror().map { String(cString: $0) })
    }
    let call = unsafeBitCast(address, to: Call.self)
    var replies = [Data]()
    let status = withUnsafeMutablePointer(to: &replies) { replies in
      description.path.withCString { path in
        call(path, { user, bytes, count in
          guard let bytes else { return }
          user?.assumingMemoryBound(to: [Data].self).pointee.append(Data(bytes: bytes, count: count))
        }, replies)
      }
    }
    guard status == 0, let first = replies.first else {
      throw Failure(errorDescription: replies.first.map { String(decoding: $0, as: UTF8.self) })
    }
    let head = try JSONDecoder().decode(Head.self, from: first)
    var made = replies.dropFirst().makeIterator()
    let halves = try head.meshes.map { mesh -> Half in
      if let folder = mesh.folder {
        let folder = URL(fileURLWithPath: folder, isDirectory: true)
        let manifest = try JSONDecoder().decode(
          Manifest.self, from: Data(contentsOf: folder.appendingPathComponent("scene.json")))
        var textures = [String: Data]()
        for name in Set(manifest.materials.compactMap(\.texture)) {
          textures[name] = try Data(contentsOf: folder.appendingPathComponent(name))
        }
        return try checked(manifest, Data(contentsOf: folder.appendingPathComponent("mesh.bin")), textures)
      }
      guard let manifest = mesh.made, let data = made.next() else {
        throw Failure(errorDescription: L.errorModel)
      }
      return try checked(manifest, data, [:])
    }
    guard let robot = halves.first, head.rpm.count == 2 else { throw Failure(errorDescription: L.errorModel) }
    return RobotMesh(profile: head.profile, radius: head.radius, height: head.height, rpm: head.rpm,
      robot: robot, station: halves.dropFirst().first)
  }

  private static func checked(_ manifest: Manifest, _ data: Data, _ textures: [String: Data]) throws -> Half {
    let vertices = manifest.vertexCount, indices = manifest.indexCount
    guard manifest.version == 1, vertices > 0, vertices <= 5_000_000, indices >= 0, indices <= 15_000_000,
      data.count == 32 * vertices + 4 * indices,
      manifest.parts.allSatisfy({ part in
        part.firstIndex >= 0 && part.indexCount > 0 && part.indexCount % 3 == 0
          && part.firstIndex + part.indexCount <= indices && manifest.materials.indices.contains(part.material)
          && manifest.pivots[part.bone]?.count == 3
      }),
      data.withUnsafeBytes({ bytes in
        (0..<indices).allSatisfy { bytes.loadUnaligned(fromByteOffset: 32 * vertices + 4 * $0, as: UInt32.self) < vertices }
      })
    else { throw Failure(errorDescription: L.errorModel) }
    return Half(manifest: manifest, data: data, textures: textures)
  }
}
