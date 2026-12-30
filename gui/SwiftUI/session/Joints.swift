// SPDX-License-Identifier: Apache-2.0

/// One line of the joints: a value, or a left and a right one.
struct Joint: Decodable, Equatable {
  let label: String
  let value: String
  let right: String?
}

/// The joints of one physics step, in the units of the plots.
struct Joints: Decodable {
  var single = [Joint]()
  var paired = [Joint]()
}
