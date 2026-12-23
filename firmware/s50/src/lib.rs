// SPDX-License-Identifier: Apache-2.0
use sweepersim_fw_kernel::{Board, Controller};
const BOARD: Board = Board::S50;
include!("../../shared/plugin.rs");

// Separate entry points for the processor-bus demo.
mod node;
#[allow(dead_code)]
#[path = "../../../crates/sim-core/src/node_contract.rs"]
mod wire;
