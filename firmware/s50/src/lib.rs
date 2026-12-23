// SPDX-License-Identifier: Apache-2.0
use sweepersim_fw_kernel::{Board, Controller};
const BOARD: Board = Board::S50;
include!("../../shared/plugin.rs");

// Separate entry points for the processor-bus demo.
mod node;
use sweepersim_sil::node_contract as wire;
