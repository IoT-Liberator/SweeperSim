// SPDX-License-Identifier: Apache-2.0
//! What earlier interfaces left behind, known here and nowhere else,
//! so that an old library or recording is refused with a sentence that says so.
use std::{io::Read, path::Path};

/// What an old firmware library exports.
pub(crate) const FIRMWARE: [&[u8]; 3] = [
    b"s50_sil_v1_create\0",
    b"sweepersim_sil_v2_create\0",
    b"s50_sil_io_v1_step\0",
];
/// What an old register library exports.
pub(crate) const REGISTERS: &[u8] = b"sweepersim_node_v1_supports\0";

/// The file is a recording of the old kind.
pub(crate) fn recording(path: &Path) -> bool {
    let mut start = [0; 8];
    let read = std::fs::File::open(path).and_then(|mut file| file.read_exact(&mut start));
    read.is_ok() && &start == b"RSIMTAPE"
}
