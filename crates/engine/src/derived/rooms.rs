// SPDX-License-Identifier: Apache-2.0
//! Where each room of a robot's map is named.

/// One room: its number, a cell of it near its middle (column and row of the
/// room box) for a label, and how many cells it has.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct RoomLabel {
    pub id: u32,
    pub column: u32,
    pub row: u32,
    pub cells: u32,
}

/// Middle cell of each room, by ascending number: the room's cell nearest to
/// the mean of its cells, so that a label never falls outside its room.
pub fn room_labels(cells: &[u8], width: usize) -> Vec<RoomLabel> {
    let mut sums = [(0u64, 0u64, 0u64); 32];
    for (i, &id) in cells.iter().enumerate() {
        let sum = &mut sums[(id & 31) as usize];
        *sum = (
            sum.0 + (i % width.max(1)) as u64,
            sum.1 + (i / width.max(1)) as u64,
            sum.2 + 1,
        );
    }
    let mut best = [(u64::MAX, 0usize); 32];
    for (i, &id) in cells.iter().enumerate() {
        let (sx, sy, n) = sums[(id & 31) as usize];
        // Distances scaled by n, in integers.
        let dx = ((i % width.max(1)) as u64 * n).abs_diff(sx);
        let dy = ((i / width.max(1)) as u64 * n).abs_diff(sy);
        let distance = dx * dx + dy * dy;
        let slot = &mut best[(id & 31) as usize];
        if distance < slot.0 {
            *slot = (distance, i);
        }
    }
    (1..32)
        .filter(|&id| sums[id].2 != 0)
        .map(|id| RoomLabel {
            id: id as u32,
            column: (best[id].1 % width.max(1)) as u32,
            row: (best[id].1 / width.max(1)) as u32,
            cells: sums[id].2 as u32,
        })
        .collect()
}
