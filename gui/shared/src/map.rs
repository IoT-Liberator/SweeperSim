// SPDX-License-Identifier: Apache-2.0
//! The map and the path the robot itself believes in, and how they lie in the
//! scene. Metres of the robot's own map.
use crate::strings as s;
use sweepersim_engine::{
    derived::RoomLabel,
    host::{MapHead, MAP_UNPLACED},
};

#[derive(Default)]
pub struct RobotMap {
    /// The pose, the place of the cells and the fit to the scene.
    pub head: MapHead,
    /// A cell's class, row by row from the lowest: 1 wall, 2 floor, 3 other.
    pub grid: Vec<u8>,
    /// Each cell's room, 0 for none.
    rooms: Vec<u8>,
    pub labels: Vec<RoomLabel>,
    pub path: Vec<[f64; 2]>,
    /// Changes of the map and of the path.
    pub revision: u64,
}

impl RobotMap {
    pub(crate) fn take(&mut self, map: Option<Vec<u8>>, path: Option<Vec<[f64; 2]>>) {
        if let Some((head, cells, labels)) = map.as_deref().and_then(MapHead::split) {
            self.head = head;
            self.grid = cells.iter().step_by(2).copied().collect();
            self.rooms = cells.iter().skip(1).step_by(2).copied().collect();
            self.labels = labels;
            self.revision += 1;
        }
        if let Some(path) = path {
            self.path = path;
            self.revision += 1;
        }
    }

    /// The room of the cell at `index` of the grid, 0 if none.
    pub fn room(&self, index: usize) -> u8 {
        self.rooms.get(index).copied().unwrap_or(0)
    }

    pub fn is_empty(&self) -> bool {
        self.head.width == 0 || self.head.height == 0 || self.grid.is_empty()
    }

    /// Whether the believed map lies in the scene.
    pub fn fitted(&self) -> bool {
        self.head.fitted == 1
    }

    /// Why the map does not lie in the scene, while it does not.
    pub fn unfitted(&self) -> String {
        if self.head.why.starts_with(MAP_UNPLACED.as_bytes()) {
            s::map_unplaced()
        } else {
            s::map_move_further()
        }
    }

    /// Where the believed place `(x, y)` lies in the scene.
    pub fn place(&self, x: f64, y: f64) -> (f64, f64) {
        let (sn, cs) = self.head.angle.sin_cos();
        (
            cs * x - sn * y + self.head.tx,
            sn * x + cs * y + self.head.ty,
        )
    }

    /// The lower left corner of the cell in column `i` and row `j`.
    pub fn corner(&self, i: f64, j: f64) -> (f64, f64) {
        (
            self.head.left + i * self.head.cell,
            self.head.bottom + j * self.head.cell,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_map_without_a_pose_is_not_waited_for() {
        let mut map = RobotMap::default();
        assert_eq!(map.unfitted(), s::map_move_further());
        map.head.why[..MAP_UNPLACED.len()].copy_from_slice(MAP_UNPLACED.as_bytes());
        assert_eq!(map.unfitted(), s::map_unplaced());
    }

    #[test]
    fn a_block_of_bytes_is_cells_rooms_and_labels() {
        let head = MapHead {
            status: 0,
            width: 3,
            height: 1,
            rooms: 1,
            left: -1.0,
            cell: 0.5,
            ..MapHead::default()
        };
        // SAFETY: repr(C) without padding.
        let bytes = unsafe {
            std::slice::from_raw_parts(
                (&head as *const MapHead).cast::<u8>(),
                std::mem::size_of::<MapHead>(),
            )
        };
        let mut block = bytes.to_vec();
        block.extend([1, 0, 2, 2, 2, 2]);
        for v in [2u32, 1, 0, 2] {
            block.extend(v.to_ne_bytes());
        }
        let mut map = RobotMap::default();
        map.take(Some(block), Some(vec![[1.0, 2.0]]));
        assert_eq!(
            (&map.grid[..], map.room(0), map.room(1), map.labels[0].id),
            (&[1, 2, 2][..], 0, 2, 2)
        );
        let (x, _) = map.corner(2.0, 0.0);
        assert!(x.abs() < 1e-9);
        assert_eq!(map.path.len(), 1);
    }
}
