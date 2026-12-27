// SPDX-License-Identifier: Apache-2.0
//! The map and the path a firmware library tells on its console, posted as the
//! robot's own.

use crate::{
    derived::{firmware_line, FirmwareLine, FirmwareMap},
    host::{MapGrid, MapRead, Posted, MAP_EMPTY, MAP_NONE, MAP_OK, MAP_UNREADABLE, PATH_POINTS},
};

/// What a library has told so far that a later line does not say again.
pub(super) struct ToldMap {
    status: u32,
    why: &'static str,
    path: Vec<[f64; 2]>,
}

impl ToldMap {
    /// Posts that no map has been made yet.
    pub(super) fn new(posted: &Posted) -> Self {
        let told = Self { status: MAP_NONE, why: "", path: Vec::new() };
        posted.map(&told.read(0));
        told
    }

    /// What is known at `ns`, with nothing new of the pose or the cells.
    fn read(&self, ns: u64) -> MapRead {
        MapRead {
            ns,
            status: self.status,
            why: self.why.into(),
            pose: None,
            grid: None,
            path: None,
            truth: None,
            restarted: false,
        }
    }

    /// Takes a console line printed at `ns`, when the robot truly stood at
    /// `truth`.
    pub(super) fn line(&mut self, ns: u64, truth: [f64; 2], line: &[u8], posted: &Posted) {
        if !line.starts_with(b"@") {
            return;
        }
        let Some(told) = firmware_line(ns as f64 / 1e6, &String::from_utf8_lossy(line)) else { return };
        let (mut pose, mut grid) = (None, None);
        match told {
            FirmwareLine::Pose(told) => {
                self.drive([told[0], told[1]]);
                pose = Some(told);
            }
            FirmwareLine::Map(map) => {
                grid = known_box(&map);
                self.status = if grid.is_some() { MAP_OK } else { MAP_EMPTY };
                self.why = "";
            }
            FirmwareLine::MapTooLarge => (self.status, self.why) = (MAP_UNREADABLE, "size"),
        }
        posted.map(&MapRead {
            pose: pose.map(|pose| (true, pose)),
            path: pose.map(|_| self.path.clone()),
            truth: pose.map(|_| truth),
            grid,
            ..self.read(ns)
        });
    }

    /// Adds a place to the believed path; a full path keeps every other one.
    fn drive(&mut self, to: [f64; 2]) {
        if self.path.last() == Some(&to) {
            return;
        }
        if self.path.len() == PATH_POINTS {
            let mut kept = false;
            self.path.retain(|_| {
                kept = !kept;
                kept
            });
        }
        self.path.push(to);
    }
}

/// The box of `map`'s known cells as the robot's own map has them; none while
/// no cell is known.
fn known_box(map: &FirmwareMap) -> Option<MapGrid> {
    let class = |cell: u8| match cell {
        b'#' => 1,
        b'.' => 2,
        _ => 0,
    };
    let (mut x0, mut x1, mut y0, mut y1) = (map.width, 0, map.height, 0);
    for (y, row) in map.cells.chunks_exact(map.width).enumerate() {
        let first = row.iter().position(|&cell| class(cell) != 0);
        let last = row.iter().rposition(|&cell| class(cell) != 0);
        if let (Some(first), Some(last)) = (first, last) {
            (x0, x1, y0, y1) = (x0.min(first), x1.max(last), y0.min(y), y);
        }
    }
    if x0 == map.width {
        return None;
    }
    // A cell and no room.
    let cells = (y0..=y1)
        .flat_map(|y| &map.cells[y * map.width + x0..=y * map.width + x1])
        .flat_map(|&cell| [class(cell), 0])
        .collect();
    let corner = |axis: usize, cells: usize| map.origin[axis] + cells as f64 * map.cell;
    Some(MapGrid {
        left: corner(0, x0),
        bottom: corner(1, y0),
        cell: map.cell,
        width: (x1 - x0 + 1) as u32,
        height: (y1 - y0 + 1) as u32,
        cells,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::MapHead;

    fn block(posted: &Posted) -> (MapHead, Vec<u8>) {
        let mut bytes = vec![0; 4096];
        let taken = posted.read_map(0, &mut bytes).expect("a block");
        let (head, cells, labels) = MapHead::split(&bytes[..taken.count]).expect("whole");
        assert!(labels.is_empty());
        (head, cells.iter().step_by(2).copied().collect())
    }

    #[test]
    fn a_library_has_made_no_map_before_it_tells_one() {
        let posted = Posted::default();
        posted.keep();
        let mut told = ToldMap::new(&posted);
        assert_eq!(block(&posted).0.status, MAP_NONE);
        told.line(5, [0.0; 2], b"@pose 1 2 0.5", &posted);
        let (head, _) = block(&posted);
        assert_eq!((head.status, head.pose_valid, head.x, head.y, head.yaw), (MAP_NONE, 1, 1.0, 2.0, 0.5));
        let mut path = [[0.0; 2]; 4];
        assert_eq!((posted.read_path(0, &mut path).unwrap().count, path[0]), (1, [1.0, 2.0]));
    }

    /// The box of known cells, rows from the lowest: neither turned nor
    /// mirrored.
    #[test]
    fn a_told_map_is_the_block_of_its_known_cells() {
        let posted = Posted::default();
        posted.keep();
        let mut told = ToldMap::new(&posted);
        told.line(1, [0.0; 2], b"@map 4 3 0.1 -1.0 2.0 ?????#.?????", &posted);
        let (head, cells) = block(&posted);
        assert_eq!((head.status, head.width, head.height, cells), (MAP_OK, 2, 1, vec![1, 2]));
        assert!((head.left + 0.9).abs() < 1e-9 && (head.bottom - 2.1).abs() < 1e-9 && head.cell == 0.1);
        told.line(2, [0.0; 2], b"@map 3 2 0.05 0 0 #.??.#", &posted);
        assert_eq!(block(&posted).1, [1, 2, 0, 0, 2, 1]);
        told.line(3, [0.0; 2], b"@map 2 1 0.05 0 0 ??", &posted);
        assert_eq!((block(&posted).0.status, block(&posted).1), (MAP_EMPTY, vec![]));
    }

    #[test]
    fn a_map_too_large_is_told_as_unreadable_and_the_last_one_stays() {
        let posted = Posted::default();
        posted.keep();
        let mut told = ToldMap::new(&posted);
        told.line(1, [0.0; 2], b"@map 1 1 0.05 0 0 #", &posted);
        told.line(2, [0.0; 2], b"@map 2000 2000 0.05 0 0 #", &posted);
        let (head, cells) = block(&posted);
        assert_eq!((head.status, &head.why[..5], cells), (MAP_UNREADABLE, &b"size\0"[..], vec![1]));
    }

    /// The pose a library tells is that of the instant: no lag.
    #[test]
    fn a_told_path_is_fitted_to_the_true_one() {
        let posted = Posted::default();
        posted.keep();
        let mut told = ToldMap::new(&posted);
        for step in 0..12u32 {
            let along = f64::from(step) * 0.2;
            let line = format!("@pose {along} 0 0");
            told.line(u64::from(step) * 500_000_000, [3.0, 1.0 + along], line.as_bytes(), &posted);
        }
        let (head, _) = block(&posted);
        assert_eq!((head.pairs, head.fitted), (8, 1));
        assert!((head.angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9 && head.rms < 1e-9, "{head:?}");
        assert!((head.tx - 3.0).abs() < 1e-9 && (head.ty - 1.0).abs() < 1e-9, "{head:?}");
    }
}
