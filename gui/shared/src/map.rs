// SPDX-License-Identifier: Apache-2.0
//! The map and the path the robot itself believes in, and how they lie in the
//! scene. Metres of the robot's own map.
use crate::reference::Reference;
use crate::strings as s;
use crate::{units, Session};
use sweepersim_engine::{
    derived::RoomLabel,
    host::{MapHead, MAP_EMPTY, MAP_NONE, MAP_UNPLACED, MAP_UNREADABLE},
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

    #[cfg(test)]
    pub(crate) fn set_rooms(&mut self, rooms: Vec<u8>) {
        self.rooms = rooms;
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

/// What the views of the robot's map say about it, in words.
impl Session {
    /// Why there is no map to show, if there is none.
    pub fn map_state(&self) -> Option<String> {
        let m = &self.map;
        if !m.is_empty() {
            return None;
        }
        Some(if self.config.bench() {
            s::status_not_simulated()
        } else if !self.parts.robot_map {
            s::map_no_linux()
        } else if m.revision == 0 && self.running() {
            s::map_waiting()
        } else if m.revision == 0 {
            s::map_none()
        } else {
            match m.head.status {
                MAP_NONE => s::map_not_created(),
                MAP_EMPTY => s::map_empty(),
                MAP_UNREADABLE => unreadable(&m.head.why),
                _ => s::map_waiting(),
            }
        })
    }

    /// The map's size and age in a line, or why there is none.
    pub fn map_line(&self) -> String {
        if let Some(state) = self.map_state() {
            return state;
        }
        let m = &self.map;
        let walls = m.grid.iter().filter(|&&v| v == 1).count();
        let mut parts = vec![s::map_wall_cells(walls as u64)];
        if !m.labels.is_empty() {
            parts.push(s::map_room_count(m.labels.len() as u64));
        }
        parts.push(s::map_path_points(m.path.len() as u64));
        if m.head.status == MAP_UNREADABLE {
            parts.push(unreadable(&m.head.why));
        }
        parts.join(" · ")
    }

    /// How well the map lies in the scene, or why it does not yet.
    pub fn map_alignment(&self) -> String {
        let m = &self.map;
        if !m.fitted() {
            return m.unfitted();
        }
        s::map_aligned(
            m.head.pairs.into(),
            &format!("{:.1}", m.head.rms * 100.),
            &format!("{:.1}", m.head.peak * 100.),
            &units::degrees(m.head.angle),
        )
    }

    /// Which way the comparison's middle map is turned; none for a map that
    /// cannot lie in the scene.
    pub fn map_orientation(&self) -> Option<String> {
        let m = &self.map;
        if m.fitted() {
            Some(s::map_turned(&units::degrees(m.head.angle)))
        } else {
            (!m.head.why.starts_with(MAP_UNPLACED.as_bytes())).then(s::map_not_turned)
        }
    }
}

/// What the comparison of the robot's map with the scene says around its maps.
pub struct Comparison {
    /// The map's size and age.
    pub figures: String,
    /// How well it lies in the scene.
    pub alignment: String,
    /// Which way the middle map is turned, and what the ideal scan is, where
    /// there is something to say of either.
    pub notes: Vec<String>,
}

impl Session {
    /// Ask for what the comparison draws besides the map; true once the ideal
    /// scan of the scene is there.
    pub fn want_ideal_scan(&mut self) -> bool {
        // A scene drawn from a mesh is compared with the ideal scan of it.
        if self.scene.mesh.is_none() {
            return false;
        }
        self.request_reference();
        matches!(self.reference, Reference::Ready(_))
    }

    pub fn comparison(&self) -> Comparison {
        let scanned = self.scene.mesh.is_some() && matches!(self.reference, Reference::Ready(_));
        let mut notes = Vec::from_iter(self.map_orientation());
        if scanned {
            notes.push(s::map_ideal_legend());
        }
        Comparison {
            figures: self.map_line(),
            alignment: self.map_alignment(),
            notes,
        }
    }
}

fn unreadable(why: &[u8]) -> String {
    let why = crate::text(why);
    let reason = match why.as_ref() {
        "kernel" => s::map_reason_kernel(),
        "ambiguous" => s::map_reason_ambiguous(),
        "busy" => s::map_reason_busy(),
        "swapped" => s::map_reason_swapped(),
        "corrupt" => s::map_reason_corrupt(),
        "size" => s::map_reason_size(),
        other => other.to_owned(),
    };
    s::map_cannot_read(&reason)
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
