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

    /// Each cell's room, in the order of the grid.
    pub fn rooms(&self) -> &[u8] {
        &self.rooms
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

/// Pose pairs the fit waits for.
pub const POSES_WANTED: u32 = 5;

/// What the views say of the robot's map is made from. The macOS app gives its
/// own reading of the map.
#[derive(Clone, Debug, Default)]
pub struct Said {
    /// The MCU alone runs: nothing makes a map.
    pub bench: bool,
    /// This run tells the robot's map.
    pub told: bool,
    pub running: bool,
    /// The engine's status of the map, none before it was first read.
    pub status: Option<u32>,
    /// Why it could not be read.
    pub why: String,
    /// The box of known cells, and the side of a cell in metres.
    pub width: u32,
    pub height: u32,
    pub cell: f64,
    pub walls: u64,
    /// The rooms, none while the map is not divided.
    pub rooms: Option<u64>,
    pub path: u64,
    /// The virtual time of the newest change, seconds.
    pub time: Option<f64>,
    pub pairs: u32,
    /// How the map lies in the scene: the root mean square and largest
    /// distance in metres, and the turn in radians.
    pub fit: Option<[f64; 3]>,
    /// Where the robot believes it is, in its map's metres.
    pub pose: Option<[f64; 2]>,
}

impl Said {
    fn empty(&self) -> bool {
        self.width == 0 || self.height == 0
    }
    /// The map comes without a pose: it never gets a fit.
    fn unplaced(&self) -> bool {
        self.why.starts_with(MAP_UNPLACED)
    }

    /// Why there is no map to show, if there is none.
    pub fn state(&self) -> Option<String> {
        if !self.empty() {
            return None;
        }
        Some(if self.bench {
            s::status_not_simulated()
        } else if !self.told {
            s::map_no_linux()
        } else {
            match self.status {
                None if self.running => s::map_waiting(),
                None => s::map_none(),
                Some(MAP_NONE) => s::map_not_created(),
                Some(MAP_EMPTY) => s::map_empty(),
                Some(MAP_UNREADABLE) => unreadable(&self.why),
                _ => s::map_waiting(),
            }
        })
    }

    /// The map's size and age in a line, or why there is none.
    pub fn line(&self) -> String {
        if let Some(state) = self.state() {
            return state;
        }
        let mut parts = vec![s::map_wall_cells(self.walls)];
        if let Some(rooms) = self.rooms {
            parts.push(s::map_room_count(rooms));
        }
        parts.push(s::map_path_points(self.path));
        if self.status == Some(MAP_UNREADABLE) {
            parts.push(unreadable(&self.why));
        }
        if let Some(time) = self.time {
            // One word, which no card breaks.
            parts.push(format!("T+\u{a0}{}", units::clock(time)));
        }
        parts.join(" · ")
    }

    /// How well the map lies in the scene, or why it does not yet.
    pub fn alignment(&self) -> String {
        if self.unplaced() {
            return s::map_unplaced();
        }
        if let Some([rms, peak, angle]) = self.fit {
            return s::map_aligned(
                self.pairs.into(),
                &format!("{:.1}", rms * 100.),
                &format!("{:.1}", peak * 100.),
                &units::degrees(angle),
            );
        }
        if self.pairs < POSES_WANTED {
            return s::map_poses_wanted(self.pairs.into(), POSES_WANTED.into());
        }
        s::map_move_further()
    }

    /// The size of the map, the poses that fit it and how well, or why not.
    pub fn summary(&self) -> String {
        if self.empty() {
            return self.state().unwrap_or_else(s::map_waiting);
        }
        let fit = match self.fit {
            Some([rms, peak, _]) => s::map_fit(
                &format!("{:.2}", rms * 100.),
                &format!("{:.2}", peak * 100.),
            ),
            None => self.alignment(),
        };
        let size = s::map_size(
            &self.width.to_string(),
            &self.height.to_string(),
            self.pairs.into(),
        );
        format!("{size} · {fit}")
    }

    /// Which way the comparison's middle map is turned; none for a map that
    /// cannot lie in the scene.
    pub fn orientation(&self) -> Option<String> {
        match self.fit {
            Some([_, _, angle]) => Some(s::map_turned(&units::degrees(angle))),
            None => (!self.unplaced()).then(s::map_not_turned),
        }
    }

    /// The map for a screen reader.
    pub fn description(&self) -> String {
        if self.empty() {
            return format!("{}: {}", s::map_title(), self.line());
        }
        let metres = |cells: u32| format!("{:.1}", f64::from(cells) * self.cell);
        let mut text = s::map_mapped(
            &s::map_title(),
            &metres(self.width),
            &metres(self.height),
            &s::map_wall_cells(self.walls),
            &s::map_path_points(self.path),
        );
        if let Some(rooms) = self.rooms {
            text += &format!(", {}", s::map_room_count(rooms));
        }
        if let Some([x, y]) = self.pose {
            text += &format!(
                ", {}",
                s::map_believed(&units::metres(x), &units::metres(y))
            );
        }
        text + "."
    }
}

impl Session {
    /// The map as the words are made from it.
    fn map_said(&self) -> Said {
        let m = &self.map;
        let head = &m.head;
        let read = m.revision > 0;
        Said {
            bench: self.config.bench(),
            told: self.parts.robot_map,
            running: self.running(),
            status: read.then_some(head.status),
            why: crate::text(&head.why).into_owned(),
            width: if m.is_empty() { 0 } else { head.width },
            height: if m.is_empty() { 0 } else { head.height },
            cell: head.cell,
            walls: m.grid.iter().filter(|&&v| v == 1).count() as u64,
            rooms: (!m.labels.is_empty()).then_some(m.labels.len() as u64),
            path: m.path.len() as u64,
            time: read.then_some(head.ns as f64 / 1e9),
            pairs: head.pairs,
            fit: m.fitted().then_some([head.rms, head.peak, head.angle]),
            pose: (head.pose_valid != 0).then_some([head.x, head.y]),
        }
    }

    /// Why there is no map to show, if there is none.
    pub fn map_state(&self) -> Option<String> {
        self.map_said().state()
    }

    /// The map's size and age in a line, or why there is none.
    pub fn map_line(&self) -> String {
        self.map_said().line()
    }

    /// How well the map lies in the scene, or why it does not yet.
    pub fn map_alignment(&self) -> String {
        self.map_said().alignment()
    }

    /// Which way the comparison's middle map is turned; none for a map that
    /// cannot lie in the scene.
    pub fn map_orientation(&self) -> Option<String> {
        self.map_said().orientation()
    }

    /// The line under the map's own window.
    pub fn map_summary(&self) -> String {
        self.map_said().summary()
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

fn unreadable(why: &str) -> String {
    let reason = match why {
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
    fn the_time_of_the_map_does_not_break_over_two_lines() {
        let map = Said {
            told: true,
            status: Some(0),
            width: 1,
            height: 1,
            time: Some(60.),
            ..Said::default()
        };
        assert!(map.line().ends_with("T+\u{a0}01:00.000"), "{}", map.line());
    }

    #[test]
    fn a_map_without_a_pose_is_not_waited_for() {
        let mut map = Said {
            pairs: POSES_WANTED,
            ..Said::default()
        };
        assert_eq!(map.alignment(), s::map_move_further());
        map.why = MAP_UNPLACED.into();
        assert_eq!(map.alignment(), s::map_unplaced());
        assert_eq!(map.orientation(), None);
    }

    #[test]
    fn a_map_without_enough_poses_waits_for_them() {
        let map = Said {
            pairs: 2,
            ..Said::default()
        };
        assert_eq!(map.alignment(), s::map_poses_wanted(2, POSES_WANTED.into()));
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
