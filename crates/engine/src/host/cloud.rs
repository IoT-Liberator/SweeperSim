// SPDX-License-Identifier: Apache-2.0
//! Every place the scanner's light came back from in a run: one point for each
//! cell of space, the first one seen, so that what is held follows the surfaces
//! and not the length of the run.

use super::{history::Taken, rows::*};
use crate::sensors::lidar::Ray;

/// The side of a cell, m.
const CELL: f64 = 0.005;

#[derive(Default)]
pub(crate) struct Cloud {
    points: Vec<CloudRow>,
    /// The cells that have their point.
    taken: std::collections::HashSet<u64>,
    /// Which cloud this is: the upper half of a reader's cursor.
    generation: u32,
}

/// The cell of a place as one number: 21 bits an axis, which repeat every
/// 10 km.
fn cell(place: [f64; 3]) -> u64 {
    place.iter().fold(0, |key, &v| {
        key << 21 | ((v / CELL).floor() as i64 as u64 & 0x1f_ffff)
    })
}

impl Cloud {
    /// Where the light of each ray with an echo ended: of one that panes
    /// turned, at the end of its true way.
    pub(crate) fn add(&mut self, rays: &[Ray]) {
        for ray in rays.iter().filter(|ray| ray.distance > 0.0) {
            let turns = ray.bend.turns;
            let place = if turns == 0 {
                ray.end
            } else {
                ray.bend.places[turns as usize]
            };
            if self.points.len() < CLOUD_POINTS && self.taken.insert(cell(place)) {
                let [x, y, z] = place.map(|v| v as f32);
                let kind = if turns == 0 { 0 } else { CLOUD_MIRRORED };
                self.points.push(CloudRow { x, y, z, kind });
            }
        }
    }

    /// Begin another cloud, empty.
    pub(crate) fn clear(&mut self) {
        *self = Self {
            generation: self.generation.wrapping_add(1),
            ..Self::default()
        };
    }

    /// The points from the cursor `after` on, as many as `out` holds and at
    /// most [`CLOUD_BATCH`]; from the first one where the cursor is of an
    /// earlier cloud. `None` for a cursor no read has given.
    pub(crate) fn read(&self, after: u64, out: &mut [CloudRow]) -> Option<Taken> {
        let start = if (after >> 32) as u32 == self.generation {
            after as u32 as usize
        } else {
            0
        };
        let rest = self.points.get(start..)?;
        let count = rest.len().min(out.len()).min(CLOUD_BATCH);
        out[..count].copy_from_slice(&rest[..count]);
        Some(Taken {
            count,
            next: u64::from(self.generation) << 32 | (start + count) as u64,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sensors::lidar::Bend;

    fn ray(end: [f64; 3], distance: f64) -> Ray {
        Ray {
            tick: 0,
            bin: 0,
            origin: [0.0, 0.0, 0.1],
            end,
            distance,
            bend: Bend::default(),
            blocked: false,
        }
    }

    /// The reader that lays one read after another.
    fn read(cloud: &Cloud, after: &mut u64, held: &mut Vec<CloudRow>) {
        let mut out = [CloudRow::default(); 2];
        loop {
            let taken = cloud.read(*after, &mut out).unwrap();
            if taken.next - taken.count as u64 != *after {
                held.clear();
            }
            held.extend_from_slice(&out[..taken.count]);
            *after = taken.next;
            if taken.count == 0 {
                return;
            }
        }
    }

    #[test]
    fn a_cell_keeps_its_first_point_and_only_echoes_count() {
        let mut cloud = Cloud::default();
        cloud.add(&[
            ray([1.001, 2.001, 0.1], 1.0),
            ray([1.004, 2.004, 0.1], 1.0),
            ray([1.006, 2.001, 0.1], 1.0),
        ]);
        cloud.add(&[
            ray([1.001, 2.001, 0.1], 1.0),
            ray([3.0, 3.0, 0.1], 0.0),
            ray([-0.001, 0.0, 0.0], 1.0),
        ]);
        let (mut after, mut held) = (0, Vec::new());
        read(&cloud, &mut after, &mut held);
        let places: Vec<_> = held.iter().map(|p| (p.x, p.y, p.z, p.kind)).collect();
        assert_eq!(
            places,
            [
                (1.001, 2.001, 0.1, 0),
                (1.006, 2.001, 0.1, 0),
                (-0.001, 0.0, 0.0, 0)
            ]
        );
    }

    #[test]
    fn a_ray_turned_by_glass_marks_where_its_light_truly_ended() {
        let mut turned = ray([3.0, 0.0, 0.1], 3.0);
        turned.bend.turns = 1;
        turned.bend.places[..2].copy_from_slice(&[[2.0, 0.0, 0.1], [2.0, 1.0, 0.1]]);
        let mut cloud = Cloud::default();
        cloud.add(&[turned]);
        let (mut after, mut held) = (0, Vec::new());
        read(&cloud, &mut after, &mut held);
        assert_eq!(
            held,
            [CloudRow {
                x: 2.0,
                y: 1.0,
                z: 0.1,
                kind: CLOUD_MIRRORED
            }]
        );
    }

    #[test]
    fn a_reader_is_told_that_the_cloud_began_anew() {
        let mut cloud = Cloud::default();
        cloud.add(&[
            ray([1.0, 0.0, 0.1], 1.0),
            ray([2.0, 0.0, 0.1], 2.0),
            ray([3.0, 0.0, 0.1], 3.0),
        ]);
        let (mut after, mut held) = (0, Vec::new());
        read(&cloud, &mut after, &mut held);
        assert_eq!(held.len(), 3);
        cloud.clear();
        cloud.add(&[ray([4.0, 0.0, 0.1], 4.0)]);
        read(&cloud, &mut after, &mut held);
        assert_eq!((held.len(), held[0].x), (1, 4.0));
        assert_eq!(cloud.read(after + 1, &mut [CloudRow::default()]), None);
    }
}
