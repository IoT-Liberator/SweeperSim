// SPDX-License-Identifier: Apache-2.0
//! Where a seated robot stands at a station, and how far a pose is from it.

use super::wrap;
use crate::dock::contacts_out;
use sweepersim_error::Error;

/// A station in a scene and the pose a seated robot has in front of it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Berth {
    /// The station's origin: `[x, y, yaw]`, facing into the room.
    pub station: [f64; 3],
    /// The axle middle of a seated robot, which faces the station with its
    /// front contacts, or away from it with its rear ones.
    pub seated: [f64; 3],
    /// A seated robot's heading against the station's.
    turn: f64,
}

/// A pose against a [`Berth`]. The first two are 0 when perfectly docked.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DockError {
    pub distance_m: f64,
    pub heading_error_rad: f64,
    pub from_station_origin_m: f64,
    pub from_station_outward_heading_rad: f64,
}

impl Berth {
    /// `description` is the station's SDF, `station` its pose in the scene and
    /// `contacts_ahead_m` how far ahead of the axle the robot's contacts are.
    /// A seated robot has its contacts on the station's.
    pub fn new(description: &str, station: [f64; 3], contacts_ahead_m: f64) -> Result<Self, Error> {
        let [x, y, yaw] = station;
        let ahead = contacts_out(description)? + contacts_ahead_m.abs();
        let turn = if contacts_ahead_m < 0.0 {
            0.0
        } else {
            std::f64::consts::PI
        };
        let seated = [
            x + ahead * yaw.cos(),
            y + ahead * yaw.sin(),
            wrap(yaw + turn),
        ];
        Ok(Self {
            station,
            seated,
            turn,
        })
    }

    pub fn error(&self, pose: [f64; 3]) -> DockError {
        let [x, y, yaw] = self.station;
        DockError {
            distance_m: (pose[0] - self.seated[0]).hypot(pose[1] - self.seated[1]),
            heading_error_rad: wrap(pose[2] - yaw - self.turn).abs(),
            from_station_origin_m: (pose[0] - x).hypot(pose[1] - y),
            from_station_outward_heading_rad: wrap(pose[2] - yaw).abs(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const STATION: &str = include_str!("../../../../robots/s50/dock.sdf");
    /// The S50's contacts, ahead of its axle.
    const AHEAD_M: f64 = 0.136;

    #[test]
    fn docking_error_follows_the_dock() {
        let moved = STATION.replace("0.096 ", "0.106 ");
        let at = [1.0, 2.0, 0.5_f64];
        // The springs are 0.106 m from the station's origin: the axle of a
        // seated S50 is 0.136 m further out.
        let pose = [
            at[0] + 0.242 * at[2].cos(),
            at[1] + 0.242 * at[2].sin(),
            at[2] + std::f64::consts::PI,
        ];
        let error = Berth::new(&moved, at, AHEAD_M).unwrap().error(pose);
        assert!(
            error.distance_m < 1e-9 && error.heading_error_rad < 1e-9,
            "{error:?}"
        );
    }

    #[test]
    fn contacts_behind_the_axle_seat_the_robot_facing_out() {
        let at = [1.0, 2.0, 0.5_f64];
        let berth = Berth::new(STATION, at, -0.095).unwrap();
        // The springs are 0.096 m from the S50 station's origin.
        let pose = [
            at[0] + 0.191 * at[2].cos(),
            at[1] + 0.191 * at[2].sin(),
            at[2],
        ];
        let error = berth.error(pose);
        assert!(
            error.distance_m < 1e-9 && error.heading_error_rad < 1e-9,
            "{error:?}"
        );
        assert_eq!(berth.seated[2], at[2]);
    }
}
