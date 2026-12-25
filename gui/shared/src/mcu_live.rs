// SPDX-License-Identifier: Apache-2.0
//! The live row the views draw for an MCU alone. What its firmware is given,
//! its sensors included, is the engine's live row; where it stands is the MCU's
//! row, which is also told after a placing that no step of the physics follows.
//! Without an engine's row, which only a board with a body has, the MCU's row
//! says all there is.
use sweepersim_engine::{
    host::{LiveRow, McuRow, MCU_MOVES},
    imu_counts, robot_live, truth,
};

/// The floor sensors an MCU alone tells of.
const FLOOR_SENSORS: u32 = 0b1111;

pub(crate) fn live_row(row: &McuRow, sensed: Option<&LiveRow>) -> LiveRow {
    if let Some(sensed) = sensed {
        return LiveRow {
            ns: sensed.ns.max(row.ns),
            pose: row.pose,
            ..*sensed
        };
    }
    from_mcu(row)
}

fn from_mcu(row: &McuRow) -> LiveRow {
    let mut live = LiveRow {
        ns: row.ns,
        sequence: row.tick + 1,
        velocity: [(row.rim[0] + row.rim[1]) / 2., 0.],
        rim: row.rim,
        duty: row.duty,
        pulses: row.pulses,
        pose: row.pose,
        ..LiveRow::default()
    };
    // Only a body has something to feel.
    if row.flags & MCU_MOVES != 0 {
        live.bumper = row.bumper;
        live.cliff = row.cliff;
        (live.raw_gyro, live.raw_accel) = imu_counts(row.accel, row.gyro);
        // The floor sensors are told as floor or none, without their codes,
        // as a firmware library has them.
        live.flags |= robot_live::SIL | FLOOR_SENSORS * robot_live::FIRST_CLIFF;
        live.flags |= robot_live::IMU_VALID;
    }
    if row.scanner_rpm >= 0. {
        live.rpm = row.scanner_rpm;
        live.flags |= truth::FLAG_HEAD;
        if row.scanner_rpm > 0. {
            live.flags |= truth::FLAG_SPINNING;
        }
    }
    live
}
