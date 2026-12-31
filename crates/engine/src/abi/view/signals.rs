// SPDX-License-Identifier: Apache-2.0
//! Derived indicators for a single RobotLiveV1 sample. No new sensor reads.
use crate::{host::LiveRow, observe::latest_io::*, sensors::imu};
use std::mem::size_of;

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct Signals {
    abi: u32,
    size: u32,
    pub sil: u32,
    pub lidar: u32,
    pub rays: u64,
    pub imu: u32,
    pub imu_hz: u32,
    pub gyro: [f64; 3],
    pub accel: [f64; 3],
    pub wall: u32,
    pub wall_selected: u32,
    pub cliff_adc: u32,
    pub cliff: [u32; 4],
    pub bumper: [u32; 2],
    pub wheel: [u32; 2],
    pub ir: u32,
    pub masks: [u32; 3],
    pub sectors: [[u32; 4]; 3],
    pub dock: [u32; 4],
}

/// What the sensors of a row tell; zero is not modelled.
impl From<&LiveRow> for Signals {
    fn from(row: &LiveRow) -> Self {
        Self::from(&RobotLiveV1 {
            sequence: row.sequence,
            rim: row.rim,
            flags: row.flags,
            bumper: row.bumper,
            cliff: row.cliff,
            raw_gyro: row.raw_gyro,
            raw_accel: row.raw_accel,
            imu_hz: row.imu_hz,
            rays: row.rays,
            ..Default::default()
        })
    }
}

impl From<&RobotLiveV1> for Signals {
    fn from(row: &RobotLiveV1) -> Self {
        let has = |mask| row.flags & mask != 0;
        let sil = has(SIL);
        let mut out = Self {
            abi: 1,
            size: size_of::<Self>() as u32,
            sil: sil.into(),
            wall_selected: has(WALL_SELECTED).into(),
            cliff_adc: has(CLIFF_ADC).into(),
            cliff: std::array::from_fn(|i| {
                if !has(FIRST_CLIFF << i) {
                    0
                } else if !has(CLIFF_ADC) && !sil {
                    1
                } else {
                    2 + ((row.cliff >> i) & 1)
                }
            }),
            bumper: [row.bumper & 1, (row.bumper >> 1) & 1],
            wheel: row.rim.map(|r| {
                if r > 0. {
                    1
                } else if r < 0. {
                    2
                } else {
                    0
                }
            }),
            ..Self::default()
        };
        if has(1) {
            out.lidar = 1 + u32::from(has(2));
            out.rays = row.rays;
        }
        if has(HAS_WALL) {
            out.wall = 1 + u32::from(has(WALL_VALID));
        }
        if has(IMU_VALID) {
            out.imu = 1;
            out.imu_hz = row.imu_hz;
            out.gyro = row.raw_gyro.map(|v| f64::from(v) * imu::GYRO_PER_COUNT);
            out.accel = row.raw_accel.map(|v| f64::from(v) * imu::ACCEL_PER_COUNT);
        }
        if has(HAS_DOCK_IR) {
            out.ir = 1;
            out.masks = [16, 20, 24].map(|shift| (row.flags >> shift) & 15);
            out.sectors = out
                .masks
                .map(|mask| std::array::from_fn(|i| (mask >> i) & 1));
        }
        if has(NO_STATION) {
            out.ir = 2;
        }
        if has(HAS_DOCK_POWER) {
            out.dock = [DOCK_SEATED, DOCK_PILOT, DOCK_RATED, CELL_CHARGING]
                .map(|mask| 1 + u32::from(has(mask)));
        }
        out
    }
}

/// # Safety
/// Caller provides aligned, valid, disjoint buffers as specified in view-signals.h.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_signals_v1(
    row: *const RobotLiveV1,
    out: *mut Signals,
) -> i32 {
    if row.is_null()
        || out.is_null()
        // SAFETY: both are not null, and aligned and readable by the caller's promise.
        || unsafe {
            (*row).abi != 1 || (*row).size != SIZE || (*out).size != size_of::<Signals>() as u32
        }
    {
        return -1;
    }
    // SAFETY: as above; both sizes are right, and the two do not overlap.
    unsafe { out.write(Signals::from(&*row)) };
    0
}
