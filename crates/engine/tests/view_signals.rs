// SPDX-License-Identifier: Apache-2.0
//! Exercise the C interface with synthetic rows, without a board worker.
use sweepersim_engine::robot_live::{RobotLiveV1, SIZE};
use std::ffi::c_void;
use std::mem::size_of;

#[repr(C)]
#[derive(Default, Debug, PartialEq, Clone, Copy)]
struct Signals {
    abi: u32,
    size: u32,
    sil: u32,
    lidar: u32,
    rays: u64,
    imu: u32,
    hz: u32,
    gyro: [f64; 3],
    accel: [f64; 3],
    wall: u32,
    selected: u32,
    adc: u32,
    cliff: [u32; 4],
    bumper: [u32; 2],
    wheel: [u32; 2],
    ir: u32,
    masks: [u32; 3],
    beams: [[u32; 4]; 3],
    dock: [u32; 4],
}

unsafe extern "C" {
    fn sweepersim_native_view_signals_v1(row: *const RobotLiveV1, out: *mut Signals) -> i32;
    fn sweepersim_native_view_create_v1() -> *mut c_void;
    fn sweepersim_native_view_reset_v1(v: *mut c_void) -> i32;
    fn sweepersim_native_view_free_v1(v: *mut c_void);
    fn sweepersim_native_view_cleaning_v1(v: *mut c_void, active: u32) -> i32;
    fn sweepersim_native_view_clean_command_v1(v: *mut c_void, key: u32) -> i32;
}

fn signals(row: &RobotLiveV1) -> Signals {
    let mut out = Signals {
        size: size_of::<Signals>() as u32,
        ..Default::default()
    };
    assert_eq!(unsafe { sweepersim_native_view_signals_v1(row, &mut out) }, 0);
    assert_eq!(out.abi, 1);
    out
}

#[test]
fn no_power_evidence_from_pose_ir_or_a_silent_row() {
    let mut row = RobotLiveV1 {
        abi: 1,
        size: SIZE,
        pose: [1.232, 1.5, std::f64::consts::PI],
        ..Default::default()
    };
    let absent = signals(&row);
    assert_eq!(absent.ir, 0);
    assert_eq!(absent.dock, [0; 4]);
    row.flags = 0x0231_1000;
    let ir_without_power = signals(&row);
    assert_eq!(ir_without_power.masks, [1, 3, 2]);
    assert_eq!(ir_without_power.beams[1], [1, 1, 0, 0]);
    assert_eq!(ir_without_power.dock, [0; 4]);
    row.flags = 0x0000_3000;
    let dark = signals(&row);
    assert_eq!(dark.ir, 1);
    assert_eq!(dark.masks, [0; 3]);
    assert_eq!(dark.dock, [1; 4]);
    row.flags |= 0xc000;
    assert_eq!(signals(&row).dock, [2, 2, 1, 1]);
    row.flags = 0x1000_6000;
    assert_eq!(signals(&row).dock, [2, 1, 2, 1]);
    row.flags |= 0x2000_0000;
    assert_eq!(signals(&row).dock, [2, 1, 2, 2]);
    row.flags = 0x3000_c080;
    assert_eq!(signals(&row).dock, [0; 4]);
}

#[test]
fn signals_require_complete_structures_and_support_negative_axes() {
    let mut row = RobotLiveV1 {
        abi: 1,
        size: SIZE,
        flags: 0xd5f,
        raw_gyro: [-1024, 0, 1024],
        raw_accel: [-8192, 0, 16384],
        rim: [-0.1, 0.2],
        bumper: 1,
        cliff: 4,
        rays: 214,
        imu_hz: 100,
        ..Default::default()
    };
    assert_eq!(SIZE, 184);
    let mut out = signals(&row);
    assert_eq!(out.cliff, [2, 0, 3, 2]);
    assert_eq!(out.bumper, [1, 0]);
    assert_eq!(out.wheel, [2, 1]);
    assert_eq!(out.accel, [-9.80665 / 2., 0., 9.80665]);
    assert!((out.gyro[2] - 1.09149277184).abs() < 1e-10);
    assert_eq!((out.hz, out.rays, out.wall, out.lidar), (100, 214, 2, 2));
    row.flags = 0x100;
    assert_eq!(signals(&row).cliff, [1, 0, 0, 0]);
    row.flags |= 0x80;
    assert_eq!(signals(&row).cliff, [2, 0, 0, 0]);
    let saved = out;
    row.abi = 2;
    assert_eq!(unsafe { sweepersim_native_view_signals_v1(&row, &mut out) }, -1);
    assert_eq!(out, saved);
    row.abi = 1;
    row.size -= 1;
    assert_eq!(unsafe { sweepersim_native_view_signals_v1(&row, &mut out) }, -1);
    assert_eq!(out, saved);
    row.size = SIZE;
    out.size -= 1;
    let short = out;
    assert_eq!(unsafe { sweepersim_native_view_signals_v1(&row, &mut out) }, -1);
    assert_eq!(out, short);
}

#[test]
fn commands_are_per_view_readable_resettable_and_share_the_previous_api() {
    unsafe {
        let a = sweepersim_native_view_create_v1();
        let b = sweepersim_native_view_create_v1();
        let apply = |key| sweepersim_native_view_clean_command_v1(a, key);
        assert_eq!(
            [0, 1, 0, 1, 3, 2, 4, 0].map(apply),
            [0, 1, 1, 0, 1, 0, 1, 1]
        );
        assert_eq!(sweepersim_native_view_clean_command_v1(b, 0), 0);
        assert_eq!(apply(5), -1);
        assert_eq!(apply(0), 1);
        assert_eq!(sweepersim_native_view_reset_v1(a), 0);
        assert_eq!(apply(0), 0);
        assert_eq!(sweepersim_native_view_cleaning_v1(a, 1), 0);
        assert_eq!(apply(0), 1);
        sweepersim_native_view_free_v1(a);
        sweepersim_native_view_free_v1(b);
    }
}
