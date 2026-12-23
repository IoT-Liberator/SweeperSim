// SPDX-License-Identifier: Apache-2.0
//! Stateless, additive view ABI. All model/presentation transforms use neutral
//! world-space vertices in millimetres. Layout and camera belong to the caller.
use crate::observe::physics_history::{PhysicsV1, SIZE};
use rapier3d_f64::glamx::{DMat4 as Mat, DVec3 as Vec3};
use std::f64::consts::PI;

// Public order shared with the Swift binder.
// Positional: the index of each variant is the ABI, so those no code here
// names (the station bones) stay.
#[allow(dead_code)]
#[derive(Clone, Copy)]
#[repr(usize)]
enum Bone {
    Case,
    Bumper,
    Cap,
    Scanner,
    Beam,
    Left,
    Right,
    Fork,
    Roller,
    Main,
    SideA,
    SideB,
    Dock,
    Ground,
    StationGround,
    Indicator,
    ArmL,
    ArmR,
}
const COUNT: usize = Bone::ArmR as usize + 1;
const _: () = assert!(COUNT == 18);
type Pivots = [[f32; 3]; COUNT];
type Output = [[f32; 16]; COUNT];

fn finite(f: &PhysicsV1) -> bool {
    [
        f.roll, f.pitch, f.yaw_rate, f.swivel, f.roller, f.bumper, f.cap, f.head, f.rpm,
    ]
    .iter()
    .chain(&f.accel)
    .chain(&f.suspension)
    .chain(&f.compression)
    .chain(&f.angle)
    .chain(&f.speed)
    .chain(&f.rim)
    .chain(&f.load)
    .all(|x| x.is_finite())
}

fn pose(f: &PhysicsV1, pivots: &Pivots, main: f64, side: f64) -> Output {
    use Bone::*;
    let translate = Mat::from_translation;
    let pivot = |bone: Bone, rotation: Mat| {
        let c = Vec3::from_array(pivots[bone as usize].map(f64::from));
        translate(c) * rotation * translate(-c)
    };
    let body = Mat::from_rotation_y(f.pitch) * Mat::from_rotation_x(f.roll);
    let mut m = [Mat::IDENTITY; COUNT];
    m[Case as usize] = body;
    m[Indicator as usize] = body;
    m[Bumper as usize] = body * translate(Vec3::X * (1000. * f.bumper));
    let cap = if f.flags & 16 != 0 { f.cap } else { 0. };
    m[Cap as usize] = body * translate(Vec3::Z * (1000. * cap));
    let head = if f.flags & 1 != 0 { f.head } else { 0. };
    m[Scanner as usize] = body * pivot(Scanner, Mat::from_rotation_z(head));
    m[Beam as usize] = m[Scanner as usize];
    for (i, arm, wheel) in [(0, ArmL, Left), (1, ArmR, Right)] {
        let hub = body * translate(Vec3::Z * (1000. * f.suspension[i]));
        m[arm as usize] = hub;
        m[wheel as usize] = hub * pivot(wheel, Mat::from_rotation_y(f.angle[i]));
    }
    let fork = body * pivot(Fork, Mat::from_rotation_z(f.swivel));
    let roll = if f.flags & 32 != 0 { f.roller } else { 0. };
    m[Fork as usize] = fork;
    m[Roller as usize] = fork * pivot(Roller, Mat::from_rotation_y(roll));
    m[Main as usize] = body * pivot(Main, Mat::from_rotation_y(main));
    for brush in [SideA, SideB] {
        let i = brush as usize;
        let angle = if pivots[i][1] > 0. { -side } else { side };
        m[i] = body * pivot(brush, Mat::from_rotation_z(angle));
    }
    m.map(|a| a.as_mat4().to_cols_array())
}

/// Returns 1 when Beam/Indicator should light, 0 otherwise, or -1 on invalid
/// input without writing any output. A missing or foreign sample resets every
/// bone. Preview callers supply a neutral PhysicsV1 with the selected model.
///
/// # Safety
/// Non-null inputs must be readable (54 floats for pivots, a PhysicsV1 for
/// frame). Output must be writable for capacity matrices of 16 float32 each.
/// All buffers are borrowed for this call only and must not overlap.
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_rig_v1(
    model: u32,
    frame: *const PhysicsV1,
    live: u32,
    pivots: *const f32,
    main_rpm: f64,
    side_rpm: f64,
    main_seconds: f64,
    side_seconds: f64,
    out: *mut f32,
    capacity: u32,
) -> i32 {
    if !(1..=sweepersim_robots::MAX_ID).contains(&model)
        || live > 1
        || pivots.is_null()
        || out.is_null()
        || capacity < COUNT as u32
        || [main_rpm, side_rpm, main_seconds, side_seconds]
            .iter()
            .any(|v| !v.is_finite() || *v < 0.)
    {
        return -1;
    }
    let main = main_seconds * main_rpm * PI / 30.;
    let side = side_seconds * side_rpm * PI / 30.;
    let p = unsafe { pivots.cast::<Pivots>().read_unaligned() };
    if !main.is_finite() || !side.is_finite() || p.iter().flatten().any(|v| !v.is_finite()) {
        return -1;
    }
    let mut light = false;
    let mut matrices = [Mat::IDENTITY.as_mat4().to_cols_array(); COUNT];
    if !frame.is_null() {
        // Check the header before accessing the complete row.
        let header = unsafe { frame.cast::<[u32; 2]>().read_unaligned() };
        if header != [1, SIZE] {
            return -1;
        }
        let f = unsafe { frame.read_unaligned() };
        if !finite(&f) {
            return -1;
        }
        if f.model == model {
            matrices = pose(&f, &p, main, side);
            // The lamp is on the LiDAR turret.
            let lamp = sweepersim_robots::by_id(model).is_none_or(|r| r.turret);
            light = live == 1 && lamp && f.flags & 3 == 3;
        }
    }
    if matrices.iter().flatten().any(|v| !v.is_finite()) {
        return -1;
    }
    unsafe { out.cast::<Output>().write_unaligned(matrices) };
    i32::from(light)
}
