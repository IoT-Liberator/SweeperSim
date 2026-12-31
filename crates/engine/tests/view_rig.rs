// SPDX-License-Identifier: Apache-2.0
//! Exercise the real exported function with the public PhysicsV1 layout.
use std::ptr;
use sweepersim_engine::physics_history::{PhysicsV1, SIZE};

type Link = [f32; 16];
type Rig = [Link; 18];
type Pivots = [[f32; 3]; 18];
const ID: Link = [
    1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
];

extern "C" {
    fn sweepersim_native_view_rig_v1(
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
    ) -> i32;
}

fn apply(model: u32, f: &PhysicsV1, p: &Pivots, live: bool) -> (i32, Rig) {
    let mut out = [[-3.; 16]; 18];
    // SAFETY: `p` holds 54 floats and `out` the 18 matrices of `capacity`.
    let rc = unsafe {
        sweepersim_native_view_rig_v1(
            model,
            f,
            live.into(),
            p.as_ptr().cast(),
            60.,
            30.,
            0.25,
            0.5,
            out.as_mut_ptr().cast(),
            18,
        )
    };
    assert!(rc >= 0);
    (rc, out)
}

fn row(model: u32) -> PhysicsV1 {
    PhysicsV1 {
        abi: 1,
        size: SIZE,
        model,
        ..PhysicsV1::default()
    }
}

fn point(m: &Link, [x, y, z]: [f32; 3], expected: [f32; 3]) {
    for i in 0..3 {
        let v = m[i] * x + m[i + 4] * y + m[i + 8] * z + m[i + 12];
        assert!((v - expected[i]).abs() < 0.0001, "{v} != {}", expected[i]);
    }
    assert_eq!([m[3], m[7], m[11], m[15]], [0., 0., 0., 1.]);
}

#[test]
fn invalid_arguments_preserve_entire_output() {
    let mut p = [[0f32; 3]; 18];
    let piv = p.as_ptr().cast();
    let mut dst = [[-12f32; 16]; 19];
    let out = dst.as_mut_ptr().cast();
    let mut f = row(1);
    // SAFETY: `pivots` and `output` are null or the locals `p` and `dst`, large
    // enough, and `frame` is a live row.
    let bad = |model, frame, live, pivots, a, b, t, u, output, n| unsafe {
        assert_eq!(
            sweepersim_native_view_rig_v1(model, frame, live, pivots, a, b, t, u, output, n),
            -1
        )
    };
    bad(1, &f, 2, piv, 1., 1., 0., 0., out, 18);
    bad(1, &f, 0, ptr::null(), 1., 1., 0., 0., out, 18);
    bad(1, &f, 0, piv, 1., 1., 0., 0., ptr::null_mut(), 18);
    bad(1, &f, 0, piv, 1., 1., 0., 0., out, 17);
    for v in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -1.] {
        bad(1, &f, 0, piv, v, 1., 0., 0., out, 18);
        bad(1, &f, 0, piv, 1., v, 0., 0., out, 18);
        bad(1, &f, 0, piv, 1., 1., v, 0., out, 18);
        bad(1, &f, 0, piv, 1., 1., 0., v, out, 18);
    }
    bad(1, &f, 0, piv, f64::MAX, 1., 2., 0., out, 18);
    f.abi = 2;
    bad(1, &f, 0, piv, 1., 1., 0., 0., out, 18);
    f.abi = 1;
    f.size -= 1;
    bad(1, &f, 0, piv, 1., 1., 0., 0., out, 18);
    for invalid in [
        PhysicsV1 {
            head: f64::NAN,
            ..row(1)
        },
        PhysicsV1 {
            rpm: f64::INFINITY,
            ..row(1)
        },
        PhysicsV1 {
            bumper: f64::MAX,
            ..row(1)
        },
        PhysicsV1 {
            load: [0., f64::NAN],
            ..row(1)
        },
    ] {
        bad(1, &invalid, 0, piv, 1., 1., 0., 0., out, 18);
    }
    p[17][2] = f32::NAN;
    bad(1, &row(1), 0, p.as_ptr().cast(), 1., 1., 0., 0., out, 18);
    assert_eq!(dst, [[-12.; 16]; 19]);
}

#[test]
fn missing_or_foreign_sample_resets_every_bone_even_if_brush_time_is_nonzero() {
    let f = PhysicsV1 {
        roll: 1.,
        flags: 51,
        ..row(2)
    };
    let p = [[0f32; 3]; 18];
    assert_eq!(apply(1, &f, &p, true), (0, [ID; 18]));
    let mut dst = [[-3f32; 16]; 19];
    // SAFETY: null frame is allowed; `p` holds 54 floats, `dst` 19 matrices.
    let rc = unsafe {
        sweepersim_native_view_rig_v1(
            2,
            ptr::null(),
            1,
            p.as_ptr().cast(),
            1.,
            2.,
            3.,
            4.,
            dst.as_mut_ptr().cast(),
            19,
        )
    };
    assert_eq!(rc, 0);
    assert_eq!(&dst[..18], &[ID; 18]);
    assert_eq!(dst[18], [-3.; 16]);
}

#[test]
fn wheel_castor_scanner_and_local_mm_translations() {
    let half = std::f64::consts::FRAC_PI_2;
    let f = PhysicsV1 {
        flags: 51,
        head: half,
        swivel: half,
        roller: half,
        angle: [half, -half],
        suspension: [0.004, -0.002],
        bumper: -0.005,
        cap: -0.001,
        ..row(1)
    };
    let mut p = [[0.; 3]; 18];
    p[3] = [31., 0., 88.25];
    p[5] = [0., 119.5, 35.];
    p[6] = [0., -119.5, 35.];
    p[7] = [144., 0., 25.];
    p[8] = [135., 0., 12.5];
    let (active, m) = apply(1, &f, &p, true);
    assert_eq!(active, 1);
    point(&m[1], [0.; 3], [-5., 0., 0.]);
    point(&m[2], [0.; 3], [0., 0., -1.]);
    point(&m[3], [32., 0., 90.], [31., 1., 90.]);
    assert_eq!(m[3], m[4]);
    point(&m[5], [1., 119.5, 35.], [0., 119.5, 38.]);
    point(&m[6], [1., -119.5, 35.], [0., -119.5, 34.]);
    point(&m[7], [135., 0., 25.], [144., -9., 25.]);
    point(&m[8], [136., 0., 12.5], [144., -9., 11.5]);
    point(&m[16], [0.; 3], [0., 0., 4.]);
    point(&m[17], [0.; 3], [0., 0., -2.]);
    assert_eq!(apply(1, &f, &p, false), (0, m));
    let (_, blank) = apply(1, &PhysicsV1 { flags: 0, ..f }, &p, true);
    assert_eq!(blank[2], ID);
    assert_eq!(blank[3], ID);
    assert_eq!(blank[7], blank[8]);
}

/// A wheel whose arm's pivot is ahead of it swings about the pivot.
#[test]
fn a_wheel_on_an_arm_swings_about_its_pivot() {
    let f = PhysicsV1 {
        suspension: [-0.02, 0.],
        ..row(1)
    };
    let mut p = [[0.; 3]; 18];
    p[5] = [0., 68.75, 30.];
    p[16] = [41., 68.75, 22.];
    let (_, m) = apply(1, &f, &p, false);
    // 20 mm down, and ahead by what the arm's reach shortens in plan.
    point(&m[5], p[5], [0.987_502, 68.75, 10.]);
    point(&m[16], p[16], p[16]);
}

#[test]
fn neutral_preview_brush_direction_then_body_rotation_and_static_dock() {
    let mut p = [[0.; 3]; 18];
    p[9] = [35., 0., 11.];
    p[10] = [94., 108., 8.];
    p[11] = [94., -108., 8.];
    let (rc, m) = apply(4, &row(4), &p, false);
    assert_eq!(rc, 0);
    point(&m[9], [36., 0., 11.], [35., 0., 10.]);
    point(&m[10], [95., 108., 8.], [94., 107., 8.]);
    point(&m[11], [95., -108., 8.], [94., -107., 8.]);
    let half = std::f64::consts::FRAC_PI_2;
    let (_, m) = apply(
        4,
        &PhysicsV1 {
            roll: half,
            pitch: half,
            ..row(4)
        },
        &p,
        true,
    );
    point(&m[0], [1., 2., 3.], [2., -3., -1.]);
    point(&m[10], [95., 108., 8.], [107., -8., -94.]);
    assert_eq!(&m[12..15], &[ID; 3]);
    assert_eq!(m[15], m[0]);
}

#[test]
fn a_robot_of_any_number_is_posed() {
    for model in [0, 5, 77] {
        let mut f = row(model);
        f.bumper = -0.005;
        let (rc, out) = apply(model, &f, &[[0.; 3]; 18], false);
        assert_eq!(rc, 0);
        point(&out[1], [0.; 3], [-5., 0., 0.]);
    }
}
