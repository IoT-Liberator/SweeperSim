// SPDX-License-Identifier: Apache-2.0
//! The inertial sensor's words.

use super::*;

/// IMU samples every fourth span, as DRDY does.
fn imu_run(duty: [f64; 2], spans: u64) -> (Worker, Vec<ImuSample>) {
    let mut w = Worker::new();
    w.noise = imu_noise(false, false);
    w.late = None;
    let mut samples = Vec::new();
    for k in 0..spans {
        w.step(k * SPAN, duty);
        if k % 4 == 1 {
            let Reply::Imu(sample) = w.handle(Request::Imu) else {
                panic!()
            };
            samples.push(sample);
        }
    }
    (w, samples)
}

#[test]
fn imu_at_rest_reads_gravity_alone() {
    let (w, samples) = imu_run([0.0; 2], 200);
    let body = w.path().at(w.clock);
    let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
    let level = imu::bosch_raw(up, [0.0; 3]);
    println!(
        "at rest: pitch {:.4}° roll {:.4}°, raw {:?}, level would read {:?}",
        body.pitch / DEG,
        body.roll / DEG,
        samples.last().unwrap().raw,
        imu::bosch_raw([0.0, 0.0, imu::GRAVITY], [0.0; 3])
    );
    for &ImuSample { raw, accel, .. } in &samples[2..] {
        assert_eq!(raw.0, [0; 3]);
        for i in 0..3 {
            assert!((raw.1[i] - level.1[i]).abs() <= 1, "{raw:?} vs {level:?}");
        }
        let norm = accel.iter().map(|a| a * a).sum::<f64>().sqrt();
        assert!(
            (norm - imu::GRAVITY).abs() < imu::GRAVITY / 16_384.0,
            "{norm}"
        );
    }
    // The robot settles nearly level on its suspension and castor.
    assert!(body.pitch.abs() < 0.1 * DEG && body.roll.abs() < 0.01 * DEG);
}

#[test]
fn imu_in_a_pivot_sees_the_centripetal_acceleration() {
    let (w, samples) = imu_run([-0.4, 0.4], 1200);
    let body = w.path().at(w.clock);
    let up = unapply(&body.rotation(), [0.0, 0.0, imu::GRAVITY]);
    let ImuSample { accel, gyro, .. } = *samples.last().unwrap();
    let rate = gyro[2];
    let expected = -rate * rate * 0.103;
    let kinematic = [accel[0] - up[0], accel[1] - up[1]];
    println!(
        "pivot at {rate:.4} rad/s: x {:.4} m/s² (−w²·0.103 = {expected:.4}), y {:.4} m/s², gyro {gyro:?}",
        kinematic[0], kinematic[1]
    );
    assert!(rate > 0.9);
    assert!(
        (kinematic[0] - expected).abs() < 0.05 * expected.abs(),
        "{kinematic:?}"
    );
    assert!(kinematic[1].abs() < 0.05 * expected.abs(), "{kinematic:?}");
    assert!(gyro[0].abs() < 0.01 && gyro[1].abs() < 0.01);
}

#[test]
fn standing_still_the_imu_words_hold_on_the_default_and_a_mesh_floor() {
    // The narrow treads rock a standing robot a little (`dynamics`:
    // 5e-5 rad/s on the default floor). Over 2 s at rest, after 1 s of
    // settling, the gyroscope's words do not move and the
    // accelerometer's by at most 2 counts, on the default floor or on a
    // mesh floor, which keeps the shoulders' contact pairs.
    for mesh in [false, true] {
        let mut r = Rig::new();
        r.w.noise = imu_noise(false, false);
        if mesh {
            let (w, h, cell) = (200, 120, 0.05);
            let start = [2.0, 3.0, 0.0];
            let scan =
                lidar::Lidar::new(w, h, cell, &".".repeat(w * h), start, 0, [0.0; 3]).unwrap();
            let floor = MeshScene::new(
                patch(&crate::scene::mesh::tests::square(10.0, 0.0)),
                None,
                None,
            );
            let ground = Ground {
                mesh: Some(Arc::new(floor)),
                relief: None,
                regions: Vec::new(),
                glass: Vec::new(),
                finishes: Vec::new(),
            };
            r.w.handle(Request::LoadLidar(Box::new(
                scan.attach_ground(Some(Arc::new(ground))).unwrap(),
            )));
        }
        r.run_duty(1.0, [0.0; 2]);
        let from = r.samples.len();
        let mut peak = [0.0_f64; 3];
        for _ in 0..800 {
            r.run_duty(0.0025, [0.0; 2]);
            for (p, w) in peak.iter_mut().zip(r.w.dynamics.state().angular_velocity) {
                *p = p.max(w.abs());
            }
        }
        let samples = &r.samples[from..];
        let spread = |word: fn(&ImuSample) -> [i16; 3]| -> [i32; 3] {
            std::array::from_fn(|i| {
                let values = samples.iter().map(|s| i32::from(word(s)[i]));
                values.clone().max().unwrap() - values.min().unwrap()
            })
        };
        let (gyro, accel) = (spread(|s| s.raw.0), spread(|s| s.raw.1));
        println!(
            "{}: chassis up to {:.1e} {:.1e} {:.1e} rad/s over {} samples; gyroscope words move by {gyro:?}, \
             accelerometer words by {accel:?} counts; last {:?}",
            if mesh { "mesh floor" } else { "default floor" },
            peak[0],
            peak[1],
            peak[2],
            samples.len(),
            samples.last().unwrap().raw
        );
        assert!(peak.iter().all(|w| *w < 1e-4), "{peak:?}");
        assert_eq!(gyro, [0; 3]);
        assert!(accel.iter().all(|a| *a <= 2), "{accel:?}");
    }
}

/// Share of comparisons with the sample four before (40 ms) in which
/// every accelerometer axis differs by at most the firmware's 25 mg.
fn share_within_25_mg(samples: &[ImuSample]) -> f64 {
    let mg = |a: i16, b: i16| f64::from((i32::from(a) - i32::from(b)).abs()) * 1000.0 / 16384.0;
    let pairs = samples.len() - 4;
    let quiet = (4..samples.len())
        .filter(|n| (0..3).all(|i| mg(samples[*n].raw.1[i], samples[n - 4].raw.1[i]) <= 25.0))
        .count();
    quiet as f64 / pairs as f64
}

#[test]
#[cfg_attr(
    debug_assertions,
    ignore = "fixture recorded with the release profile: unoptimised builds differ in the last printed digit (sin_cos is lowered differently); run with --release"
)]
fn an_ideal_imu_gives_the_recorded_sequence() {
    // The fixtures were recorded with the sensor this far ahead of the axle.
    // The S50's has moved since; fingerprints of three platforms hold.
    let recorded = || {
        let mut rig = Rig::new();
        rig.w.fit.imu[0] = 0.11 - rig.w.fit.axle[0];
        rig
    };
    let mut rig = recorded();
    drive(&mut rig);
    assert_eq!(rig.samples.len(), 650);
    let raw: Vec<_> = rig
        .samples
        .iter()
        .skip(60)
        .step_by(37)
        .take(6)
        .map(|s| s.raw)
        .collect();
    assert_eq!(
        raw,
        [
            ([0, -68, 0], [1746, 0, 16401]),
            ([0, -5, 0], [234, 0, 16383]),
            ([0, 0, 0], [21, 0, 16383]),
            ([0, 0, 0], [-6, 0, 16384]),
            ([0, 0, 0], [-9, 0, 16384]),
            ([0, 0, 0], [-9, 0, 16384]),
        ]
    );
    // The fingerprint includes raw f64 bits. MSVC's release math differs
    // in low bits. This value is measured on x64 Windows. The raw sensor words above are common to both.
    let expected = if cfg!(all(
        target_arch = "x86_64",
        target_os = "windows",
        target_env = "msvc"
    )) {
        0xbd12_d507_cebd_be65
    } else if cfg!(all(
        target_arch = "x86_64",
        target_os = "linux",
        target_env = "gnu"
    )) {
        // Measured on x86_64 Linux; the same raw IMU words.
        0x293d_063a_d3a4_aaac
    } else {
        0x16e0_7208_7e2f_7f39
    };
    assert_eq!(fingerprint(&rig.samples), expected);
    // Switching the parts on and off again does not leave a trace.
    let mut rig = recorded();
    rig.w.noise = imu_noise(false, false);
    drive(&mut rig);
    assert_eq!(fingerprint(&rig.samples), expected);
}

#[test]
fn imu_vibration_repeats_whatever_else_is_asked() {
    let run = |busy: bool| {
        let mut rig = Rig::new();
        rig.busy = busy;
        rig.w.noise = imu_noise(true, true);
        drive(&mut rig);
        rig.samples
    };
    let (a, b, busy) = (run(false), run(false), run(true));
    assert_eq!(a, b, "two runs");
    assert_eq!(a, busy, "questions in between");
    assert_ne!(fingerprint(&a), 0x16e0_7208_7e2f_7f39);
}

#[test]
fn imu_vibration_breaks_the_firmwares_rest_test_only_while_the_drive_runs() {
    // Active, 100 mg: almost no 40 ms comparison within 25 mg on all axes.
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_pi(3.0, 0.3, 0.0);
    let from = rig.samples.len();
    rig.run_pi(20.0, 0.3, 0.0);
    let active = share_within_25_mg(&rig.samples[from..]);
    // At rest, 2 mg: nearly all.
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_duty(1.0, [0.0; 2]);
    let from = rig.samples.len();
    rig.run_duty(20.0, [0.0; 2]);
    let rest = share_within_25_mg(&rig.samples[from..]);
    println!(
        "comparisons within 25 mg: driving {:.3} %, at rest {:.3} %",
        active * 100.0,
        rest * 100.0
    );
    // The firmware wants fifty such comparisons in a row.
    assert!(active < 0.02, "{active}");
    assert!(rest > 0.95, "{rest}");
    // Without the vibration the same drive passes the test every time.
    let mut rig = Rig::new();
    rig.run_pi(3.0, 0.3, 0.0);
    let from = rig.samples.len();
    rig.run_pi(20.0, 0.3, 0.0);
    assert_eq!(share_within_25_mg(&rig.samples[from..]), 1.0);
}

#[test]
fn the_brushes_and_the_fan_shake_a_standing_robot() {
    for fan in [false, true] {
        let mut rig = Rig::new();
        rig.w.noise = imu_noise(false, true);
        rig.run_duty(1.0, [0.0; 2]);
        if fan {
            rig.w.fan = true;
        } else {
            rig.w.brushes = [false, true];
        }
        // The brushes are told with each step; set them on the sample only.
        // The fan alone shakes about a twentieth as much as a brush.
        let size = if fan { 0.03 } else { 0.3 };
        // One span, so one draw for every axis.
        let (a, _) = rig.w.imu();
        let off = (a[0].powi(2) + a[1].powi(2) + (a[2] - imu::GRAVITY).powi(2)).sqrt();
        assert!(off > size, "fan {fan}: {off}");
    }
}

#[test]
fn a_wheel_still_turning_after_the_duty_is_cut_counts_as_active() {
    let mut rig = Rig::new();
    rig.w.noise = imu_noise(false, true);
    rig.run_pi(3.0, 0.3, 0.0);
    // Duty zero from here: the wheels coast down.
    let step = rig.samples.len();
    rig.run_duty(0.05, [0.0; 2]);
    let span = rig.w.span.as_ref().unwrap();
    assert!(
        span.duty == [0.0; 2] && span.wheels.iter().any(|v| v.abs() > imu::DRIVE_TURNING),
        "{:?}",
        span.wheels
    );
    assert!(imu::Activity::of_drive(span.duty, span.wheels).any());
    assert!(step < rig.samples.len());
    rig.run_duty(5.0, [0.0; 2]);
    let span = rig.w.span.as_ref().unwrap();
    assert!(
        !imu::Activity::of_drive(span.duty, span.wheels).any(),
        "{:?}",
        span.wheels
    );
}

/// The S50 with an IMU that is `total` seconds late, driven and turned, its
/// chip saying `own` from the start.
fn late_run(total: [f64; 2], own: [f64; 2]) -> Vec<ImuSample> {
    let mut model = description::s50().model.clone();
    for sensor in &mut model.sensors {
        sensor.latency = total;
    }
    let mut w = Worker::with_model(&model);
    w.noise = imu_noise(false, false);
    w.handle(Request::ImuLatency(own));
    let mut samples = Vec::new();
    for k in 0..800 {
        let duty = match k {
            0..=99 => [0.0; 2],
            100..=499 => [0.7, 0.7],
            _ => [0.6, -0.3],
        };
        w.step(k * SPAN, duty);
        if k % 4 == 1 {
            let Reply::Imu(sample) = w.handle(Request::Imu) else {
                panic!()
            };
            samples.push(sample);
        }
    }
    samples
}

#[test]
fn a_late_imu_reads_the_same_motion_later() {
    let now = late_run([0.0; 2], [0.0; 2]);
    // Five samples of 10 ms, and two.
    let late = late_run([0.05, 0.02], [0.0; 2]);
    for k in 6..now.len() {
        assert_eq!(late[k].gyro, now[k - 5].gyro, "gyro {k}");
        assert_eq!(late[k].accel, now[k - 2].accel, "accel {k}");
    }
    assert_ne!(late, now);
    // What the chip makes late itself comes off; all of it leaves none.
    assert_eq!(late_run([0.05, 0.02], [0.03, 0.02])[20].gyro, now[18].gyro);
    assert_eq!(late_run([0.05, 0.02], [0.06, 0.03]), now);
}
