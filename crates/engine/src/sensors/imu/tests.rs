// SPDX-License-Identifier: Apache-2.0
use super::*;

const MODELS: [&str; sweepersim_robot_catalog::ROBOTS.len()] = {
    let mut all = [""; sweepersim_robot_catalog::ROBOTS.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = sweepersim_robot_catalog::ROBOTS[i].sdf;
        i += 1;
    }
    all
};

fn figures_of(text: &str) -> crate::description::ImuNoise {
    let model = crate::description::Model::parse(text).unwrap();
    model.sensors.iter().find_map(|s| s.imu).unwrap()
}

/// The S50's figures with the noise and the vibration switched.
fn switched(noise: bool, vibration: bool) -> Option<crate::description::ImuNoise> {
    let mut f = figures_of(MODELS[0]);
    f.noise_enabled = noise;
    f.vibration.enabled = vibration;
    Some(f)
}

const ACTIVE: Activity = Activity {
    drive: true,
    turning: false,
    brush: false,
    fan: false,
};

/// One tick of the 100 Hz DRDY, as the span grid has them.
fn tick(n: u64) -> u64 {
    n * 720_000
}

/// The chip reads the body as its pose in the description turns it. The S50's
/// is not turned and reads the very same numbers.
#[test]
fn the_chip_reads_the_body_as_it_is_turned() {
    let read = |text: &str| {
        Mounting::of(&crate::description::Robot::parse(text).unwrap())
            .measures([1.0, 0.25, GRAVITY])
    };
    assert_eq!(read(MODELS[0]), [1.0, 0.25, GRAVITY]);
    // A quarter turn to the left: what is ahead of the body is on the chip's -y.
    let turned = MODELS[0].replace(
        "<pose>0.103 0 0.077 0 0 0</pose>",
        "<pose>0.103 0 0.077 0 0 1.5707963267948966</pose>",
    );
    let [x, y, z] = read(&turned);
    assert!(
        (x - 0.25).abs() < 1e-12 && (y + 1.0).abs() < 1e-12 && z == GRAVITY,
        "{x} {y} {z}"
    );
}

#[test]
fn every_model_ships_with_noise_bias_drift_and_vibration() {
    for text in MODELS {
        let f = figures_of(text);
        assert!(f.noise_enabled && f.vibration.enabled);
        assert_eq!(
            (f.gyro_bias_stddev, f.accel_bias_stddev),
            ([0.0087; 3], [0.1; 3])
        );
        assert_eq!((f.gyro_drift, f.gyro_drift_time), ([0.001; 3], [300.0; 3]));
        assert_eq!((f.accel_drift, f.accel_drift_time), ([0.01; 3], [300.0; 3]));
        // Switched off, the sensor is ideal.
        let mut off = f;
        (off.noise_enabled, off.vibration.enabled) = (false, false);
        let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
        assert_eq!(
            Noise::new(Some(off), 7).apply(tick(5), ACTIVE, sample.0, sample.1),
            sample
        );
    }
}

#[test]
fn a_running_k10_reads_the_measured_spread_of_vertical_acceleration() {
    let k10 = MODELS
        .iter()
        .find(|text| text.contains("imu icm43600"))
        .unwrap();
    let noise = Noise::new(Some(figures_of(k10)), 0x5EED);
    let z: Vec<f64> = (0..7030)
        .map(|n| {
            noise
                .apply(tick(n), ACTIVE, [0.0, 0.0, GRAVITY], [0.0; 3])
                .0[2]
        })
        .collect();
    let (low, high) = z
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), &v| {
            (l.min(v), h.max(v))
        });
    // 9.1 to 11.0 about a mean of 10.0: about 1 m/s² either way.
    assert!((1.6..2.6).contains(&(high - low)), "{low} {high}");
}

#[test]
fn the_bias_drifts_slowly_by_the_described_spread() {
    let mut f = figures_of(MODELS[0]);
    f.gyro_stddev = [0.0; 3];
    f.gyro_bias_stddev = [0.0; 3];
    let noise = Noise::new(Some(f), 3);
    let rate = |seconds: u64| {
        noise
            .apply(tick(seconds * 100), Activity::default(), [0.0; 3], [0.0; 3])
            .1[2]
    };
    // Over one second almost nothing, over many correlation times its spread.
    assert!((rate(1000) - rate(1001)).abs() < 2e-5);
    let values: Vec<f64> = (0..4000).map(|n| rate(n * 300 + 150)).collect();
    let rms = (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt();
    assert!((rms / 0.001 - 1.0).abs() < 0.1, "{rms}");
}

#[test]
fn model_seed_defaults_to_0x5eed_and_accepts_unsigned_overrides() {
    // An omitted seed produces the same stream as an explicit 0x5EED seed.
    assert!(MODELS[0].contains("<sim:noise_seed>24301</sim:noise_seed>"));
    for text in MODELS {
        assert_eq!(figures_of(text).seed, 0x5EED);
    }
    let without = MODELS[0].replace("<sim:noise_seed>24301</sim:noise_seed>", "");
    assert_ne!(without, MODELS[0]);
    assert_eq!(figures_of(&without).seed, crate::description::IMU_SEED);
    for (text, seed) in [("1234", 1234), ("0xBEEF", 0xBEEF), (" 0 ", 0)] {
        let model = MODELS[0].replace(
            "24301</sim:noise_seed>",
            &format!("{text}</sim:noise_seed>"),
        );
        assert_eq!(figures_of(&model).seed, seed, "{text}");
    }
    for bad in ["-1", "1.5", "0x", "seed", ""] {
        let model = MODELS[0].replace("24301</sim:noise_seed>", &format!("{bad}</sim:noise_seed>"));
        assert!(crate::description::Model::parse(&model).is_err(), "{bad:?}");
    }
    // A different seed draws different values.
    let mut other = figures_of(MODELS[0]);
    other.seed = 99;
    let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
    let (a, b) = (
        Noise::new(Some(other), other.seed),
        Noise::new(Some(figures_of(MODELS[0])), 0x5EED),
    );
    assert_ne!(
        a.apply(tick(3), ACTIVE, sample.0, sample.1),
        b.apply(tick(3), ACTIVE, sample.0, sample.1)
    );
}

#[test]
fn the_flags_come_from_the_model_file() {
    let text = MODELS[0]
        .replace("<sim:noise_enabled>true", "<sim:noise_enabled>false")
        .replace("<sim:enabled>true", "<sim:enabled>false");
    assert_ne!(text, MODELS[0]);
    let off = Noise::new(Some(figures_of(&text)), 7);
    assert!(!off.enabled && !off.vibration);
    let on = Noise::new(Some(figures_of(MODELS[0])), 7);
    assert!(on.enabled && on.vibration);
    let bad = MODELS[0].replace("<sim:enabled>true", "<sim:enabled>maybe");
    assert!(crate::description::Model::parse(&bad).is_err());
    let negative = MODELS[0].replace("<sim:rest_rms>", "<sim:rest_rms>-");
    assert!(crate::description::Model::parse(&negative).is_err());
}

#[test]
fn noise_is_a_function_of_seed_tick_and_axis_only() {
    let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
    let ask = |noise: &Noise, n: u64| noise.apply(tick(n), ACTIVE, sample.0, sample.1);
    let (a, b) = (
        Noise::new(switched(true, true), 7),
        Noise::new(switched(true, true), 7),
    );
    // Any order, any number of times, any instance: the same bits.
    let forward: Vec<_> = (0..50).map(|n| ask(&a, n)).collect();
    let backward: Vec<_> = (0..50).rev().map(|n| ask(&b, n)).collect();
    assert!(forward.iter().eq(backward.iter().rev()));
    assert_eq!(ask(&a, 17), ask(&a, 17));
    assert_ne!(ask(&a, 17), ask(&a, 18));
    assert_ne!(ask(&a, 17), ask(&Noise::new(switched(true, true), 8), 17));
    // Each part on its own differs from the sample.
    for (noise, vibration) in [(true, false), (false, true)] {
        assert_ne!(
            Noise::new(switched(noise, vibration), 7).apply(tick(3), ACTIVE, sample.0, sample.1),
            sample
        );
    }
}

/// Per-axis deviations of `count` samples from the input, for vibration
/// alone: the accelerometer's three, then the gyroscope's.
fn vibration_draws(figures: &str, activity: Activity, count: u64) -> [Vec<f64>; 6] {
    let mut f = figures_of(figures);
    f.noise_enabled = false;
    let noise = Noise::new(Some(f), 0x5EED);
    let mut axes: [Vec<f64>; 6] = Default::default();
    for n in 0..count {
        let (a, g) = noise.apply(tick(n), activity, [0.0, 0.0, GRAVITY], [0.0; 3]);
        for i in 0..3 {
            axes[i].push(a[i] - if i == 2 { GRAVITY } else { 0.0 });
            axes[3 + i].push(g[i]);
        }
    }
    axes
}

fn rms_of(axis: &[f64]) -> f64 {
    (axis.iter().map(|v| v * v).sum::<f64>() / axis.len() as f64).sqrt()
}

/// The S50's description with its vibration block's figures replaced.
fn shaking(block: &str) -> String {
    let from = MODELS[0].find("<sim:vibration>").unwrap();
    let to = MODELS[0].find("</sim:vibration>").unwrap();
    format!(
        "{}<sim:vibration><sim:enabled>true</sim:enabled>{block}{}",
        &MODELS[0][..from],
        &MODELS[0][to..]
    )
}

const FAN: Activity = Activity {
    drive: false,
    turning: false,
    brush: false,
    fan: true,
};
const TURNING: Activity = Activity {
    turning: true,
    ..ACTIVE
};

/// One figure for an axis each, and a set for each thing the robot does. Zero
/// mean, and no axis follows another.
#[test]
fn vibration_has_the_figures_of_each_axis_and_state() {
    let text = shaking(
        "<sim:active_rms>0.5 0.3 1.1</sim:active_rms><sim:rest_rms>0.02 0.01 0.03</sim:rest_rms>\
         <sim:turning_rms>0.4 0.45 0.6</sim:turning_rms><sim:fan_rms>0.05</sim:fan_rms>\
         <sim:gyro_rms>0.05 0.12 0.04</sim:gyro_rms><sim:gyro_turning_rms>0.03 0.06 0.02</sim:gyro_turning_rms>",
    );
    let brush = Activity { brush: true, ..FAN };
    let none = [0.0; 3];
    for (activity, accel, gyro) in [
        (ACTIVE, [0.5, 0.3, 1.1], [0.05, 0.12, 0.04]),
        (TURNING, [0.4, 0.45, 0.6], [0.03, 0.06, 0.02]),
        (brush, [0.5, 0.3, 1.1], none),
        (FAN, [0.05; 3], none),
        (Activity::default(), [0.02, 0.01, 0.03], none),
    ] {
        let axes = vibration_draws(&text, activity, 10_000);
        let want: Vec<f64> = accel.into_iter().chain(gyro).collect();
        for (i, (axis, &want)) in axes.iter().zip(&want).enumerate() {
            let got = rms_of(axis);
            assert!(
                (got - want).abs() <= 0.05 * want,
                "{activity:?} axis {i}: {got}"
            );
            let mean = axis.iter().sum::<f64>() / axis.len() as f64;
            assert!(
                mean.abs() <= 0.03 * want,
                "{activity:?} axis {i}: mean {mean}"
            );
        }
        for (i, j) in [(0, 1), (0, 2), (1, 2), (0, 3), (2, 5)] {
            let dot: f64 = axes[i].iter().zip(&axes[j]).map(|(a, b)| a * b).sum();
            let ci = dot / (axes[i].len() as f64 * (want[i] * want[j]).max(1e-12));
            assert!(ci.abs() < 0.05, "axes {i} and {j} correlate by {ci}");
        }
    }
}

/// A description with one figure for all axes and none for the states reads
/// as it did: the K10+'s.
#[test]
fn one_vibration_figure_counts_for_every_axis_and_state_of_running() {
    let v = figures_of(&shaking(
        "<sim:active_rms>0.5</sim:active_rms><sim:rest_rms>0.02</sim:rest_rms>",
    ))
    .vibration;
    assert_eq!(
        (v.active_rms, v.turning_rms, v.fan_rms, v.rest_rms),
        ([0.5; 3], [0.5; 3], [0.5; 3], [0.02; 3])
    );
    assert_eq!((v.gyro_rms, v.gyro_turning_rms), ([0.0; 3], [0.0; 3]));
    for bad in ["0.5 0.5", "1 2 3 4", "0.1 -1 0.1", ""] {
        let text = shaking(&format!(
            "<sim:active_rms>{bad}</sim:active_rms><sim:rest_rms>0</sim:rest_rms>"
        ));
        assert!(crate::description::Model::parse(&text).is_err(), "{bad:?}");
    }
}

#[test]
fn activity_is_any_actuator() {
    assert!(!Activity::of_drive([0.0; 2], [0.0; 2]).any());
    assert!(Activity::of_drive([0.0, 0.2], [0.0; 2]).any());
    assert!(Activity::of_drive([0.0; 2], [-0.0011, 0.0]).any());
    assert!(!Activity::of_drive([0.0; 2], [0.0009, -0.0009]).any());
    assert!(Activity {
        brush: true,
        ..Activity::default()
    }
    .any());
    assert!(Activity {
        fan: true,
        ..Activity::default()
    }
    .any());
}

#[test]
fn level_rest_matches_the_stationary_bosch_sample() {
    assert_eq!(
        bosch_raw([0.0, 0.0, GRAVITY], [0.0; 3]),
        ([0; 3], [0, 0, 16_384])
    );
}

#[test]
fn oem_type7_axis_sweeps_invert_to_the_original_signed_counts() {
    for axis in 0..3 {
        for sign in [-1, 1] {
            let mut a = [0.0, 0.0, GRAVITY];
            let mut g = [0.0; 3];
            a[axis] += f64::from(sign) * 1.2258312702;
            g[axis] = f64::from(sign) * 1.0914927721;
            let mut expected_a = [0, 0, 16_384];
            let mut expected_g = [0; 3];
            expected_a[axis] += sign * 2048;
            expected_g[axis] = sign * 1024;
            assert_eq!(bosch_raw(a, g), (expected_g, expected_a));
        }
    }
}

#[test]
fn rounds_to_nearest_and_clips_both_register_ranges() {
    assert_eq!(
        bosch_raw([20.0, -20.0, 0.0004], [-40.0, 40.0, -0.0007]),
        ([i16::MIN, i16::MAX, -1], [i16::MAX, i16::MIN, 1])
    );
}

#[test]
fn a_robot_s_own_bias_and_scale_are_added_to_what_is_drawn() {
    let mut own = figures_of(MODELS[0]);
    own.gyro_bias_stddev = [0.0; 3];
    own.accel_bias_stddev = [0.0; 3];
    let mut plain = own;
    (plain.gyro_bias_mean, plain.gyro_scale_error) = ([0.0; 3], [0.0; 3]);
    own.gyro_bias_mean = [0.0, 0.0, 0.02];
    own.gyro_scale_error = [0.0, 0.0, 0.01];
    own.accel_bias_mean = [0.0, -0.07, 0.0];
    let sample =
        |f| Noise::new(Some(f), 7).apply(tick(1), ACTIVE, [0.0, 0.0, GRAVITY], [0.0, 0.0, 1.0]);
    let ((a, g), (a0, g0)) = (sample(own), sample(plain));
    assert!((g[2] - g0[2] - 0.03).abs() < 1e-12, "{}", g[2] - g0[2]);
    assert!((a[1] - a0[1] + 0.07).abs() < 1e-12);
    assert_eq!([g[0], g[1], a[0], a[2]], [g0[0], g0[1], a0[0], a0[2]]);
}
