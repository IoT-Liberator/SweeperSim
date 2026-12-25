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

const ACTIVE: Activity = Activity { drive: true, brush: false, fan: false };

/// One tick of the 100 Hz DRDY, as the span grid has them.
fn tick(n: u64) -> u64 {
    n * 720_000
}

#[test]
fn every_model_ships_with_vibration_off_and_noise_where_its_programs_need_it() {
    for text in MODELS {
        let f = figures_of(text);
        // The programs of the robot with this part wait for ever on readings
        // of exactly zero.
        assert_eq!(f.noise_enabled, text.contains("imu icm43600"));
        assert!(!f.vibration.enabled);
        // Assumed amplitudes from the experiment of 2026-12-20: 100 mg
        // while an actuator runs, 2 mg at rest.
        assert_eq!(f.vibration.active_rms, 0.980665);
        assert_eq!(f.vibration.rest_rms, 0.0196133);
        let shipped = Noise::new(Some(f), 7);
        assert!(!shipped.vibration);
        if !f.noise_enabled {
            let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
            assert_eq!(shipped.apply(tick(5), ACTIVE, sample.0, sample.1), sample);
        }
    }
}

#[test]
fn the_seed_is_a_model_element_that_defaults_to_the_old_constant() {
    // The S50 file states it, the others rely on the default: the same
    // 0x5EED the code had as a constant, so no output changes.
    assert!(MODELS[0].contains("<sim:noise_seed>24301</sim:noise_seed>"));
    for text in MODELS {
        assert_eq!(figures_of(text).seed, 0x5EED);
    }
    let without = MODELS[0].replace("<sim:noise_seed>24301</sim:noise_seed>", "");
    assert_ne!(without, MODELS[0]);
    assert_eq!(figures_of(&without).seed, crate::description::IMU_SEED);
    for (text, seed) in [("1234", 1234), ("0xBEEF", 0xBEEF), (" 0 ", 0)] {
        let model = MODELS[0].replace("24301</sim:noise_seed>", &format!("{text}</sim:noise_seed>"));
        assert_eq!(figures_of(&model).seed, seed, "{text}");
    }
    for bad in ["-1", "1.5", "0x", "seed", ""] {
        let model = MODELS[0].replace("24301</sim:noise_seed>", &format!("{bad}</sim:noise_seed>"));
        assert!(crate::description::Model::parse(&model).is_err(), "{bad:?}");
    }
    // A different seed draws different values.
    let mut other = figures_of(MODELS[0]);
    other.noise_enabled = true;
    other.seed = 99;
    let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
    let (a, b) = (Noise::new(Some(other), other.seed), Noise::new(Some(figures_of(&MODELS[0].replace("<sim:noise_enabled>false", "<sim:noise_enabled>true"))), 0x5EED));
    assert_ne!(a.apply(tick(3), ACTIVE, sample.0, sample.1), b.apply(tick(3), ACTIVE, sample.0, sample.1));
}

#[test]
fn the_flags_come_from_the_model_file() {
    let text = MODELS[0]
        .replace("<sim:noise_enabled>false", "<sim:noise_enabled>true")
        .replace("<sim:enabled>false", "<sim:enabled>true");
    assert_ne!(text, MODELS[0]);
    let f = figures_of(&text);
    assert!(f.noise_enabled && f.vibration.enabled);
    let on = Noise::new(Some(f), 7);
    assert!(on.enabled && on.vibration);
    let bad = MODELS[0].replace("<sim:enabled>false", "<sim:enabled>maybe");
    assert!(crate::description::Model::parse(&bad).is_err());
    let negative = MODELS[0].replace("<sim:rest_rms>0.0196133", "<sim:rest_rms>-1");
    assert!(crate::description::Model::parse(&negative).is_err());
}

#[test]
fn noise_is_a_function_of_seed_tick_and_axis_only() {
    let sample = ([0.1, -0.2, GRAVITY], [0.01, 0.0, -0.3]);
    let ask = |noise: &Noise, n: u64| noise.apply(tick(n), ACTIVE, sample.0, sample.1);
    let (a, b) = (Noise::new(switched(true, true), 7), Noise::new(switched(true, true), 7));
    // Any order, any number of times, any instance: the same bits.
    let forward: Vec<_> = (0..50).map(|n| ask(&a, n)).collect();
    let backward: Vec<_> = (0..50).rev().map(|n| ask(&b, n)).collect();
    assert!(forward.iter().eq(backward.iter().rev()));
    assert_eq!(ask(&a, 17), ask(&a, 17));
    assert_ne!(ask(&a, 17), ask(&a, 18));
    assert_ne!(ask(&a, 17), ask(&Noise::new(switched(true, true), 8), 17));
    // Each part on its own differs from the sample.
    for (noise, vibration) in [(true, false), (false, true)] {
        assert_ne!(Noise::new(switched(noise, vibration), 7).apply(tick(3), ACTIVE, sample.0, sample.1), sample);
    }
}

/// Per-axis deviations of `count` samples from the input, at rest or
/// active, for vibration alone.
fn vibration_draws(activity: Activity, count: u64) -> [Vec<f64>; 3] {
    let noise = Noise::new(switched(false, true), 0x5EED);
    let mut axes: [Vec<f64>; 3] = Default::default();
    for n in 0..count {
        let (a, g) = noise.apply(tick(n), activity, [0.0, 0.0, GRAVITY], [0.0; 3]);
        assert_eq!(g, [0.0; 3], "vibration is on the accelerometer only");
        for i in 0..3 {
            axes[i].push(a[i] - if i == 2 { GRAVITY } else { 0.0 });
        }
    }
    axes
}

#[test]
fn vibration_has_the_configured_rms_zero_mean_and_independent_axes() {
    let f = figures_of(MODELS[0]);
    for (activity, rms) in [(ACTIVE, f.vibration.active_rms), (Activity::default(), f.vibration.rest_rms)] {
        let axes = vibration_draws(activity, 10_000);
        let n = axes[0].len() as f64;
        for (i, axis) in axes.iter().enumerate() {
            let mean = axis.iter().sum::<f64>() / n;
            let measured = (axis.iter().map(|v| v * v).sum::<f64>() / n).sqrt();
            println!("axis {i}, configured {rms:.6}: rms {measured:.6}, mean {mean:.2e}");
            assert!((measured / rms - 1.0).abs() < 0.05, "rms {measured} vs {rms}");
            assert!(mean.abs() < 3.0 * rms / n.sqrt(), "mean {mean}");
        }
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            let dot: f64 = axes[i].iter().zip(&axes[j]).map(|(a, b)| a * b).sum();
            let ci = dot / (n * rms * rms);
            assert!(ci.abs() < 0.05, "axes {i} and {j} correlate by {ci}");
        }
    }
}

#[test]
fn activity_is_any_actuator() {
    assert!(!Activity::of_drive([0.0; 2], [0.0; 2]).any());
    assert!(Activity::of_drive([0.0, 0.2], [0.0; 2]).any());
    assert!(Activity::of_drive([0.0; 2], [-0.0011, 0.0]).any());
    assert!(!Activity::of_drive([0.0; 2], [0.0009, -0.0009]).any());
    assert!(Activity { brush: true, ..Activity::default() }.any());
    assert!(Activity { fan: true, ..Activity::default() }.any());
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
