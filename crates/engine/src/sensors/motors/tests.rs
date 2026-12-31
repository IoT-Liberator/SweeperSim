// SPDX-License-Identifier: Apache-2.0
use super::*;

/// The fan and both brushes at 60 %.
fn cleaning() -> Drive {
    Drive {
        cleaning: [0.6; 3],
        fan_powered: true,
        ..Default::default()
    }
}

#[test]
fn a_fan_turns_without_a_chip() {
    let mut f = Feedback::new(crate::description::s50().clone(), 0);
    let drive = Drive {
        fan_powered: true,
        cleaning: [0.6, 0.0, 0.0],
        ..Default::default()
    };
    for _ in 0..400 {
        f.sample(&drive, &Load::default());
    }
    assert!(f.fan_hz > 0 && f.sense[2] > 0.0);
    let half_turn = crate::tick::PER_SECOND.div_ceil(2 * u64::from(f.fan_hz));
    assert_eq!(f.tach(half_turn), Some(true));
}

#[test]
fn fan_spins_up_then_coasts_with_powered_tach_and_zero_off_current() {
    let mut f = Feedback::default();
    f.sample(&cleaning(), &Load::default());
    let startup = f.fan_hz;
    for _ in 0..400 {
        f.sample(&cleaning(), &Load::default());
    }
    let steady = f.fan_hz;
    assert!(
        startup > 0 && startup < steady,
        "startup={startup} steady={steady}"
    );
    f.sample(
        &Drive {
            cleaning: [0., 0.6, 0.6],
            ..cleaning()
        },
        &Load::default(),
    );
    assert!(f.fan_hz > 0 && f.fan_hz < steady);
    assert_eq!(f.sense[2], 0.0);
}

#[test]
fn brush_reversal_draws_more_than_steady_running() {
    let mut f = Feedback::default();
    for _ in 0..400 {
        f.sample(&cleaning(), &Load::default());
    }
    let steady = f.sense;
    let reversed = Drive {
        cleaning: [0.6, -0.6, -0.6],
        ..cleaning()
    };
    f.sample(&reversed, &Load::default());
    assert!(
        f.sense[3] > steady[3] && f.sense[4] > steady[4],
        "reversed={:?} steady={steady:?}",
        f.sense
    );
    assert!(f.rotor_speed[1] > 0. && f.rotor_speed[2] > 0.);
    for _ in 0..400 {
        f.sample(&reversed, &Load::default());
    }
    assert!(f.rotor_speed[1] < 0. && f.rotor_speed[2] < 0.);
    for i in 3..5 {
        assert!((f.sense[i] - steady[i]).abs() < 1.0 / 4096.0);
    }
    assert_eq!(f.auxiliary, [0.6; 3]);
}

#[test]
fn shaft_energy_obeys_voltage_under_load_and_when_disabled() {
    let mut f = Feedback::default();
    let c = crate::description::s50()
        .motor_feedback
        .as_ref()
        .unwrap()
        .cleaning
        .unwrap();
    let energy = |speed: [f64; 3]| {
        (0..3)
            .map(|i| 0.5 * c.inertia[i] * speed[i].powi(2))
            .sum::<f64>()
    };
    let mut trial = |drive: &Drive, v, contact| {
        for _ in 0..500 {
            let before = energy(f.rotor_speed);
            f.sample(
                drive,
                &Load {
                    pack_v: Some(v),
                    brush_contact: contact,
                    ..Default::default()
                },
            );
            let work = f.load_ma / 1000. * v * crate::physics::dynamics::DT;
            assert!(energy(f.rotor_speed) - before <= work + 1e-12);
        }
        (f.rotor_speed, f.sense, f.load_ma)
    };
    let nominal = trial(&cleaning(), c.reference_v, [1.; 2]);
    let lifted = trial(&cleaning(), c.reference_v, [0.; 2]);
    for i in 1..3 {
        assert!(lifted.0[i] > nominal.0[i]);
        assert!(lifted.1[i + 2] < nominal.1[i + 2]);
    }
    let low = trial(&cleaning(), c.reference_v * 0.75, [1.; 2]);
    assert!((0..3).all(|i| low.0[i] < nominal.0[i]));
    let no_supply = trial(&cleaning(), 0., [1.; 2]);
    assert_eq!((no_supply.1, no_supply.2), ([0.0; 5], 0.));
    let disabled = trial(&Drive::default(), c.reference_v, [1.; 2]);
    assert_eq!((disabled.1, disabled.2), ([0.0; 5], 0.));
    assert_eq!(f.auxiliary, [0.; 3]);
    assert_eq!(f.fan_hz, 0);
}

#[test]
fn shaft_stall_recovery_and_fan_airflow_use_separate_loads() {
    let model = crate::description::s50().motor_feedback.as_ref().unwrap();
    let mut c = model.cleaning.unwrap();
    for i in 0..3 {
        let rated = model.counts[i].map(|n| n * model.current_ma.unwrap()[i + 2] / 4096. / 1000.);
        let mut speed = 0.;
        let mut run = |spec: &crate::description::CleaningDrives, duty| {
            let mut amps = 0.;
            for _ in 0..1200 {
                amps = rotor_step(&mut speed, spec, i, rated, duty, spec.reference_v, 1.).0;
            }
            (speed, amps)
        };
        let nominal = run(&c, 1.);
        assert!((nominal.0 / c.speed[i] - 1.).abs() < 1e-5);
        assert!((nominal.1 / rated[1] - 1.).abs() < 1e-5);
        if i == 0 {
            c.restriction = 0.75;
            let restricted = run(&c, 1.);
            assert!(restricted.0 > nominal.0 && restricted.1 < nominal.1);
        } else {
            c.drag[i - 1] = 1.;
            let jammed = run(&c, 1.);
            assert_eq!(jammed.0, 0.);
            assert!((jammed.1 - c.stall_a[i]).abs() < 1e-10);
            c.drag[i - 1] = 0.;
            let recovered = run(&c, -1.);
            assert!((nominal.0 + recovered.0).abs() < 1e-6);
        }
    }
}

#[test]
fn a_current_sense_comes_out_as_a_fraction_of_full_scale() {
    let mut f = Feedback::default();
    for _ in 0..400 {
        f.sample(&cleaning(), &Load::default());
    }
    assert!(
        f.sense[2..].iter().all(|&share| share > 0.0 && share < 1.0),
        "{:?}",
        f.sense
    );
}
