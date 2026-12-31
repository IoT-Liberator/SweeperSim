// SPDX-License-Identifier: Apache-2.0
//! The drive: motors, braking, slip and the castor.

use super::*;

#[test]
fn straight() {
    let mut d = settled(0.70);
    let start = *d.state();
    run(&mut d, 3.0, [0.5; 2]);
    let s = *d.state();
    let expected = rim_speed(0.5);
    let travel = s.axle[0] - start.axle[0];
    let drift = (s.axle[1] - start.axle[1]) / travel;
    println!(
        "speed {:.4} m/s (planar {expected:.4}), drift {:.3} mm/m, yaw {:.4}°, wheels {:.3?} rad/s",
        forward(&s),
        drift * 1e3,
        (s.attitude[2] - start.attitude[2]) / DEG,
        [s.wheels[0].speed, s.wheels[1].speed],
    );
    assert!(
        (forward(&s) - expected).abs() < 0.05 * expected,
        "{}",
        forward(&s)
    );
    assert!(drift.abs() < 0.002, "{drift}");
    assert!(
        (s.attitude[2] - start.attitude[2]).abs() < 0.2 * DEG,
        "{}",
        s.attitude[2]
    );
    assert!(s.wheels.iter().all(|w| !w.slipping));
    // Rolling without slip, each wheel turned through the axle's travel
    // over its radius, give or take the tread's 0.2 mm of sinking.
    for i in 0..2 {
        let turned = s.wheels[i].angle - start.wheels[i].angle;
        assert!(
            (turned * WHEEL / travel - 1.0).abs() < 0.01,
            "wheel {i}: {turned} rad for {travel} m"
        );
    }
}

#[test]
fn dead_band() {
    // 0.10 × 0.65 N·m stays below the 0.10 N·m of gear friction.
    let mut d = settled(0.70);
    let start = *d.state();
    run(&mut d, 1.0, [0.10; 2]);
    let s = *d.state();
    let moved = (s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]);
    println!(
        "moved {moved:.2e} m, wheel speeds {:.2e} {:.2e}",
        s.wheels[0].speed, s.wheels[1].speed
    );
    assert!(moved < 1e-5, "{moved}");
    assert!(s.wheels.iter().all(|w| w.speed.abs() < 1e-3));
    // Nor did the wheels turn on the spot: no encoder pulse.
    for i in 0..2 {
        let turned = (s.wheels[i].angle - start.wheels[i].angle).abs();
        assert!(turned < 1e-4, "wheel {i}: {turned} rad");
    }
}

#[test]
fn pivot() {
    let mut d = settled(0.70);
    let start = *d.state();
    let mut wander: f64 = 0.0;
    for _ in 0..1200 {
        d.step([-0.4, 0.4]);
        let s = d.state();
        wander = wander.max((s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]));
    }
    let s = *d.state();
    let expected = (rim_speed(0.4) - rim_speed(-0.4)) / BEARING;
    println!(
        "yaw rate {:.4} rad/s (planar {expected:.4}), axle wandered {:.2} mm, swivel {:.1}°",
        s.angular_velocity[2],
        wander * 1e3,
        s.swivel / DEG
    );
    assert!(
        (s.angular_velocity[2] - expected).abs() < 0.07 * expected,
        "{}",
        s.angular_velocity[2]
    );
    assert!(wander < 0.005, "{wander}");
    // Each wheel rolled round a circle through where its tyre bears, in
    // opposite directions.
    let turn = s.attitude[2] - start.attitude[2];
    for (i, sign) in [(0, -1.0), (1, 1.0)] {
        let rolled = (s.wheels[i].angle - start.wheels[i].angle) * WHEEL;
        assert!(
            (rolled / (sign * turn * BEARING / 2.0) - 1.0).abs() < 0.02,
            "wheel {i}: {rolled} m for {turn} rad"
        );
    }
}

#[test]
fn coast_and_brake() {
    let mut d = settled(0.70);
    run(&mut d, 2.0, [0.5; 2]);
    let mut last_moving = 0;
    for step in 1..=800 {
        d.step([0.0; 2]);
        if speed(d.state()) >= 1e-4 {
            last_moving = step;
        }
    }
    let stop = last_moving as f64 * DT;
    println!("stopped {stop:.4} s after the duty went to zero");
    assert!(stop < 1.0, "{stop}");
    assert!(d.state().wheels.iter().all(|w| w.speed.abs() < 1e-3));
    // Then at rest: level, still, the encoders quiet.
    let s = *d.state();
    assert!(
        s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG,
        "{:?}",
        s.attitude
    );
    let still = held_still(&mut d, &s50(), 0.0, 1.0);
    println!(
        "then over 1 s: axle {:.1e} m, turn {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
        still.moved, still.turned, still.spin, still.wheels[0], still.wheels[1]
    );
    assert!(still.moved < 1e-6 && still.turned < 1e-6 && still.spin < 1e-4);
    assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
}

#[test]
fn powered_wheels_distinguish_free_towing_sliding_and_clamped_rotors() {
    let motor = s50().wheel_motor.unwrap();
    let volts = motor.reference_v;
    let sample = |d: &mut Dynamics| {
        let mut amps = [0.; 2];
        for _ in 0..400 {
            amps = d.step_powered([1.; 2], volts);
        }
        (d.state().wheels[0], amps[0], forward(d.state()))
    };
    // The dropped tyre turns against gear friction alone. No ground
    // contacts remain when the floor is taken away.
    let mut free = settled(0.7);
    free.set_floor(Some(&[]));
    let (spin, low, _) = sample(&mut free);
    assert_eq!(spin.load, 0.);
    assert!((low * motor.torque_nm_per_a - free.wheels[0].friction).abs() < 0.005);
    assert!((spin.speed * WHEEL - rim_speed(1.)).abs() < 0.01);

    // Tow a load from the chassis centre. The contact must transmit
    // about 3 N per tyre while rolling, with no synthetic current input.
    let mut tow = settled(0.7);
    tow.bodies[tow.links[0]].add_force(-6. * Vector::X, true);
    let (loaded, towing, travel) = sample(&mut tow);
    assert!(loaded.load > 0. && !loaded.slipping);
    assert!((loaded.speed * WHEEL - travel).abs() < 0.01);
    assert!(loaded.speed > 0. && loaded.speed < spin.speed);
    assert!(towing > low);

    // With the shell against a wall, the tyre can still slide. Its
    // rotation, not chassis translation, provides the back EMF.
    let mut slide = settled(0.7);
    wall(&mut slide);
    let _ = sample(&mut slide);
    let (slip, sliding, travel) = sample(&mut slide);
    assert!(slip.slipping && slip.speed > 1. && travel.abs() < 0.001);
    assert!(slip.speed < loaded.speed && sliding > towing);

    // Lock just one gearbox. Its peer must keep turning. On release the
    // clamped rotor must accelerate again under the same drive.
    let mut jam = settled(0.7);
    jam.set_floor(Some(&[]));
    jam.block_wheel(0, true);
    let initial = jam.state().wheels[0].angle;
    let (stuck, stalled, _) = sample(&mut jam);
    assert!(stuck.speed.abs() < 1e-3 && (stuck.angle - initial).abs() < 1e-3);
    assert!(stalled > sliding && (stalled - volts / motor.resistance_ohm).abs() < 1e-3);
    assert!(jam.state().wheels[1].angle > 1.);
    jam.block_wheel(0, false);
    let (released, current, _) = sample(&mut jam);
    assert!(released.speed > 1. && current < stalled);
    eprintln!(
        "free/tow/slip/lock rad/s={:?} A={:?}",
        [spin.speed, loaded.speed, slip.speed, stuck.speed],
        [low, towing, sliding, stalled]
    );
}

#[test]
fn powered_wheels_respond_to_sag_reverse_drive_brake_and_open_bridge() {
    let motor = s50().wheel_motor.unwrap();
    let volts = motor.reference_v;
    let mut d = settled(0.7);
    d.set_floor(Some(&[]));
    let initial = d.state().wheels;
    let start = d.step_powered([1., -1.], volts);
    assert_eq!(
        start,
        [
            motor.current(1., volts, initial[0].speed),
            motor.current(-1., volts, initial[1].speed),
        ]
    );
    assert!(start[0] > 0. && start[1] < 0.);
    for _ in 0..100 {
        d.step_powered([1., -1.], volts);
    }
    let fast = d.state().wheels;
    assert!(fast[0].speed > 0. && fast[1].speed < 0.);
    for _ in 0..100 {
        d.step_powered([1., -1.], 0.8 * volts);
    }
    let slow = d.state().wheels;
    for i in 0..2 {
        let sag = fast[i].speed.abs() - slow[i].speed.abs();
        assert!((sag - 0.2 * volts / motor.back_emf_v_per_rad_s).abs() < 0.05);
    }
    let brake = d.step_powered([0.; 2], volts);
    assert!(brake[0] < 0. && brake[1] > 0.);
    let braking = slow[0].speed - d.state().wheels[0].speed;
    let previous = d.state().wheels[0].speed;
    assert_eq!(d.step_powered([0.; 2], 0.), [0.; 2]);
    let coasting = previous - d.state().wheels[0].speed;
    assert!(braking > coasting && coasting > 0.);
    let mut parked = settled(0.7);
    for _ in 0..400 {
        assert_eq!(parked.step_powered([0.; 2], 0.), [0.; 2]);
    }
    assert!(speed(parked.state()) < 1e-4);
}

#[test]
fn missing_electrical_model_preserves_the_mechanical_path_exactly() {
    let mut model = s50();
    model.wheel_motor = None;
    let mut mechanical = Dynamics::new(&model, 0.7);
    let mut fallback = Dynamics::new(&model, 0.7);
    for duty in [[0.; 2], [0.4; 2], [-0.5, 0.8], [0.; 2]] {
        for _ in 0..100 {
            mechanical.step(duty);
            assert_eq!(fallback.step_powered(duty, 0.), [0.; 2]);
            assert_eq!(mechanical.state(), fallback.state());
        }
    }
}

#[test]
fn launch_slip_depends_on_the_floor() {
    for (friction, slips) in [(0.3, true), (0.8, false)] {
        let mut d = settled(friction);
        let mut trace = Vec::new();
        // The first 100 ms at full duty from rest.
        // Per step and wheel: the rim's speed ahead of the ground and
        // the wheel's slip flag.
        for _ in 0..40 {
            d.step([1.0; 2]);
            let s = *d.state();
            trace.push(
                s.wheels
                    .map(|w| (w.speed * WHEEL - forward(&s), w.slipping)),
            );
        }
        for wheel in 0..2 {
            let largest = trace.iter().map(|t| t[wheel].0).fold(f64::MIN, f64::max);
            let flagged = trace.iter().filter(|t| t[wheel].1).count();
            println!(
                "floor {friction}, wheel {wheel}: rim ahead of the ground by up to {:.1} mm/s, \
                 flagged in {flagged} of 40 steps; after step 8 at most {:.1} mm/s",
                largest * 1e3,
                trace[8..]
                    .iter()
                    .map(|t| t[wheel].0)
                    .fold(f64::MIN, f64::max)
                    * 1e3
            );
            if slips {
                assert!(largest > 0.02, "wheel {wheel}: {largest}");
                assert!(
                    trace.iter().all(|t| t[wheel].0 < 0.02 || t[wheel].1),
                    "wheel {wheel}: {trace:?}"
                );
            } else {
                assert!(
                    trace[8..].iter().all(|t| t[wheel].0 < 0.02 && !t[wheel].1),
                    "wheel {wheel}: {trace:?}"
                );
            }
        }
    }
}

#[test]
fn castor_turns_round_when_the_robot_reverses() {
    let mut d = settled(0.70);
    run(&mut d, 1.0, [0.5; 2]);
    let before = *d.state();
    let mut largest: f64 = 0.0;
    let mut swivel = Vec::new();
    for _ in 0..800 {
        d.step([-0.5; 2]);
        largest = largest.max((d.state().attitude[2] - before.attitude[2]).abs());
        swivel.push(d.state().swivel);
    }
    let s = *d.state();
    let turned = (s.swivel - before.swivel).abs();
    // Settled: the swivel's rate over the last quarter second.
    let rate = (swivel[799] - swivel[699]) / (100.0 * DT);
    println!(
        "swivel turned {:.1}°, then turning at {rate:.1e} rad/s; heading kick {:.3}° (largest {:.3}°)",
        turned / DEG,
        (s.attitude[2] - before.attitude[2]) / DEG,
        largest / DEG
    );
    assert!(rate.abs() < 0.01, "{rate}");
    assert!(
        (turned - 180.0 * DEG).abs() < 25.0 * DEG,
        "{}",
        turned / DEG
    );
    assert!(largest < 5.0 * DEG, "{}", largest / DEG);
}

#[test]
fn a_wheel_spun_up_turns_the_chassis_back_by_its_bare_inertia() {
    // Falling freely, the robot keeps its angular momentum: spinning
    // the wheels up turns the chassis the other way. The rotor seen
    // through the gearbox turns relative to the hub only, so the
    // chassis answers to the bare wheels' 2 × 0.000089 kg·m² of
    // the robot's 0.029 kg·m² of pitch inertia, not to the 0.0005 kg·m²
    // that wheel and rotor have together on the wheel's own joint.
    let mut d = Dynamics::new(&s50(), 0.70);
    d.set_floor(Some(&[]));
    run(&mut d, 0.3, [0.0; 2]);
    let axle = |d: &Dynamics| d.frame().rotation * Vector::Y;
    let pitch = |d: &Dynamics| d.velocities[0].1.dot(axle(d));
    let spin = |d: &Dynamics| (d.state().wheels[0].speed + d.state().wheels[1].speed) / 2.0;
    let (pitch0, spin0) = (pitch(&d), spin(&d));
    // The relative spin's own inertia, from its first step.
    d.step([1.0; 2]);
    let early = spin(&d) - spin0;
    run(&mut d, 0.1, [1.0; 2]);
    let (turned, spun) = (pitch(&d) - pitch0, spin(&d) - spin0);
    let expected = -2.0 * 0.000089 * spun / 0.029;
    // Torque over the first step: stall less the gear friction and the
    // motor's slope at the step's mean speed, against the wheel and
    // rotor together.
    let inertia = (0.65 - 0.1 - 0.0455 * early / 2.0) * DT / early;
    println!(
        "wheels spun up by {spun:.3} rad/s, chassis pitch rate {turned:.5} rad/s \
         (bare wheels {expected:.5}, wheel and rotor {:.5}); spin inertia about {inertia:.6} kg·m²",
        expected * 0.0005 / 0.000089
    );
    assert!(spun > 10.0, "{spun}");
    assert!(
        (turned - expected).abs() < 0.05 * expected.abs(),
        "{turned} vs {expected}"
    );
    assert!((inertia - 0.0005).abs() < 0.1 * 0.0005, "{inertia}");
}

#[test]
fn braking_follows_the_motor_law_in_every_quadrant() {
    // Falling freely, the wheels spun up to ±10 rad/s and then driven
    // the other way at full duty: the law asks for -0.65 - 0.0455 × 10
    // = -1.105 N·m at the start, more than the 0.65 N·m stall torque.
    // The wheel's speed over 10 ms against the law's, integrated over
    // the solver's substeps with the gear friction and the 0.0005 kg·m²
    // of wheel and rotor.
    for sign in [1.0, -1.0] {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&[]));
        let hold = sign * (0.0455 * 10.0 + 0.1) / 0.65;
        run(&mut d, 0.3, [hold; 2]);
        let start = d.state().wheels[0].speed;
        let h = DT / 4.0;
        let mut law = start;
        let mut worst: f64 = 0.0;
        for _ in 0..4 {
            d.step([-sign; 2]);
            for _ in 0..4 {
                // Implicit in the motor's slope, as the solver has it.
                let friction = 0.1 * law.signum();
                law = (0.0005 * law / h - sign * 0.65 - friction) / (0.0005 / h + 0.0455);
            }
            worst = worst.max((d.state().wheels[0].speed - law).abs());
        }
        let torque = -sign * 0.65 - 0.0455 * start;
        println!(
            "from {start:.3} rad/s at duty {}: {:.3} rad/s after 10 ms, the law {law:.3}; \
             torque at the start {torque:.3} N·m",
            -sign,
            d.state().wheels[0].speed
        );
        assert!((start - sign * 10.0).abs() < 0.05, "{start}");
        assert!(worst < 0.03 * start.abs(), "{worst}");
    }
}
