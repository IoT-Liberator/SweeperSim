// SPDX-License-Identifier: Apache-2.0
use super::*;

#[path = "tests/box_edges.rs"]
mod box_edges;

const S50: &str = include_str!("../../../../../robots/s50/robot.sdf");

fn s50() -> Model {
    Model::parse(S50).unwrap()
}

fn run(d: &mut Dynamics, seconds: f64, duty: [f64; 2]) {
    for _ in 0..(seconds * RATE).round() as usize {
        d.step(duty);
    }
}

const DEG: f64 = std::f64::consts::PI / 180.0;
const WHEEL: f64 = 0.035;
const TRACK: f64 = 0.239;
/// Planar prediction of a wheel's rim speed at a duty: the motor's
/// torque line less the gear friction, 0.5 m/s free speed, 0.65 N·m
/// stall and 0.10 N·m friction.
fn rim_speed(duty: f64) -> f64 {
    0.5 * (duty.abs() - 0.10 / 0.65).max(0.0) * duty.signum()
}

fn forward(s: &State) -> f64 {
    let (sin, cos) = s.attitude[2].sin_cos();
    s.velocity[0] * cos + s.velocity[1] * sin
}

fn speed(s: &State) -> f64 {
    s.velocity[0].hypot(s.velocity[1])
}

/// A robot that has settled on the default floor.
fn settled(friction: f64) -> Dynamics {
    let mut d = Dynamics::new(&s50(), friction);
    run(&mut d, 1.0, [0.0; 2]);
    d
}

#[test]
fn soft_step_restores_every_links_external_force_and_torque() {
    let furniture =
        crate::physics::soft::parse(r#"<soft><upholstery center="0.31 0 0.1" size="0.2 0.9 0.2"/></soft>"#).unwrap();
    let mut d = settled(0.7);
    d.set_soft(&furniture, Pose::IDENTITY);
    let loads = |d: &Dynamics| {
        d.links
            .iter()
            .map(|&h| {
                let body = &d.bodies[h];
                (body.user_force(), body.user_torque())
            })
            .collect::<Vec<_>>()
    };
    for preload in [false, true] {
        if preload {
            // Clearing the contact should preserve another user's loads.
            let bumper = &mut d.bodies[d.links[d.bumper_link]];
            bumper.add_force(Vector::new(0.01, 0.002, -0.003), true);
            bumper.add_torque(Vector::new(1e-5, -2e-5, 3e-5), true);
        }
        let before = loads(&d);
        let mut loaded = 0;
        for step in 0..300 {
            d.step([0.65; 2]);
            loaded += usize::from(d.soft_stats(0).bumper > 0.);
            assert_eq!(loads(&d), before, "step {step}, preload {preload}");
        }
        assert!(loaded > 1, "expected sustained bumper loading, preload {preload}");
    }
}

#[test]
fn rest() {
    let mut d = Dynamics::new(&s50(), 0.70);
    run(&mut d, 2.0, [0.0; 2]);
    let s = *d.state();
    let weight = 3.5 * GRAVITY;
    let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
    println!(
        "loads {:.3} + {:.3} + castor {:.3} = {loads:.3} N of {weight:.3} N; suspension {:.3?} mm; \
         roll {:.3}° pitch {:.3}°; speed {:.2e} m/s",
        s.wheels[0].load,
        s.wheels[1].load,
        s.caster_load,
        s.suspension.map(|q| q * 1e3),
        s.attitude[0] / DEG,
        s.attitude[1] / DEG,
        speed(&s),
    );
    assert!((loads - weight).abs() < 0.01 * weight, "{loads} N");
    assert!(
        s.suspension.iter().all(|q| q.abs() < 0.0015),
        "{:?}",
        s.suspension
    );
    assert!(
        s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG,
        "{:?}",
        s.attitude
    );
    assert!(
        speed(&s) < 1e-4 && s.velocity[2].abs() < 1e-4,
        "{:?}",
        s.velocity
    );
    // Sitting still over two more seconds: no creep, no jitter, no
    // turn and no encoder motion.
    let still = held_still(&mut d, &s50(), 0.0, 2.0);
    let creep = still.moved / 2.0;
    println!(
        "creep {creep:.3e} m/s, jitter {:.2e} m/s, turned {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
        still.jitter, still.turned, still.spin, still.wheels[0], still.wheels[1]
    );
    assert!(creep < 1e-6 && still.jitter < 1e-4, "creep {creep:e} m/s, jitter {:e} m/s", still.jitter);
    assert!(still.turned < 1e-6 && still.spin < 1e-4, "{} {}", still.turned, still.spin);
    assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
}

#[test]
fn the_castor_roller_counts_whatever_the_joint_order() {
    // An arm between the fork and the roller, the roller's joint ahead
    // of the arm's in the file: a single pass over the joints from the
    // fork would not reach the roller.
    let reordered = S50
        .replacen(
            "    <joint name=\"caster_swivel\"",
            "    <link name=\"caster_arm\">\n      <pose>0.14 0 0.02 0 0 0</pose>\n      <inertial>\n        \
             <mass>0.001</mass>\n        <inertia><ixx>1e-9</ixx><iyy>1e-9</iyy><izz>1e-9</izz></inertia>\n      \
             </inertial>\n    </link>\n    <joint name=\"caster_swivel\"",
            1,
        )
        .replacen("<parent>caster_fork</parent>", "<parent>caster_arm</parent>", 1)
        .replacen(
            "    <!-- Tyre friction",
            "    <joint name=\"caster_arm_mount\" type=\"fixed\">\n      <parent>caster_fork</parent>\n      \
             <child>caster_arm</child>\n    </joint>\n    <!-- Tyre friction",
            1,
        );
    let model = Model::parse(&reordered).unwrap();
    let order: Vec<_> = model.joints.iter().map(|j| j.name.as_str()).collect();
    assert_eq!(order[order.len() - 2..], ["caster_axle", "caster_arm_mount"]);
    let mut d = Dynamics::new(&model, 0.70);
    run(&mut d, 1.0, [0.0; 2]);
    let s = *d.state();
    let weight = model.links.iter().map(|l| l.mass).sum::<f64>() * GRAVITY;
    let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
    println!("castor {:.3} N, loads {loads:.3} N of {weight:.3} N", s.caster_load);
    assert_eq!(d.caster_links.len(), 3);
    assert!((loads - weight).abs() < 0.01 * weight && s.caster_load > 4.0, "{loads}");
}

#[test]
fn standing_still_the_chassis_does_not_rock() {
    let mut d = settled(0.70);
    run(&mut d, 2.0, [0.0; 2]);
    let mut peak = [0.0_f64; 3];
    for _ in 0..400 {
        d.step([0.0; 2]);
        for (p, w) in peak.iter_mut().zip(d.state().angular_velocity) {
            *p = p.max(w.abs());
        }
    }
    println!("largest angular velocity at rest {peak:?} rad/s");
    // A tenth of the IMU's gyroscope count of 1.07e-3 rad/s.
    assert!(peak.iter().all(|w| *w < 1e-4), "{peak:?}");
}

#[test]
fn every_model_stands_level_on_the_floor() {
    let models = [
        S50,
        include_str!("../../../../../robots/s6-pure/robot.sdf"),
        include_str!("../../../../../robots/mjstg1/robot.sdf"),
    ];
    for text in models {
        let model = Model::parse(text).unwrap();
        let weight = model.links.iter().map(|l| l.mass).sum::<f64>() * GRAVITY;
        let mut d = Dynamics::new(&model, 0.70);
        run(&mut d, 2.0, [0.0; 2]);
        let s = *d.state();
        let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
        println!(
            "{}: loads {loads:.3} N of {weight:.3} N, suspension {:.3?} mm, pitch {:.3}°, speed {:.1e} m/s",
            model.name,
            s.suspension.map(|q| q * 1e3),
            s.attitude[1] / DEG,
            speed(&s)
        );
        assert!(
            (loads - weight).abs() < 0.01 * weight,
            "{} {loads}",
            model.name
        );
        assert!(
            s.suspension.iter().all(|q| q.abs() < 0.0015),
            "{} {:?}",
            model.name,
            s.suspension
        );
        assert!(s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG);
        assert!(speed(&s) < 1e-4, "{} {:?}", model.name, s.velocity);
        assert_eq!(s.lds_cap.is_some(), model.lds_cap_trigger.is_some());
        let still = held_still(&mut d, &model, 0.0, 1.0);
        println!(
            "  then over 1 s: axle {:.1e} m, turn {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
            still.moved, still.turned, still.spin, still.wheels[0], still.wheels[1]
        );
        // The narrow treads rock a standing robot a little: a light one on
        // a narrow track by 1.6e-6 rad at up to 1.1e-4 rad/s, a tenth of
        // a gyroscope count.
        assert!(still.moved < 1e-6 && still.turned < 5e-6 && still.spin < 2e-4, "{}", model.name);
        assert!(still.wheels.iter().all(|a| *a < 1e-5), "{} {:?}", model.name, still.wheels);
    }
}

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
        assert!((turned * WHEEL / travel - 1.0).abs() < 0.01, "wheel {i}: {turned} rad for {travel} m");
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
    let expected = (rim_speed(0.4) - rim_speed(-0.4)) / TRACK;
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
    // Each wheel rolled half the track round the turn, in opposite
    // directions.
    let turn = s.attitude[2] - start.attitude[2];
    for (i, sign) in [(0, -1.0), (1, 1.0)] {
        let rolled = (s.wheels[i].angle - start.wheels[i].angle) * WHEEL;
        assert!((rolled / (sign * turn * TRACK / 2.0) - 1.0).abs() < 0.02, "wheel {i}: {rolled} m for {turn} rad");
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
    assert!(s.attitude[0].abs() < 0.5 * DEG && s.attitude[1].abs() < 0.5 * DEG, "{:?}", s.attitude);
    let still = held_still(&mut d, &s50(), 0.0, 1.0);
    println!(
        "then over 1 s: axle {:.1e} m, turn {:.1e} rad at up to {:.1e} rad/s, wheels {:.1e} {:.1e} rad",
        still.moved, still.turned, still.spin, still.wheels[0], still.wheels[1]
    );
    assert!(still.moved < 1e-6 && still.turned < 1e-6 && still.spin < 1e-4);
    assert!(still.wheels.iter().all(|a| *a < 1e-5), "{:?}", still.wheels);
}

fn block(center: [f64; 3], half: [f64; 3], friction: f64) -> Block {
    Block {
        center,
        half,
        yaw: 0.0,
        friction,
    }
}

/// A wall whose face is at x = 0.5 m.
fn wall(d: &mut Dynamics) {
    d.add_box(block([0.55, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5));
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
    let mut legacy = Dynamics::new(&model, 0.7);
    let mut fallback = Dynamics::new(&model, 0.7);
    for duty in [[0.; 2], [0.4; 2], [-0.5, 0.8], [0.; 2]] {
        for _ in 0..100 {
            legacy.step(duty);
            assert_eq!(fallback.step_powered(duty, 0.), [0.; 2]);
            assert_eq!(legacy.state(), fallback.state());
        }
    }
}

#[test]
fn wall_stalls_the_wheels_and_full_duty_spins_them() {
    let mut d = settled(0.70);
    wall(&mut d);
    // The rigid shell's front sits at 0.1765 − 0.009 m from the model
    // origin. Over the run in: the deepest the shell went, the farthest
    // the rigid body went past its travel, and the contact when the
    // shell reached the switches' 4.5 mm.
    let past = |s: &State| s.origin[0] + 0.1675 - 0.5;
    let (mut deepest, mut farthest, mut at_trigger) = (0.0_f64, f64::MIN, None);
    for _ in 0..2400 {
        d.step([0.4; 2]);
        let s = d.state();
        deepest = deepest.min(s.bumper);
        farthest = farthest.max(past(s));
        if -s.bumper >= 0.0045 && at_trigger.is_none() {
            at_trigger = Some(s.bumper_contact);
        }
    }
    println!(
        "run in: shell at most {:.4} mm in, rigid body at most {:.4} mm past its travel; \
         contact at the trigger {at_trigger:?}",
        -deepest * 1e3,
        farthest * 1e3
    );
    assert!(-deepest <= 0.009 + 1e-4 && farthest < 0.0002, "{deepest} {farthest}");
    // Head on: within the 10 mm centre band, both switches close.
    assert!(at_trigger.flatten().is_some_and(|y| y.abs() < 0.010), "{at_trigger:?}");
    let s = *d.state();
    let overrun = past(&s);
    println!(
        "duty 0.4: speed {:.2e} m/s, bumper {:.3} mm, chassis past the travel {:.3} mm, \
         wheels {:.2e} {:.2e} rad/s, pitch {:.3}°",
        speed(&s),
        s.bumper * 1e3,
        overrun * 1e3,
        s.wheels[0].speed,
        s.wheels[1].speed,
        s.attitude[1] / DEG
    );
    assert!(speed(&s) < 1e-3, "{:?}", s.velocity);
    assert!(
        -s.bumper >= 0.0045 && -s.bumper <= 0.009 + 1e-4,
        "{}",
        s.bumper
    );
    assert!(overrun < 0.0002, "{overrun}");
    assert!(
        s.wheels.iter().all(|w| w.speed.abs() < 0.05 && !w.slipping),
        "{:?}",
        s.wheels
    );
    assert!(s.bumper_contact.is_some());

    let mut farthest = f64::MIN;
    for _ in 0..800 {
        d.step([1.0; 2]);
        farthest = farthest.max(past(d.state()));
    }
    assert!(farthest < 0.0002, "{farthest}");
    let s = *d.state();
    println!(
        "duty 1.0: speed {:.2e} m/s, wheels {:.3} {:.3} rad/s, slipping {:?}, pitch {:.3}°",
        speed(&s),
        s.wheels[0].speed,
        s.wheels[1].speed,
        s.wheels.map(|w| w.slipping),
        s.attitude[1] / DEG
    );
    assert!(
        s.wheels.iter().all(|w| w.slipping && w.speed > 1.0),
        "{:?}",
        s.wheels
    );
    assert!(speed(&s) < 1e-3, "{:?}", s.velocity);
}

#[test]
fn pressed_against_a_wall_without_duty_it_stays_put() {
    let mut d = settled(0.70);
    wall(&mut d);
    // Drive in until the switches would close, and a firmware's
    // reaction time on.
    while -d.state().bumper < 0.0045 {
        d.step([0.52; 2]);
    }
    run(&mut d, 0.025, [0.52; 2]);
    run(&mut d, 1.0, [0.0; 2]);
    let a = *d.state();
    run(&mut d, 1.0, [0.0; 2]);
    let b = *d.state();
    let creep = (b.axle[0] - a.axle[0]).hypot(b.axle[1] - a.axle[1]);
    let turn = (b.attitude[2] - a.attitude[2]).abs();
    println!(
        "shell {:.3} mm; creep {creep:.2e} m/s, turn {turn:.2e} rad/s, wheels {:.1e} {:.1e} rad/s",
        -b.bumper * 1e3,
        b.wheels[0].speed,
        b.wheels[1].speed
    );
    assert!(-b.bumper > 0.0045 && b.bumper_contact.is_some() && b.touching);
    assert!(creep < 1e-7 && turn < 1e-7, "{creep} {turn}");
}

#[test]
fn oblique_wall_touches_the_nearer_side() {
    for (yaw, side) in [(30.0 * DEG, -1.0), (-30.0 * DEG, 1.0)] {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.place(0.0, 0.0, yaw);
        wall(&mut d);
        run(&mut d, 0.5, [0.0; 2]);
        let (mut first, mut trigger) = (None, None);
        for step in 0..2400 {
            d.step([0.4; 2]);
            let s = d.state();
            if let (None, Some(y)) = (first, s.bumper_contact) {
                first = Some(y);
            }
            // The step where the shell reaches the switches' 4.5 mm.
            if -s.bumper >= 0.0045 && trigger.is_none() {
                trigger = Some((step, s.bumper_contact));
            }
        }
        let last = d.state().bumper_contact;
        println!(
            "heading {:.0}°: first contact at y = {first:?}, at the trigger {trigger:?}, last {last:?}",
            yaw / DEG
        );
        let first = first.expect("the shell reaches the wall");
        assert!(first * side > 0.05, "{first}");
        // At the trigger only the nearer switch closes: the contact lies
        // outside the 10 mm centre band on that side.
        let (_, at) = trigger.expect("the shell reaches the trigger");
        assert!(at.is_some_and(|y| y * side > 0.010), "{at:?}");
        assert!(last.is_some_and(|y| y * side > 0.010), "{last:?}");
    }
}

/// Reverses at `duty` from heading `yaw` with a wall's face across the
/// world X axis at x = -0.5 m, or along it at y = 0.1765 + `gap` with
/// `along`; returns the largest shell displacement either way over the
/// last two seconds, every bumper contact seen and the final state.
/// Meeting the wall, some 2.2 s in, jolts the shell on its spring.
fn reverse_into(yaw: f64, along: Option<f64>) -> (f64, Vec<f64>, State) {
    let mut d = Dynamics::new(&s50(), 0.70);
    d.place(0.0, 0.0, yaw);
    match along {
        Some(gap) => d.add_box(block([0.0, 0.1765 + gap + 0.05, 0.1], [2.0, 0.05, 0.1], 0.5)),
        None => d.add_box(block([-0.55, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5)),
    }
    run(&mut d, 0.5, [0.0; 2]);
    let (mut shell, mut contacts) = (0.0_f64, Vec::new());
    for step in 0..2400 {
        d.step([-0.5; 2]);
        let s = d.state();
        if step >= 1600 {
            shell = shell.max(s.bumper.abs());
        }
        contacts.extend(s.bumper_contact);
    }
    (shell, contacts, *d.state())
}

#[test]
fn a_wall_behind_the_robot_does_not_touch_the_bumper() {
    // Backing diagonally into a wall: the contact is at 150° on the
    // shell's circle, in the rear arc that stays on the chassis.
    let (shell, contacts, s) = reverse_into(30.0 * DEG, None);
    println!(
        "backing in at 30°: shell moved up to {:.2e} m, {} bumper contacts, touching {}, \
         origin x {:.4} m, speed {:.1e} m/s",
        shell,
        contacts.len(),
        s.touching,
        s.origin[0],
        speed(&s)
    );
    assert!(s.touching && speed(&s) < 1e-3, "{s:?}");
    assert!(contacts.is_empty(), "{:?}", &contacts[..contacts.len().min(5)]);
    assert!(shell < 2e-5, "{shell}");
    // The robot's back stops on the wall: the circle of the shell.
    let back = s.origin[0] - 0.1765 * (1.0 - 1e-3);
    assert!(back > -0.5 - 3e-4, "{back}");

    // Reversing along a wall on the left, turned 2° towards it: the
    // contact at 92° slides along the seam of the two arcs.
    let (shell, contacts, s) = reverse_into(-2.0 * DEG, Some(0.002));
    let gap = 0.1765 + 0.002 - s.origin[1];
    println!(
        "reversing along a wall: shell moved up to {:.2e} m, {} bumper contacts, \
         touching {}, centre {:.2} mm from the wall",
        shell,
        contacts.len(),
        s.touching,
        gap * 1e3
    );
    assert!(s.touching && contacts.is_empty() && shell < 2e-5, "{s:?}");
    assert!((gap - 0.1765).abs() < 3e-4, "{gap}");
}

#[test]
fn a_wall_behind_a_pushed_in_shell_does_not_squeeze_it() {
    // Pressed into a wall, the shell is 9 mm back on its joint; a full
    // circle on the bumper would reach 9 mm out behind the rigid body.
    // A wall put 1 mm behind the body must not touch the shell.
    let mut d = settled(0.70);
    wall(&mut d);
    run(&mut d, 4.0, [0.4; 2]);
    let pressed = *d.state();
    let back = pressed.origin[0] - 0.1765 - 0.001;
    d.add_box(block([back - 0.05, 0.0, 0.1], [0.05, 1.0, 0.1], 0.5));
    let mut shell = [f64::MAX, f64::MIN];
    let mut fastest: f64 = 0.0;
    for step in 0..1600 {
        d.step(if step < 800 { [0.4; 2] } else { [0.0; 2] });
        let s = d.state();
        shell = [shell[0].min(s.bumper), shell[1].max(s.bumper)];
        fastest = fastest.max(speed(s));
    }
    let s = *d.state();
    println!(
        "pressed {:.3} mm, then between {:.3} and {:.3} mm, fastest {fastest:.1e} m/s; \
         at rest {:.3} mm, contact {:?}, back {:.3} mm from the wall",
        pressed.bumper * 1e3,
        shell[0] * 1e3,
        shell[1] * 1e3,
        s.bumper * 1e3,
        s.bumper_contact,
        (s.origin[0] - 0.1765 - back) * 1e3
    );
    // Nothing moves, at duty 0.4 nor at duty 0, where the gear
    // friction holds the robot against the shell's spring. With the
    // shell's full circle on the bumper, the new wall pushes the shell
    // 4 mm out.
    assert!(shell[0] > pressed.bumper - 5e-5 && shell[1] < pressed.bumper + 5e-5, "{shell:?}");
    assert!(fastest < 1e-4, "{fastest}");
    assert!(s.bumper_contact.is_some_and(|y| y.abs() < 0.01), "{s:?}");
    assert!((s.origin[0] - 0.1765 - back - 0.001).abs() < 5e-5, "{:?}", s.origin);
}

#[test]
fn the_bumper_spring_holds_its_preload() {
    // A steady push on the shell, below and above the spring's 0.5 N at
    // the forward stop (450 N/m, 1.11 mm of preload travel).
    for (push, expected) in [(0.4, 0.0), (0.9, (0.9 - 0.5) / 450.0)] {
        let mut d = settled(0.70);
        let shell = d.links[d.bumper_link];
        let back = d.frame().rotation * Vector::new(-push, 0.0, 0.0);
        d.bodies[shell].add_force(back, true);
        run(&mut d, 1.0, [0.0; 2]);
        let s = *d.state();
        println!("pushed with {push} N: shell {:.4} mm in (spring line {:.4} mm)", -s.bumper * 1e3, expected * 1e3);
        assert!((-s.bumper - expected).abs() <= PRELOAD_RAMP + 2e-6, "{}", s.bumper);
        assert!(speed(&s) < 1e-4, "{:?}", s.velocity);
    }
    // Standing still, the shell rests on its stop.
    let s = *settled(0.70).state();
    assert!(s.bumper.abs() < 2e-6, "{}", s.bumper);
}

#[test]
fn pressed_on_both_sides_the_shell_closes_both_switches() {
    // Two posts ahead of the shell at bearings of ±50°, met at once.
    let mut d = settled(0.70);
    let (sin, cos) = (50.0 * DEG).sin_cos();
    for side in [1.0, -1.0] {
        d.add_box(block([0.1765 * cos + 0.03, side * 0.1765 * sin, 0.1], [0.01, 0.01, 0.1], 0.5));
    }
    let mut both = None;
    for step in 0..1600 {
        d.step([0.4; 2]);
        let s = d.state();
        if -s.bumper >= 0.0045 && both.is_none() {
            both = Some((step, s.bumper_contact));
        }
    }
    let s = *d.state();
    println!(
        "two posts: shell at the trigger {both:?}, at rest {:.2} mm with contact {:?}",
        -s.bumper * 1e3,
        s.bumper_contact
    );
    assert_eq!(both.map(|b| b.1), Some(Some(0.0)));
    assert!(-s.bumper > 0.0045 && s.bumper_contact == Some(0.0), "{s:?}");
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
            trace.push(s.wheels.map(|w| (w.speed * WHEEL - forward(&s), w.slipping)));
        }
        for wheel in 0..2 {
            let largest = trace.iter().map(|t| t[wheel].0).fold(f64::MIN, f64::max);
            let flagged = trace.iter().filter(|t| t[wheel].1).count();
            println!(
                "floor {friction}, wheel {wheel}: rim ahead of the ground by up to {:.1} mm/s, \
                 flagged in {flagged} of 40 steps; after step 8 at most {:.1} mm/s",
                largest * 1e3,
                trace[8..].iter().map(|t| t[wheel].0).fold(f64::MIN, f64::max) * 1e3
            );
            if slips {
                assert!(largest > 0.02, "wheel {wheel}: {largest}");
                assert!(trace.iter().all(|t| t[wheel].0 < 0.02 || t[wheel].1), "wheel {wheel}: {trace:?}");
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
fn a_wheel_over_a_slot_drops_to_its_stop() {
    let mut d = Dynamics::new(&s50(), 0.70);
    // A trench along X under the left wheel, 60 mm wide.
    d.set_floor(Some(&[
        block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
        block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
    ]));
    run(&mut d, 1.0, [0.0; 2]);
    // The hanging wheel on its stop over the next second: no chatter.
    let (mut low, mut high, mut flips) = (f64::MAX, f64::MIN, 0);
    let mut last = (d.state().suspension[0], 0.0_f64);
    for _ in 0..400 {
        d.step([0.0; 2]);
        let q = d.state().suspension[0];
        (low, high) = (low.min(q), high.max(q));
        let change = q - last.0;
        if change * last.1 < 0.0 && change.abs() > 1e-7 {
            flips += 1;
        }
        last = (q, if change.abs() > 1e-7 { change } else { last.1 });
    }
    let s = *d.state();
    println!(
        "hanging wheel between {:.4} and {:.4} mm over 1 s, {flips} reversals of more than 0.1 µm",
        low * 1e3,
        high * 1e3
    );
    assert!(high - low < 2e-6 && flips == 0, "{low} {high} {flips}");
    println!(
        "suspension {:.3?} mm, origin z {:.2} mm, roll {:.2}°, loads {:.2} {:.2} castor {:.2} N",
        s.suspension.map(|q| q * 1e3),
        s.origin[2] * 1e3,
        s.attitude[0] / DEG,
        s.wheels[0].load,
        s.wheels[1].load,
        s.caster_load
    );
    assert!(
        (s.suspension[0] + 0.014).abs() < 1e-4,
        "{}",
        s.suspension[0]
    );
    assert!(
        s.origin[2] > -0.02 && speed(&s) < 1e-4,
        "{:?} {:?}",
        s.origin,
        s.velocity
    );
    assert_eq!(s.wheels[0].load, 0.0);
}

#[test]
fn joints_run_past_their_stops_by_well_under_0_2_mm() {
    // The bumper shell against a post off its centre line, where the
    // shell meets its joint's stop before the rigid body meets the
    // post, at 0.3 and 0.42 m/s. Without the moving stops the shell ran
    // 0.24 and 0.35 mm past its 9 mm.
    let mut worst: f64 = 0.0;
    for duty in [0.754, 1.0] {
        for y in [0.08, 0.10, 0.12, 0.14] {
            let mut d = settled(0.70);
            let x = (0.1765_f64 * 0.1765 - y * y).sqrt() + 0.25;
            d.add_box(block([x + 0.005, y, 0.1], [0.005, 0.005, 0.1], 0.5));
            let (mut low, mut fastest) = (0.0_f64, 0.0_f64);
            for _ in 0..800 {
                d.step([duty; 2]);
                low = low.min(d.state().bumper);
                fastest = fastest.max(forward(d.state()));
            }
            println!("post at y = {y}, {fastest:.3} m/s: shell {:.4} mm past its stop", (-0.009 - low) * 1e3);
            assert!(-low > 0.0089, "{low}");
            worst = worst.max(-0.009 - low);
        }
    }
    assert!(worst < 1e-4, "{worst}");


    // The left wheel dropping into a pit at 0.42 m/s: 0.055 mm past its
    // stop with the model's limits; with the moving stops the wheel
    // stops early, falls the rest of the way onto the model's limit and
    // runs 0.10 mm past.
    let mut d = Dynamics::new(&s50(), 0.70);
    d.set_floor(Some(&[
        block([0.0, -2.43, -0.5], [5.0, 2.5, 0.5], 0.70),
        block([0.0, 2.7, -0.5], [5.0, 2.5, 0.5], 0.70),
        block([-2.3, 0.135, -0.5], [2.5, 0.065, 0.5], 0.70),
        block([2.8, 0.135, -0.5], [2.5, 0.065, 0.5], 0.70),
    ]));
    run(&mut d, 0.5, [0.0; 2]);
    let mut low: f64 = 0.0;
    for _ in 0..1200 {
        d.step([1.0; 2]);
        low = low.min(d.state().suspension[0]);
    }
    println!("pit at full duty: suspension {:.4} mm past its stop", (-0.014 - low) * 1e3);
    assert!(-low > 0.0139 && -0.014 - low < 1.5e-4, "{low}");
}

#[test]
fn the_orientation_quaternion_is_the_attitude() {
    // Rolled on a wheel hanging in a slot, pitched by the castor and
    // turned through more than a turn.
    let mut d = Dynamics::new(&s50(), 0.70);
    d.set_floor(Some(&[
        block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
        block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
    ]));
    run(&mut d, 1.0, [0.0; 2]);
    let mut worst: f64 = 0.0;
    let mut rolled: f64 = 0.0;
    for step in 0..3200 {
        if step == 400 {
            d.set_floor(None);
        }
        d.step(if step < 400 { [0.0; 2] } else { [-0.6, 0.6] });
        let s = d.state();
        rolled = rolled.max(s.attitude[0].abs());
        let [w, x, y, z] = s.orientation;
        let q = Rotation::from_xyzw(x, y, z, w);
        let [roll, pitch, yaw] = s.attitude;
        let euler = Rotation::from_euler(EulerRot::ZYX, yaw, pitch, roll);
        // The same rotation up to the quaternion's sign; component
        // differences rather than an angle, whose arccosine loses
        // precision near zero.
        let apart = (q - euler).length().min((q + euler).length());
        worst = worst.max(apart).max((q.length() - 1.0).abs());
    }
    let s = *d.state();
    println!(
        "roll up to {:.2}°, yaw {:.2} turns; quaternion against attitude within {worst:.1e}",
        rolled / DEG,
        s.attitude[2] / TAU
    );
    assert!(s.attitude[2] > TAU && rolled > 2.0 * DEG, "{:?}", s.attitude);
    assert!(worst < 1e-12, "{worst}");
}

#[test]
fn floor_sensors_see_a_step_down_before_the_wheels_reach_it() {
    let model = s50();
    let mut d = Dynamics::new(&model, 0.70);
    let edge = 0.4;
    d.set_floor(Some(&[
        block([edge - 5.0, 0.0, -0.5], [5.0, 5.0, 0.5], 0.70),
        block([edge + 5.0, 0.0, -0.53], [5.0, 5.0, 0.5], 0.70),
    ]));
    run(&mut d, 0.5, [0.0; 2]);
    let sensors: Vec<_> = model
        .sensors
        .iter()
        .filter(|s| s.name.starts_with("cliff_front"))
        .map(|s| s.pose)
        .collect();
    assert_eq!(sensors.len(), 2);
    // Each sensor's range along its view, None when it sees no floor
    // within its 0.1 m.
    let ranges = |d: &Dynamics| -> Vec<Option<f64>> {
        let [w, x, y, z] = d.state().orientation;
        let turn = Rotation::from_xyzw(x, y, z, w);
        sensors
            .iter()
            .map(|p| {
                let (at, _) = d.point([p[0], p[1], p[2]]);
                d.floor_ray(at, array(turn * pose(*p).rotation * Vector::X), 0.1)
            })
            .collect()
    };
    // On the upper floor both sensors see it 15 mm below them.
    let upper = ranges(&d);
    assert!(upper.iter().all(|r| r.is_some_and(|r| (r - 0.015).abs() < 0.002)), "{upper:?}");
    let mut seen = None;
    let mut before = d.point([sensors[0][0], sensors[0][1], sensors[0][2]]).0;
    let mut worst: f64 = 0.0;
    for step in 0..4000 {
        d.step([0.25; 2]);
        let s = *d.state();
        // The sensor point's velocity against its own motion over the
        // step, once the robot runs at a steady speed: while it speeds
        // up, the velocity at the end of a step leads the step's mean.
        let (at, velocity) = d.point([sensors[0][0], sensors[0][1], sensors[0][2]]);
        let moved = (Vector::from(at) - Vector::from(before)) / DT;
        if step >= 200 {
            worst = worst.max((Vector::from(velocity) - moved).length());
        }
        before = at;
        let now = ranges(&d);
        if now.iter().any(|r| r.is_none_or(|r| r > 0.035)) {
            seen = Some((s.axle[0], now));
            break;
        }
    }
    let (axle, now) = seen.expect("the sensors reach the edge");
    println!(
        "ranges {upper:.4?} m on the upper floor, {now:.4?} m with the axle {:.1} mm before the edge; \
         point velocity within {worst:.1e} m/s of its motion",
        (edge - axle) * 1e3
    );
    assert!(axle + WHEEL < edge, "{axle}");
    // The sensor past the edge sees the lower floor, 30 mm further down.
    assert!(now.iter().any(|r| r.is_some_and(|r| (r - 0.045).abs() < 0.003)), "{now:?}");
    assert!(worst < 1e-5, "{worst}");
}

#[test]
fn a_riser_against_the_castor_carries_no_floor_load() {
    // A 13 mm bar across the floor 20 mm ahead of the castor roller,
    // under the shell's 14 mm of clearance. Its face is higher than the
    // roller's axle, so it pushes the roller straight back; at duty 0.25
    // the roller stays against it. Counted as floor load, the push
    // would add some 5 N to the castor's.
    let mut d = Dynamics::new(&s50(), 0.70);
    d.set_floor(Some(&[
        block([0.0, 0.0, -0.5], [5.0, 5.0, 0.5], 0.70),
        block([0.1575 + 0.02, 0.0, 0.0065], [0.01, 0.3, 0.0065], 0.70),
    ]));
    run(&mut d, 0.5, [0.0; 2]);
    let rest = *d.state();
    run(&mut d, 1.5, [0.25; 2]);
    let s = *d.state();
    let weight = 3.5 * GRAVITY;
    let loads = s.wheels[0].load + s.wheels[1].load + s.caster_load;
    let pushed: f64 = d
        .manifolds(d.caster_links[1], 0)
        .iter()
        .filter(|m| m.normal.z.abs() < 0.1)
        .flat_map(|m| m.points.iter().map(|p| p.2 / DT))
        .sum();
    println!(
        "castor {:.2} N at rest, {:.2} N against the riser, which pushes {pushed:.2} N; \
         loads {loads:.2} N of {weight:.2} N; moved {:.1} mm, speed {:.1e} m/s",
        rest.caster_load,
        s.caster_load,
        (s.axle[0] - rest.axle[0]) * 1e3,
        speed(&s)
    );
    assert!(s.axle[0] - rest.axle[0] > 0.0095 && speed(&s) < 1e-3, "{:?}", s.axle);
    assert!(pushed > 1.0, "{pushed}");
    assert!(s.caster_load < rest.caster_load + 0.2, "{}", s.caster_load);
    assert!((loads - weight).abs() < 0.02 * weight, "{loads}");
}

#[test]
fn a_wheel_beside_a_ledge_rests_on_it() {
    // The left wheel's centre over a gap, the floor's edge 5 mm to its
    // side, outside and then inside: the real 22 mm tyre overlaps the
    // ledge by 6 mm. The shoulders' clearance lowers the wheel by 0.5 mm,
    // and resting on the ledge off its centre it rolls the robot by up
    // to half a degree. The narrow tread alone drops into the gap.
    let rest = *settled(0.70).state();
    for (name, floor) in [
        ("outside", [block([0.0, -2.465, -0.5], [5.0, 2.535, 0.5], 0.70), block([0.0, 2.6245, -0.5], [5.0, 2.5, 0.5], 0.70)]),
        ("inside", [block([0.0, -2.5, -0.5], [5.0, 2.6145, 0.5], 0.70), block([0.0, 2.68, -0.5], [5.0, 2.5, 0.5], 0.70)]),
    ] {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.set_floor(Some(&floor));
        run(&mut d, 2.0, [0.0; 2]);
        let s = *d.state();
        println!(
            "ledge {name}: suspension {:.2} mm (on the floor {:.2}), roll {:.2}°, loads {:.2} {:.2} castor {:.2} N",
            s.suspension[0] * 1e3,
            rest.suspension[0] * 1e3,
            s.attitude[0] / DEG,
            s.wheels[0].load,
            s.wheels[1].load,
            s.caster_load
        );
        assert!((s.suspension[0] - rest.suspension[0]).abs() < 0.001, "{:?}", s.suspension);
        assert!(s.attitude[0].abs() < 0.6 * DEG, "{:?}", s.attitude);
        assert!((s.wheels[0].load - rest.wheels[0].load).abs() < 1.5, "{:?}", s.wheels);
        assert!(speed(&s) < 1e-4, "{:?}", s.velocity);
    }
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
    assert!((turned - expected).abs() < 0.05 * expected.abs(), "{turned} vs {expected}");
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

/// Kinetic energy of the whole robot, J.
fn kinetic(d: &Dynamics, model: &Model) -> f64 {
    model
        .links
        .iter()
        .enumerate()
        .map(|(i, link)| {
            let (v, w) = d.velocities[i];
            let local = d.bodies[d.links[i]].rotation().inverse() * w;
            let [a, b, c] = link.inertia;
            0.5 * link.mass * v.length_squared() + 0.5 * (a * local.x.powi(2) + b * local.y.powi(2) + c * local.z.powi(2))
        })
        .sum()
}

/// What moved over `seconds` at zero duty after `settle` seconds of it.
struct Stillness {
    /// Largest change of each wheel's angle, rad.
    wheels: [f64; 2],
    /// Largest chassis angular speed, rad/s.
    spin: f64,
    /// Largest move of the axle, m, and turn of the chassis, rad.
    moved: f64,
    turned: f64,
    /// Largest speed of the axle, m/s.
    jitter: f64,
    /// Kinetic energy at the start and its largest value after, J.
    energy: [f64; 2],
}

fn held_still(d: &mut Dynamics, model: &Model, settle: f64, seconds: f64) -> Stillness {
    run(d, settle, [0.0; 2]);
    let start = *d.state();
    let mut still = Stillness {
        wheels: [0.0; 2],
        spin: 0.0,
        moved: 0.0,
        turned: 0.0,
        jitter: 0.0,
        energy: [kinetic(d, model); 2],
    };
    for _ in 0..(seconds * RATE) as usize {
        d.step([0.0; 2]);
        let s = d.state();
        for i in 0..2 {
            still.wheels[i] = still.wheels[i].max((s.wheels[i].angle - start.wheels[i].angle).abs());
        }
        still.spin = still.spin.max(Vector::from(s.angular_velocity).length());
        still.moved = still.moved.max((Vector::from(s.axle) - Vector::from(start.axle)).length());
        still.jitter = still.jitter.max(Vector::from(s.velocity).length());
        let [w, x, y, z] = s.orientation;
        let [w0, x0, y0, z0] = start.orientation;
        let turn = Rotation::from_xyzw(x, y, z, w) * Rotation::from_xyzw(x0, y0, z0, w0).inverse();
        still.turned = still.turned.max(turn.to_scaled_axis().length());
        still.energy[1] = still.energy[1].max(kinetic(d, model));
    }
    still
}

#[test]
fn released_in_hard_cases_nothing_drifts_or_gains_energy() {
    let model = s50();
    // `creep`: what the case may move over the 2 s, m and rad.
    let check = |name: &str, d: &mut Dynamics, creep: f64| {
        let s = held_still(d, &model, 1.0, 2.0);
        println!(
            "{name}: over 2 s the wheels turned {:.1e} and {:.1e} rad, the axle moved {:.1e} m, \
             the chassis turned {:.1e} rad at up to {:.1e} rad/s; kinetic energy {:.2e} J, up to {:.2e} J",
            s.wheels[0], s.wheels[1], s.moved, s.turned, s.spin, s.energy[0], s.energy[1]
        );
        // An encoder pulse is 2π/262 = 0.024 rad of wheel. A joint held
        // on a soft stop keeps a small velocity into it that its stop
        // takes back every substep: a hanging wheel module reads
        // 3e-4 m/s and 7e-9 J without moving.
        assert!(s.wheels.iter().all(|a| *a < 1e-4), "{name} {:?}", s.wheels);
        assert!(s.moved < creep && s.turned < 10.0 * creep && s.spin < 1e-4, "{name}");
        assert!(s.energy[1] <= s.energy[0] * 1.01 + 1e-12, "{name} {:?}", s.energy);
    };
    // Full duty against a wall, wheels slipping, then released.
    let mut d = settled(0.70);
    wall(&mut d);
    run(&mut d, 3.0, [0.4; 2]);
    run(&mut d, 1.0, [1.0; 2]);
    check("released from full duty against a wall", &mut d, 1e-8);
    // One wheel hanging in a slot, its motor run and released.
    let mut d = Dynamics::new(&model, 0.70);
    d.set_floor(Some(&[
        block([0.0, -2.455, -0.5], [5.0, 2.545, 0.5], 0.70),
        block([0.0, 2.575, -0.5], [5.0, 2.425, 0.5], 0.70),
    ]));
    run(&mut d, 1.0, [0.0; 2]);
    run(&mut d, 0.5, [1.0, 0.0]);
    // The hanging wheel's soft stop holds it with a small velocity into
    // the stop (see STOP_FREQUENCY), and the robot, resting on its body
    // beside the slot, creeps by about 2 µm/s with its castor turning
    // at 6 mrad/s (1.6 µm/s before the review's fixes), and rises and
    // tilts as the other wheel's suspension creeps in, by 5 µm/s and
    // 9e-5 rad/s. How fast it rises depends on the order in which the
    // solver meets the contacts: the roller's shoulder collider, even
    // with its contacts switched off, changes that order from the 19th
    // step on, and the rise from 1.1 to 5.2 µm/s. With the wheel on a
    // slot bottom instead nothing moves.
    check("one wheel hanging, its motor released", &mut d, 3e-5);
    // Stopped across a 10 mm step at 30°, the right wheel on the lower
    // floor beyond it.
    let mut d = Dynamics::new(&model, 0.70);
    let (sin, cos) = (30.0 * DEG).sin_cos();
    // The step's edge through (0, -0.08), turned by 30°; below it the
    // floor is 10 mm lower.
    let edge = Vector::new(0.0, -0.08, 0.0);
    let normal = Vector::new(sin, -cos, 0.0);
    let upper = edge - normal * 5.0;
    let lower = edge + normal * 5.0;
    d.set_floor(Some(&[
        Block { center: [upper.x, upper.y, -0.5], half: [5.0, 5.0, 0.5], yaw: 30.0 * DEG, friction: 0.70 },
        Block { center: [lower.x, lower.y, -0.51], half: [5.0, 5.0, 0.5], yaw: 30.0 * DEG, friction: 0.70 },
    ]));
    run(&mut d, 1.0, [0.0; 2]);
    let s = *d.state();
    println!("across the step: roll {:.2}°, pitch {:.2}°, loads {:.2} {:.2} castor {:.2} N", s.attitude[0] / DEG, s.attitude[1] / DEG, s.wheels[0].load, s.wheels[1].load, s.caster_load);
    assert!(s.attitude[0] > 1.0 * DEG, "{:?}", s.attitude);
    check("across a tilted step edge", &mut d, 1e-8);
}

#[test]
fn a_floor_ray_without_a_direction_sees_nothing() {
    let d = settled(0.70);
    assert_eq!(d.floor_ray([0.0, 0.0, 0.05], [0.0; 3], 0.1), None);
    assert_eq!(d.floor_ray([0.0, 0.0, 0.05], [f64::NAN, 0.0, -1.0], 0.1), None);
    let down = d.floor_ray([0.0, 0.0, 0.05], [0.0, 0.0, -2.0], 0.1).unwrap();
    assert!((down - 0.05).abs() < 1e-12, "{down}");
}

/// Drives over a floor and returns, per step, forward speed, yaw rate,
/// vertical speed and x of the axle.
fn trace_over(floor: &[Block], yaw: f64, duty: [f64; 2]) -> Vec<[f64; 4]> {
    let mut d = Dynamics::new(&s50(), 0.70);
    d.place(-0.2, 0.0, yaw);
    d.set_floor(Some(floor));
    run(&mut d, 0.5, [0.0; 2]);
    (0..1600)
        .map(|_| {
            d.step(duty);
            let s = d.state();
            [forward(s), s.angular_velocity[2], s.velocity[2], s.axle[0]]
        })
        .collect()
}

#[test]
fn seams_between_coplanar_floor_boxes_jolt_the_robot() {
    let one = |x0: f64, x1: f64| {
        block([(x0 + x1) / 2.0, 0.0, -0.05], [(x1 - x0) / 2.0, 5.0, 0.05], 0.70)
    };
    // One seam across the path, and a floor cut into 5 cm strips as a
    // cell-by-cell cover would give, against one box of the same kind.
    let whole = [one(-5.0, 5.0)];
    let seam = [one(-5.0, 0.3), one(0.3, 5.0)];
    let strips: Vec<Block> = (-100..100)
        .map(|i| one(i as f64 * 0.05, (i + 1) as f64 * 0.05))
        .collect();
    let mut worst: [f64; 3] = [0.0; 3];
    for (yaw, duty) in [(0.0, [0.5; 2]), (30.0 * DEG, [0.5; 2]), (0.0, [0.5, 0.3])] {
        let plain = trace_over(&whole, yaw, duty);
        for (name, floor) in [("seam", &seam[..]), ("strips", &strips[..])] {
            let cut = trace_over(floor, yaw, duty);
            let mut largest = [(0.0_f64, 0usize); 3];
            for (i, (a, b)) in plain.iter().zip(&cut).enumerate() {
                for k in 0..3 {
                    if (a[k] - b[k]).abs() > largest[k].0 {
                        largest[k] = ((a[k] - b[k]).abs(), i);
                    }
                }
            }
            let first = plain.iter().zip(&cut).position(|(a, b)| a != b);
            println!(
                "{name:6} heading {:3.0}° duty {duty:?}: first difference at step {first:?}; \
                 speed off by up to {:.2} mm/s (x {:.3}), yaw rate {:.3}°/s (x {:.3}), \
                 vertical speed {:.2} mm/s (x {:.3})",
                yaw / DEG,
                largest[0].0 * 1e3,
                plain[largest[0].1][3],
                largest[1].0 / DEG,
                plain[largest[1].1][3],
                largest[2].0 * 1e3,
                plain[largest[2].1][3],
            );
            for k in 0..3 {
                worst[k] = worst[k].max(largest[k].0);
            }
        }
    }
    // A wheel or the castor rolling onto the next box meets its top edge
    // before its top face: a ghost contact. This is why the engine keeps
    // the floor at z = 0 as one box wherever the scene allows it.
    println!("worst {worst:?}");
    assert!(worst[0] > 0.002 && worst[1] > 1.0 * DEG, "{worst:?}");
}

/// The chassis and wheel velocities come from the solver sample that
/// the joint speeds come from, the last one of the step.
#[test]
fn body_velocities_belong_to_the_end_of_the_step() {
    let model = s50();
    let drive = ["drive_left", "drive_right"]
        .map(|name| model.joints.iter().find(|j| j.name == name).unwrap().clone());
    // A wheel's spin relative to its hub is its joint speed, through a
    // hard impact at full duty.
    let mut d = settled(0.70);
    wall(&mut d);
    let (mut fresh, mut stale) = (0.0_f64, 0.0_f64);
    for _ in 0..1200 {
        d.step([1.0; 2]);
        for (i, joint) in drive.iter().enumerate() {
            let axis = d.frame().rotation * Vector::from(joint.axis);
            let speed = d.state().wheels[i].speed;
            let relative = d.velocities[joint.child].1 - d.velocities[joint.parent].1;
            fresh = fresh.max((relative.dot(axis) - speed).abs());
            let [wheel, hub] = [joint.child, joint.parent].map(|l| d.bodies[d.links[l]].angvel());
            stale = stale.max(((wheel - hub).dot(axis) - speed).abs());
        }
    }
    println!("wheel spin less joint speed: {fresh:.1e} rad/s (Rapier's body velocities: {stale:.2} rad/s)");
    assert!(fresh < 1e-9, "{fresh}");

    // With one substep Rapier moves every body by DT times the velocity
    // of its biased pass, which its unbiased pass then corrects a
    // little; a velocity a substep old would be off by the whole step's
    // change. The bumper bottoming out stops the chassis in one step;
    // off the centre of mass the turn within the step adds a little.
    let mut d = settled(0.70);
    d.params.num_solver_iterations = 1;
    wall(&mut d);
    let imu = [0.11, 0.0, 0.077];
    let (mut before, _) = d.point(imu);
    let (mut worst, mut jump) = (0.0_f64, 0.0_f64);
    let mut last = Vector::from(d.point(imu).1);
    for step in 0..1200 {
        d.step([1.0; 2]);
        let (at, velocity) = d.point(imu);
        let moved = (Vector::from(at) - Vector::from(before)) / DT;
        // The first step from rest runs without warm-started friction.
        if step > 0 {
            worst = worst.max((Vector::from(velocity) - moved).length());
            jump = jump.max((Vector::from(velocity) - last).length());
        }
        (before, last) = (at, Vector::from(velocity));
    }
    println!("IMU point velocity less its finite difference: up to {worst:.2e} m/s; largest change in a step {jump:.3} m/s");
    assert!(jump > 0.25, "{jump}");
    assert!(worst < 0.06 * jump, "{worst}");
}

fn schedule(step: usize) -> [f64; 2] {
    match step / 250 {
        0 => [0.0, 0.0],
        1 | 2 => [0.6, 0.6],
        3 => [0.6, -0.3],
        4 => [-0.5, -0.5],
        5 => [1.0, 0.2],
        _ => [0.3, 0.35],
    }
}

#[test]
fn two_runs_are_bit_identical() {
    let trace = || {
        let mut d = Dynamics::new(&s50(), 0.70);
        wall(&mut d);
        (0..2000)
            .map(|i| {
                d.step(schedule(i));
                bits(d.state())
            })
            .collect::<Vec<_>>()
    };
    let (a, b) = (trace(), trace());
    let first = a.iter().zip(&b).position(|(a, b)| a != b);
    assert_eq!(first, None, "runs diverge at step {first:?}");
}

#[test]
fn two_instances_side_by_side_are_bit_identical() {
    // Built in the same order, then stepped in turn.
    let build = || {
        let mut d = Dynamics::new(&s50(), 0.70);
        wall(&mut d);
        d
    };
    let (mut a, mut b) = (build(), build());
    for i in 0..2000 {
        a.step(schedule(i));
        b.step(schedule(i));
        assert_eq!(bits(a.state()), bits(b.state()), "step {i}");
    }
}

/// Every number of a state, bit for bit, NaN payloads included.
fn bits(s: &State) -> Vec<u64> {
    let mut out: Vec<u64> = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
        .iter()
        .flatten()
        .chain(&s.orientation)
        .chain(&s.suspension)
        .chain([&s.bumper, &s.swivel, &s.caster_load])
        .map(|v| v.to_bits())
        .collect();
    for w in &s.wheels {
        out.extend([w.angle, w.speed, w.load].map(f64::to_bits));
        out.push(u64::from(w.slipping));
    }
    for v in [s.bumper_contact, s.lds_cap] {
        out.push(v.map_or(u64::MAX, f64::to_bits));
        out.push(u64::from(v.is_some()));
    }
    out.push(u64::from(s.touching));
    out
}

/// How deep the robot's outline reaches into `blocks`, m: the shell's
/// circle, its front arc where the bumper has moved it, and the
/// chassis' body cylinder, each at its bottom and top rim as roll and
/// pitch carry them. Returns the shell's depth, the bearing of its
/// deepest point, and the body's depth.
fn outline_depth(d: &Dynamics, blocks: &[Block]) -> (f64, f64, f64) {
    let frame = d.frame();
    let bumper = d.state().bumper;
    let inside = |b: &Block, w: Vector| {
        let (s, c) = b.yaw.sin_cos();
        let (dx, dy) = (w.x - b.center[0], w.y - b.center[1]);
        let (lx, ly) = (c * dx + s * dy, -s * dx + c * dy);
        let (ex, ey) = (b.half[0] - lx.abs(), b.half[1] - ly.abs());
        if ex > 0.0 && ey > 0.0 { ex.min(ey) } else { 0.0 }
    };
    let (mut shell, mut at, mut body) = (0.0_f64, 0.0, 0.0_f64);
    for k in 0..360 {
        let b = k as f64 / 360.0 * TAU - PI;
        let (s, c) = b.sin_cos();
        let front = if b.abs() <= FRAC_PI_2 { bumper } else { 0.0 };
        // The shell spans 14 to 78 mm above the floor, the body 15 to
        // 80 mm.
        for (zs, zb) in [(0.014, 0.015), (0.078, 0.080)] {
            let w = frame.transform_point(Vector::new(front + 0.1765 * c, 0.1765 * s, zs));
            let q = frame.transform_point(Vector::new(-0.0045 + 0.172 * c, 0.172 * s, zb));
            for block in blocks {
                let e = inside(block, w);
                if e > shell {
                    (shell, at) = (e, b);
                }
                body = body.max(inside(block, q));
            }
        }
    }
    (shell, at, body)
}

#[test]
fn the_outline_stays_out_of_walls_beside_and_behind() {
    // Walls along the robot's right side, `gap` clear of the shell, and
    // across its path at x (face).
    let right = |gap: f64| block([0.0, -(0.1765 + gap + 0.05), 0.1], [2.0, 0.05, 0.1], 0.5);
    let across = |x: f64| block([x - 0.05, 0.0, 0.1], [0.05, 2.0, 0.1], 0.5);
    // Backing off and turning at random, 0.25 s per duty pair.
    let mut rng = 0x9E37_79B9_7F4A_7C15_u64;
    let mut unit = move || {
        rng ^= rng >> 12;
        rng ^= rng << 25;
        rng ^= rng >> 27;
        (rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 / (1u64 << 53) as f64
    };
    let random: Vec<([f64; 2], f64)> =
        (0..24).map(|_| ([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6], 0.25)).collect();
    // A wall face along map Y built by `scene::build` from cells: wall
    // and unknown space by turns, one and two cells thick, so the cover
    // cuts the face into boxes with seams along it; the map turned by
    // 0.6 rad against the world. And the same face as one box.
    let (w, h, cell) = (60usize, 80usize, 0.05);
    let mut grid = vec![b'.'; w * h];
    for j in 10..70 {
        grid[j * w + 40] = if j % 10 < 5 { b'#' } else { b'?' };
        if j % 20 < 10 {
            grid[j * w + 41] = b'#';
        }
    }
    let start = [1.6, 2.0, 0.6];
    let cells: Vec<Block> = crate::scene::grid_boxes::build(w, h, cell, &grid, None, Default::default())
        .unwrap()
        .to_world(start)
        .slabs
        .iter()
        .filter(|s| matches!(s.kind, crate::scene::grid_boxes::Kind::Wall | crate::scene::grid_boxes::Kind::Unknown))
        .map(|s| Block { center: s.center, half: s.half, yaw: s.yaw, friction: 0.5 })
        .collect();
    // Twelve boxes along the face, the frame round the plan beyond it.
    assert!(cells.len() >= 16, "{}", cells.len());
    let world = |[x, y]: [f64; 2]| {
        let (s, c) = start[2].sin_cos();
        let (dx, dy) = (x - start[0], y - start[1]);
        [c * dx + s * dy, -s * dx + c * dy]
    };
    let centre = world([40.5 * cell, 40.0 * cell]);
    let one = vec![Block { center: [centre[0], centre[1], 0.25], half: [cell / 2.0, 1.5, 0.25], yaw: -start[2], friction: 0.5 }];
    // Beside the face, 3 mm clear, heading along it 3° into it.
    let beside = world([2.0 - 0.1765 - 0.003, 1.2]);
    let rub = (beside, PI / 2.0 - 3.0 * DEG - start[2]);
    let along = vec![([0.5, 0.5], 3.0), ([-0.5, -0.5], 3.0)];

    type Case = (&'static str, ([f64; 2], f64), Vec<Block>, Vec<([f64; 2], f64)>);
    let cases: Vec<Case> = vec![
        ("pivot, wall 5 mm off the side", ([0.0; 2], 0.0), vec![right(0.005)], vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)]),
        ("pivot, wall 1 mm off the side", ([0.0; 2], 0.0), vec![right(0.001)], vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)]),
        ("backing straight into a wall", ([0.0; 2], 0.0), vec![across(-0.3)], vec![([-0.5, -0.5], 2.5)]),
        ("backing into a wall at 30°", ([0.0; 2], 30.0 * DEG), vec![across(-0.3)], vec![([-0.5, -0.5], 2.5)]),
        ("rubbing a wall forward at 5°", ([0.0; 2], -5.0 * DEG), vec![right(0.01)], vec![([0.5, 0.5], 2.5)]),
        ("rubbing a wall backward at 5°", ([0.0; 2], 5.0 * DEG), vec![right(0.01)], vec![([-0.5, -0.5], 2.5)]),
        ("arcs backing off a wall", ([0.0; 2], 0.0), vec![right(0.002)], vec![([-0.5, 0.0], 1.0), ([0.0, -0.5], 1.0), ([-0.5, -0.2], 1.0)]),
        (
            "random, convex corner behind",
            ([0.0; 2], 0.0),
            vec![
                block([-0.575, -0.205, 0.1], [0.4, 0.025, 0.1], 0.5),
                block([-0.2, -0.6, 0.1], [0.025, 0.37, 0.1], 0.5),
            ],
            random.clone(),
        ),
        ("random, concave corner behind", ([0.0; 2], 0.0), vec![across(-0.19), right(0.012)], random.clone()),
        ("random, wall 3 mm off the side", ([0.0; 2], 0.0), vec![right(0.003)], random.clone()),
        ("rubbing a face of grid cells", rub, cells.clone(), along.clone()),
        ("rubbing the same face as one box", rub, one.clone(), along.clone()),
    ];
    let mut traces = Vec::new();
    for (name, (at, yaw), blocks, schedule) in cases {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.place(at[0], at[1], yaw);
        for b in &blocks {
            d.add_box(*b);
        }
        run(&mut d, 0.5, [0.0; 2]);
        let (mut shell, mut bearing, mut body, mut touched, mut trace) = (0.0_f64, 0.0, 0.0_f64, 0, Vec::new());
        for (duty, seconds) in schedule {
            for _ in 0..(seconds * RATE) as usize {
                d.step(duty);
                let (e, b, q) = outline_depth(&d, &blocks);
                if e > shell {
                    (shell, bearing) = (e, b);
                }
                body = body.max(q);
                touched += usize::from(d.state().touching);
                trace.push(d.state().axle);
            }
        }
        println!(
            "{name:34} shell {:.3} mm deep at {:6.1}°, body {:.3} mm; touching {:4.2} of the time",
            shell * 1e3,
            bearing / DEG,
            body * 1e3,
            touched as f64 / trace.len() as f64
        );
        // A turn on the spot keeps the circle where it is: the pivots
        // need not touch the wall beside them.
        assert!(touched > 0 || name.starts_with("pivot"), "{name}: never touched");
        assert!(shell < 5e-4 && body < 5e-4, "{name}: shell {shell} body {body}");
        traces.push(trace);
    }
    // The seams of the cell cover leave the robot's path along the face
    // as it is along one box.
    let (cells, one) = (&traces[traces.len() - 2], &traces[traces.len() - 1]);
    let apart = cells.iter().zip(one).map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1])).fold(0.0, f64::max);
    println!("cell cover against one box: paths at most {:.3} mm apart", apart * 1e3);
    assert!(apart < 1e-3, "{apart}");
}

/// The host-independent part of the timing measurement below: the
/// schedule runs to the end and leaves a finite state.
#[test]
fn four_thousand_steps_leave_a_finite_state() {
    let mut d = Dynamics::new(&s50(), 0.70);
    for i in 0..4000 {
        d.step(schedule(i % 2000));
    }
    let s = d.state();
    let finite = [s.axle, s.origin, s.attitude, s.velocity, s.angular_velocity]
        .iter()
        .flatten()
        .chain(&s.orientation)
        .chain(&s.suspension)
        .chain([&s.bumper, &s.swivel, &s.caster_load])
        .chain(s.wheels.iter().flat_map(|w| [&w.angle, &w.speed, &w.load]))
        .all(|v| v.is_finite());
    assert!(finite, "{s:?}");
}

/// A wall-clock measurement, not a correctness test: it fails on a loaded
/// machine, so it only runs on request, alone on the processor:
/// `cargo test --release -- --ignored --nocapture four_thousand_steps_time`
#[test]
#[ignore = "wall-clock measurement; run with --ignored --nocapture"]
fn four_thousand_steps_time_measurement() {
    // The best of five runs: the first runs overlap the others.
    let mut times = Vec::new();
    for _ in 0..5 {
        let mut d = Dynamics::new(&s50(), 0.70);
        let start = std::time::Instant::now();
        for i in 0..4000 {
            d.step(schedule(i % 2000));
        }
        times.push(start.elapsed().as_secs_f64());
    }
    let best = times.iter().copied().fold(f64::MAX, f64::min);
    println!(
        "4000 steps in {times:.3?} s, best {:.1} µs per step",
        best * 1e6 / 4000.0
    );
    assert!(best < 0.5, "{times:?}");
}

const MODELS: [&str; sweepersim_robot_catalog::ROBOTS.len()] = {
    let mut all = [""; sweepersim_robot_catalog::ROBOTS.len()];
    let mut i = 0;
    while i < all.len() {
        all[i] = sweepersim_robot_catalog::ROBOTS[i].sdf;
        i += 1;
    }
    all
};

/// A closed box of a mesh layer, twelve triangles wound outwards, in a
/// frame turned by `yaw` about +Z through `c`: `u` along the turned X
/// axis, `v` along the turned Y axis.
fn mesh_box(rows: &mut Vec<[f64; 9]>, c: [f64; 2], yaw: f64, [u0, u1]: [f64; 2], [v0, v1]: [f64; 2], [z0, z1]: [f64; 2]) {
    let (s, k) = yaw.sin_cos();
    let at = |u: f64, v: f64, z: f64| [c[0] + u * k - v * s, c[1] + u * s + v * k, z];
    let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        for t in [[a, b, c], [a, c, d]] {
            rows.push([t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]]);
        }
    };
    quad(at(u1, v0, z0), at(u1, v1, z0), at(u1, v1, z1), at(u1, v0, z1));
    quad(at(u0, v0, z0), at(u0, v0, z1), at(u0, v1, z1), at(u0, v1, z0));
    quad(at(u0, v1, z0), at(u1, v1, z0), at(u1, v1, z1), at(u0, v1, z1));
    quad(at(u0, v0, z0), at(u0, v0, z1), at(u1, v0, z1), at(u1, v0, z0));
    quad(at(u0, v0, z1), at(u1, v0, z1), at(u1, v1, z1), at(u0, v1, z1));
    quad(at(u0, v0, z0), at(u0, v1, z0), at(u1, v1, z0), at(u1, v0, z0));
}

/// A mesh floor of boards 10 mm thick on a sub-floor, the top at z = 0:
/// one board, or two with a groove `gap` wide and 10 mm deep between
/// them, its near edge through `c` and its normal at `yaw`.
fn boards(c: [f64; 2], yaw: f64, gap: Option<f64>) -> crate::scene::mesh::MeshScene {
    let mut rows = Vec::new();
    mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.3, -0.01]);
    match gap {
        Some(gap) => {
            mesh_box(&mut rows, c, yaw, [-5.0, 0.0], [-5.0, 5.0], [-0.01, 0.0]);
            mesh_box(&mut rows, c, yaw, [gap, 5.0], [-5.0, 5.0], [-0.01, 0.0]);
        }
        None => mesh_box(&mut rows, c, yaw, [-5.0, 5.0], [-5.0, 5.0], [-0.01, 0.0]),
    }
    crate::scene::mesh::MeshScene::new(crate::scene::mesh::tests::patch(&rows), None, None)
}

/// Largest sideways force of the scene on the castor's parts in the
/// last step, N: contacts whose normal is more than about 45° off the
/// vertical.
fn castor_side_force(d: &Dynamics) -> f64 {
    d.caster_links
        .iter()
        .flat_map(|&link| (0..d.parts[link].len()).map(move |part| (link, part)))
        .flat_map(|(link, part)| d.manifolds(link, part))
        .filter(|m| m.normal.z < SUPPORT)
        .map(|m| m.points.iter().map(|p| p.2.max(0.0)).sum::<f64>() / DT)
        .fold(0.0, f64::max)
}

#[test]
fn a_roller_does_not_drop_into_a_groove_narrower_than_itself_running_nearly_along_it() {
    // Every model, driven straight at duty 0.5 with its heading 10° and
    // 5° off a 10 mm deep groove between two boards of a mesh floor,
    // the roller meeting the groove 0.1 m ahead of its start. A roller
    // of the model's width cannot enter a groove narrower than itself;
    // it rolls on both of its edges, no lower than its shoulders'
    // clearance, and crosses. A 20 µm tread alone dropped to the groove's
    // bottom, its walls held it and steered the robot along the groove.
    for text in MODELS {
        let model = Model::parse(text).unwrap();
        let axle = model.joints.iter().find(|j| j.name == "caster_axle").unwrap();
        let roller = axle.child;
        let width = match model.links[roller].collisions[0].shape {
            Shape::Cylinder { length, .. } => length,
            _ => panic!("{}: the roller is a cylinder", model.name),
        };
        let ahead = model.links[roller].pose[0];
        for gap in [0.0015, 0.005] {
            assert!(gap < width, "{} {width}", model.name);
            for angle in [80.0, 85.0] {
                let theta = angle * DEG;
                let (sn, cs) = theta.sin_cos();
                let edge = [ahead + 0.1, 0.0];
                let mut d = Dynamics::new(&model, 0.70);
                d.install_mesh(&boards(edge, theta, Some(gap)), Pose::IDENTITY, 0.5);
                run(&mut d, 0.3, [0.0; 2]);
                let centre = |d: &Dynamics| d.bodies[d.links[roller]].translation();
                let rest = centre(&d).z;
                let yaw = d.state().attitude[2];
                let swivel = d.state().swivel;
                let (mut drop, mut side, mut turned, mut across) = (0.0_f64, 0.0_f64, 0.0_f64, f64::MIN);
                for _ in 0..1600 {
                    d.step([0.5; 2]);
                    let c = centre(&d);
                    // Across the groove: from its near edge along its normal.
                    across = across.max((c.x - edge[0]) * cs + (c.y - edge[1]) * sn);
                    drop = drop.max(rest - c.z);
                    side = side.max(castor_side_force(&d));
                    turned = turned.max((d.state().swivel - swivel).abs());
                    if across > gap + 0.02 {
                        break;
                    }
                }
                let s = *d.state();
                println!(
                    "{:20} groove {:.1} mm at {angle}°: roller {:.1} mm past the far edge, dropped {:.3} mm, \
                     castor side force up to {side:.2} N, swivel by up to {:.1}°, heading {:+.2}°, pitch {:+.2}°",
                    model.name,
                    gap * 1e3,
                    (across - gap) * 1e3,
                    drop * 1e3,
                    turned / DEG,
                    (s.attitude[2] - yaw) / DEG,
                    s.attitude[1] / DEG
                );
                assert!(across > gap + 0.02, "{} {gap} {angle}: {across}", model.name);
                assert!(drop < 0.001, "{} {gap} {angle}: {drop}", model.name);
                // Nor do the groove's edges hold the roller sideways.
                assert!(side < 2.0, "{} {gap} {angle}: {side}", model.name);
            }
        }
    }
}

/// The IMU's gyroscope count, rad/s (`imu::bosch_raw`).
const GYRO_COUNT: f64 = 0.001_065_910_91;

/// Pivot, straight run and rest of `held_still`, as the default-floor
/// tests above measure them, on the default floor or on a mesh floor.
struct Flat {
    /// Yaw rate at the end of 3 s at duty ±0.4, rad/s; largest wander
    /// of the axle, m; castor swivel at the end, rad, and its rate over
    /// the last 0.5 s, rad/s.
    pivot: [f64; 4],
    /// 3 s at duty 0.5: speed, m/s; sideways drift per metre; heading
    /// change, rad.
    straight: [f64; 3],
    /// Largest roll, pitch and yaw rate over 2 s at rest, rad/s.
    rest: [f64; 3],
}

fn flat(model: &Model, mesh: Option<&crate::scene::mesh::MeshScene>) -> Flat {
    let fresh = || {
        let mut d = Dynamics::new(model, 0.70);
        if let Some(mesh) = mesh {
            d.install_mesh(mesh, Pose::IDENTITY, 0.5);
        }
        run(&mut d, 1.0, [0.0; 2]);
        d
    };
    let mut d = fresh();
    let start = *d.state();
    let mut wander: f64 = 0.0;
    let mut swivel = Vec::new();
    for _ in 0..1200 {
        d.step([-0.4, 0.4]);
        let s = d.state();
        wander = wander.max((s.axle[0] - start.axle[0]).hypot(s.axle[1] - start.axle[1]));
        swivel.push(s.swivel);
    }
    let s = *d.state();
    let pivot = [s.angular_velocity[2], wander, s.swivel, (swivel[1199] - swivel[999]) / (200.0 * DT)];
    let mut d = fresh();
    let start = *d.state();
    run(&mut d, 3.0, [0.5; 2]);
    let s = *d.state();
    let travel = s.axle[0] - start.axle[0];
    let straight = [forward(&s), (s.axle[1] - start.axle[1]) / travel, s.attitude[2] - start.attitude[2]];
    let mut d = fresh();
    run(&mut d, 1.0, [0.0; 2]);
    let mut rest = [0.0_f64; 3];
    for _ in 0..800 {
        d.step([0.0; 2]);
        for (p, w) in rest.iter_mut().zip(d.state().angular_velocity) {
            *p = p.max(w.abs());
        }
    }
    Flat { pivot, straight, rest }
}

#[test]
fn on_a_mesh_floor_the_robot_turns_runs_and_stands_as_on_the_default_floor() {
    // The default floor skips the shoulders' contact pairs (see Hooks);
    // a mesh floor keeps them, and they stay clear of its flat top. The
    // board's top face is two triangles whose shared edge runs 1.4 m from
    // the robot. Running over that edge at 45° the robot drifts by about
    // 2 mm/m, with or without the rollers' shoulders and the treads' side
    // contacts: the internal edge, not the rolling parts.
    let mesh = boards([0.0, 2.0], 0.0, None);
    let expected = (rim_speed(0.4) - rim_speed(-0.4)) / TRACK;
    let mut rows = Vec::new();
    for (name, floor) in [("default floor", None), ("mesh floor", Some(&mesh))] {
        let f = flat(&s50(), floor);
        println!(
            "{name:13}: pivot {:.4} rad/s (planar {expected:.4}), wander {:.2} mm, swivel {:.1}° turning at {:.1e} rad/s; \
             straight {:.4} m/s, drift {:.3} mm/m, heading {:+.4}°; at rest up to {:.1e} {:.1e} {:.1e} rad/s \
             ({:.3} {:.3} {:.3} gyroscope counts)",
            f.pivot[0],
            f.pivot[1] * 1e3,
            f.pivot[2] / DEG,
            f.pivot[3],
            f.straight[0],
            f.straight[1] * 1e3,
            f.straight[2] / DEG,
            f.rest[0],
            f.rest[1],
            f.rest[2],
            f.rest[0] / GYRO_COUNT,
            f.rest[1] / GYRO_COUNT,
            f.rest[2] / GYRO_COUNT,
        );
        assert!((f.pivot[0] - expected).abs() < 0.07 * expected, "{name}: {}", f.pivot[0]);
        assert!(f.pivot[1] < 0.005 && f.pivot[3].abs() < 0.01, "{name}: {:?}", f.pivot);
        assert!(f.straight[1].abs() < 0.002 && f.straight[2].abs() < 0.2 * DEG, "{name}: {:?}", f.straight);
        assert!(f.rest.iter().all(|w| *w < 1e-4), "{name}: {:?}", f.rest);
        rows.push(f);
    }
    // Within a few per cent of each other.
    let (a, b) = (&rows[0], &rows[1]);
    assert!((a.pivot[0] - b.pivot[0]).abs() < 0.02 * a.pivot[0], "{} {}", a.pivot[0], b.pivot[0]);
    assert!((a.straight[0] - b.straight[0]).abs() < 0.02 * a.straight[0], "{} {}", a.straight[0], b.straight[0]);
}
