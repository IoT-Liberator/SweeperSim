// SPDX-License-Identifier: Apache-2.0
//! A robot on a flat floor made of long boxes, as beyond the ends of a stair
//! edge: nothing there may lift it or give it energy.
use super::*;

const FRICTION: f64 = 0.68;
/// Highest the model origin rises when the robot tips forward or back as its
/// motors reverse at up to half duty, with a margin: 4 mm was the most seen.
const TIPPING: f64 = 0.005;

fn robots() -> [Model; 4] {
    [
        S50,
        include_str!("../../../../../../robots/s6-pure/robot.sdf"),
        include_str!("../../../../../../robots/mjstg1/robot.sdf"),
        include_str!("../../../../../../robots/k10-plus/robot.sdf"),
    ]
    .map(|text| Model::parse(text).unwrap())
}

/// The floor beyond an end of a stair edge, laid as
/// `scene::grid_boxes::open_floor` lays it: a strip of the pit's depth between
/// two half planes, seams at y = 0 and y = -0.3.
fn floor() -> [Block; 3] {
    [
        block([0.0, 250.0, -0.05], [500.0, 250.0, 0.05], FRICTION),
        block([0.0, -250.15, -0.05], [500.0, 249.85, 0.05], FRICTION),
        block([240.0, -0.15, -0.05], [250.0, 0.15, 0.05], FRICTION),
    ]
}

/// Energy of motion, height and springs, J.
fn energy(d: &Dynamics, model: &Model) -> f64 {
    let height: f64 = d
        .links
        .iter()
        .map(|&link| d.bodies[link].mass() * GRAVITY * d.bodies[link].translation().z)
        .sum();
    let joints: f64 = model
        .joints
        .iter()
        .map(|joint| {
            let id = d
                .multibody_joints
                .rigid_body_link(d.links[joint.child])
                .unwrap();
            let multibody = d.multibody_joints.get_multibody(id.multibody).unwrap();
            let link = multibody.link(id.id).unwrap();
            let position = link.joint().coords()[free_axis(joint.kind) as usize];
            let speed = multibody.joint_velocity(link)[0];
            0.5 * joint.rotor_inertia * speed.powi(2)
                + 0.5 * joint.spring_stiffness * (position - joint.spring_reference).powi(2)
        })
        .sum();
    kinetic(d, model) + height + joints
}

/// The most the motors can have given in a step from `before` to the present
/// wheel speeds, J.
fn motor_work(d: &Dynamics, duty: [f64; 2], before: [f64; 2]) -> f64 {
    (0..2)
        .map(|i| {
            let wheel = &d.wheels[i];
            let given = |speed: f64| (duty[i] * wheel.stall - wheel.damping * speed) * speed * DT;
            given(before[i])
                .max(given(d.state().wheels[i].speed))
                .max(0.0)
        })
        .sum()
}

#[test]
fn a_shoulder_clear_of_a_long_box_is_not_deep_inside_it() {
    // A pair, bit for bit, that lifted a K10+ in `crates/engine/tests/fixtures/room.json`: its right
    // wheel stands across the box's edge, 0.3 mm above the top, and came out
    // more than 13 cm deep. The iteration starts from the last step's normal.
    let shoulder = Cylinder::new(0.01, 0.0295);
    let floor = Cuboid::new(Vector::new(500.0, 249.85, 0.05));
    let pose = Pose::from_parts(
        Vector::new(-33.74205617311878, -247.54832243680374, -3.759841627954354),
        Rotation::from_xyzw(
            -0.07103588455823684,
            -0.9956329645293702,
            -0.0037698515798305667,
            -0.060454042592800086,
        ),
    );
    let mut manifold = query::ContactManifold::new();
    manifold.local_n1 = Vector::new(
        -0.17695592445621136,
        -0.6799549812807656,
        0.7115812140798274,
    );
    let mut manifolds = vec![manifold];
    RobotContacts
        .chain(DefaultQueryDispatcher)
        .contact_manifolds(&pose, &shoulder, &floor, 0.02, &mut manifolds, &mut None)
        .unwrap();
    for point in manifolds
        .iter()
        .flat_map(|m: &query::ContactManifold<ContactManifoldData, ContactData>| &m.points)
    {
        assert!(point.dist > -0.001, "{} m deep", -point.dist);
    }
}

#[test]
fn a_seam_does_not_throw_a_robot_driven_steadily() {
    // One seam and constant duties, each of which threw its robot 6 to
    // 75 cm up within 2 s.
    let cases = [
        (0.18, 4.2, [0.4, -0.1]),
        (-0.07, 2.7, [0.0, 0.6]),
        (0.15, 4.9, [0.2, -0.4]),
        (-0.13, 1.4, [0.5, 0.5]),
    ];
    let mut thrown = Vec::new();
    for (model, (y, yaw, duty)) in robots().into_iter().zip(cases) {
        let mut d = Dynamics::new(&model, FRICTION);
        d.place(0.0, y, yaw);
        d.set_floor(Some(&[
            block([0.0, 250.0, -0.05], [500.0, 250.0, 0.05], FRICTION),
            block([0.0, -250.0, -0.05], [500.0, 250.0, 0.05], FRICTION),
        ]));
        let highest = (0..800)
            .map(|_| {
                d.step(duty);
                d.height()
            })
            .fold(0.0, f64::max);
        println!("{}: up to {:.1} mm", model.name, highest * 1e3);
        if highest > TIPPING {
            thrown.push(model.name);
        }
    }
    assert!(thrown.is_empty(), "{thrown:?}");
}

#[test]
fn on_a_flat_floor_no_robot_rises_or_gains_more_than_its_motors_give() {
    let drive = |model: &Model, run_number: u64| {
        // A repeatable sequence (Knuth's 64-bit linear congruential one).
        let mut state = run_number;
        let mut between = |low: f64, high: f64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            low + (high - low) * (state >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut d = Dynamics::new(model, FRICTION);
        between(0.0, 1.0);
        d.place(between(-0.2, 0.2), between(-0.45, 0.15), between(0.0, TAU));
        d.set_floor(Some(&floor()));
        run(&mut d, 0.5, [0.0; 2]);
        let (mut highest, mut gained) = (0.0_f64, 0.0_f64);
        let mut before = energy(&d, model);
        for _ in 0..20 {
            let duty = [between(-0.5, 0.5), between(-0.5, 0.5)];
            for _ in 0..between(40.0, 360.0) as usize {
                let speeds = d.state().wheels.map(|wheel| wheel.speed);
                d.step(duty);
                let after = energy(&d, model);
                gained = gained.max(after - before - motor_work(&d, duty, speeds));
                highest = highest.max(d.height());
                before = after;
            }
        }
        (highest, gained)
    };
    let mut wrong = Vec::new();
    std::thread::scope(|scope| {
        let drive = &drive;
        let runs: Vec<_> = robots()
            .into_iter()
            // In these runs every robot meets a seam where a wrong contact shows:
            // some are thrown up, others only gain energy.
            .map(|model| {
                scope.spawn(move || {
                    let runs: Vec<_> = (18..27).map(|number| drive(&model, number)).collect();
                    (model.name, runs)
                })
            })
            .collect();
        for robot in runs {
            let (name, runs) = robot.join().unwrap();
            let highest = runs.iter().map(|run| run.0).fold(0.0, f64::max);
            let gained = runs.iter().map(|run| run.1).fold(0.0, f64::max);
            println!(
                "{name}: up to {:.1} mm, {:.3} mJ in a step beyond the motors' work",
                highest * 1e3,
                gained * 1e3
            );
            // Contacts and springs settle by less than 0.2 mJ in a step.
            if highest > TIPPING || gained > 0.001 {
                wrong.push(name);
            }
        }
    });
    assert!(wrong.is_empty(), "{wrong:?}");
}
