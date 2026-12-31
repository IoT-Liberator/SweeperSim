// SPDX-License-Identifier: Apache-2.0
//! Walls, the bumper shell and the outline.

use super::*;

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
    assert!(
        -deepest <= 0.009 + 1e-4 && farthest < 0.0002,
        "{deepest} {farthest}"
    );
    // Head on: within the 10 mm centre band, both switches close.
    assert!(
        at_trigger.flatten().is_some_and(|y| y.abs() < 0.010),
        "{at_trigger:?}"
    );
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
        Some(gap) => d.add_box(block(
            [0.0, 0.1765 + gap + 0.05, 0.1],
            [2.0, 0.05, 0.1],
            0.5,
        )),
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
    assert!(
        contacts.is_empty(),
        "{:?}",
        &contacts[..contacts.len().min(5)]
    );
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
    assert!(
        shell[0] > pressed.bumper - 5e-5 && shell[1] < pressed.bumper + 5e-5,
        "{shell:?}"
    );
    assert!(fastest < 1e-4, "{fastest}");
    assert!(s.bumper_contact.is_some_and(|y| y.abs() < 0.01), "{s:?}");
    assert!(
        (s.origin[0] - 0.1765 - back - 0.001).abs() < 5e-5,
        "{:?}",
        s.origin
    );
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
        println!(
            "pushed with {push} N: shell {:.4} mm in (spring line {:.4} mm)",
            -s.bumper * 1e3,
            expected * 1e3
        );
        assert!(
            (-s.bumper - expected).abs() <= PRELOAD_RAMP + 2e-6,
            "{}",
            s.bumper
        );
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
        d.add_box(block(
            [0.1765 * cos + 0.03, side * 0.1765 * sin, 0.1],
            [0.01, 0.01, 0.1],
            0.5,
        ));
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
    // The wheels stay driven and the robot creeps: a turn of a few
    // hundredths of a degree lifts the shell off one post, which way and
    // when hangs on the last bits of the floats (unoptimised builds do). The
    // shell stays in, against a post.
    assert!(
        -s.bumper > 0.0045 && s.bumper_contact.is_some() && s.attitude[2].abs() < 0.2 * DEG,
        "{s:?}"
    );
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
        if ex > 0.0 && ey > 0.0 {
            ex.min(ey)
        } else {
            0.0
        }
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
    let random: Vec<([f64; 2], f64)> = (0..24)
        .map(|_| ([unit() * 1.2 - 0.6, unit() * 1.2 - 0.6], 0.25))
        .collect();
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
    let cells: Vec<Block> =
        crate::scene::grid_boxes::build(w, h, cell, &grid, None, Default::default())
            .unwrap()
            .to_world(start)
            .slabs
            .iter()
            .filter(|s| {
                matches!(
                    s.kind,
                    crate::scene::grid_boxes::Kind::Wall | crate::scene::grid_boxes::Kind::Unknown
                )
            })
            .map(|s| Block {
                center: s.center,
                half: s.half,
                yaw: s.yaw,
                friction: 0.5,
            })
            .collect();
    // Twelve boxes along the face, the frame round the plan beyond it.
    assert!(cells.len() >= 16, "{}", cells.len());
    let world = |[x, y]: [f64; 2]| {
        let (s, c) = start[2].sin_cos();
        let (dx, dy) = (x - start[0], y - start[1]);
        [c * dx + s * dy, -s * dx + c * dy]
    };
    let centre = world([40.5 * cell, 40.0 * cell]);
    let one = vec![Block {
        center: [centre[0], centre[1], 0.25],
        half: [cell / 2.0, 1.5, 0.25],
        yaw: -start[2],
        friction: 0.5,
    }];
    // Beside the face, 3 mm clear, heading along it 3° into it.
    let beside = world([2.0 - 0.1765 - 0.003, 1.2]);
    let rub = (beside, PI / 2.0 - 3.0 * DEG - start[2]);
    let along = vec![([0.5, 0.5], 3.0), ([-0.5, -0.5], 3.0)];

    type Case = (
        &'static str,
        ([f64; 2], f64),
        Vec<Block>,
        Vec<([f64; 2], f64)>,
    );
    let cases: Vec<Case> = vec![
        (
            "pivot, wall 5 mm off the side",
            ([0.0; 2], 0.0),
            vec![right(0.005)],
            vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)],
        ),
        (
            "pivot, wall 1 mm off the side",
            ([0.0; 2], 0.0),
            vec![right(0.001)],
            vec![([0.5, -0.5], 1.0), ([-0.5, 0.5], 1.0)],
        ),
        (
            "backing straight into a wall",
            ([0.0; 2], 0.0),
            vec![across(-0.3)],
            vec![([-0.5, -0.5], 2.5)],
        ),
        (
            "backing into a wall at 30°",
            ([0.0; 2], 30.0 * DEG),
            vec![across(-0.3)],
            vec![([-0.5, -0.5], 2.5)],
        ),
        (
            "rubbing a wall forward at 5°",
            ([0.0; 2], -5.0 * DEG),
            vec![right(0.01)],
            vec![([0.5, 0.5], 2.5)],
        ),
        (
            "rubbing a wall backward at 5°",
            ([0.0; 2], 5.0 * DEG),
            vec![right(0.01)],
            vec![([-0.5, -0.5], 2.5)],
        ),
        (
            "arcs backing off a wall",
            ([0.0; 2], 0.0),
            vec![right(0.002)],
            vec![([-0.5, 0.0], 1.0), ([0.0, -0.5], 1.0), ([-0.5, -0.2], 1.0)],
        ),
        (
            "random, convex corner behind",
            ([0.0; 2], 0.0),
            vec![
                block([-0.575, -0.205, 0.1], [0.4, 0.025, 0.1], 0.5),
                block([-0.2, -0.6, 0.1], [0.025, 0.37, 0.1], 0.5),
            ],
            random.clone(),
        ),
        (
            "random, concave corner behind",
            ([0.0; 2], 0.0),
            vec![across(-0.19), right(0.012)],
            random.clone(),
        ),
        (
            "random, wall 3 mm off the side",
            ([0.0; 2], 0.0),
            vec![right(0.003)],
            random.clone(),
        ),
        (
            "rubbing a face of grid cells",
            rub,
            cells.clone(),
            along.clone(),
        ),
        (
            "rubbing the same face as one box",
            rub,
            one.clone(),
            along.clone(),
        ),
    ];
    let mut traces = Vec::new();
    for (name, (at, yaw), blocks, schedule) in cases {
        let mut d = Dynamics::new(&s50(), 0.70);
        d.place(at[0], at[1], yaw);
        for b in &blocks {
            d.add_box(*b);
        }
        run(&mut d, 0.5, [0.0; 2]);
        let (mut shell, mut bearing, mut body, mut touched, mut trace) =
            (0.0_f64, 0.0, 0.0_f64, 0, Vec::new());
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
        assert!(
            touched > 0 || name.starts_with("pivot"),
            "{name}: never touched"
        );
        assert!(
            shell < 5e-4 && body < 5e-4,
            "{name}: shell {shell} body {body}"
        );
        traces.push(trace);
    }
    // The seams of the cell cover leave the robot's path along the face
    // as it is along one box.
    let (cells, one) = (&traces[traces.len() - 2], &traces[traces.len() - 1]);
    let apart = cells
        .iter()
        .zip(one)
        .map(|(a, b)| (a[0] - b[0]).hypot(a[1] - b[1]))
        .fold(0.0, f64::max);
    println!(
        "cell cover against one box: paths at most {:.3} mm apart",
        apart * 1e3
    );
    assert!(apart < 1e-3, "{apart}");
}
