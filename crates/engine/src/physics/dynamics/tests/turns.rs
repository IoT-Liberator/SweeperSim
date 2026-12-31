// SPDX-License-Identifier: Apache-2.0
//! How far the robots turn for the way their wheels roll.

use super::*;

/// The angle turned over the angle that the difference of the wheels' ways
/// says with `track` between them. A wheel's way for each radian is what a
/// straight run gives, as a way per encoder pulse is measured.
fn turned_over_wheels(model: &Model, track: f64, duty: [f64; 2]) -> f64 {
    let drive = |duty| {
        let mut d = Dynamics::new(model, 0.68);
        run(&mut d, 1.0, [0.0; 2]);
        // Up to speed, the castor swung into line.
        run(&mut d, 2.0, duty);
        let from = *d.state();
        run(&mut d, 3.0, duty);
        (from, *d.state())
    };
    let wheels = |a: &State, b: &State| [0, 1].map(|i| b.wheels[i].angle - a.wheels[i].angle);
    let (a, b) = drive([0.5; 2]);
    let way = (b.axle[0] - a.axle[0]) / (wheels(&a, &b).iter().sum::<f64>() / 2.0);
    let (a, b) = drive(duty);
    let [left, right] = wheels(&a, &b);
    (b.attitude[2] - a.attitude[2]) / ((right - left) * way / track)
}

/// Turns on the spot, a tight arc and a wide one.
const TURNS: [[f64; 2]; 3] = [[-0.45, 0.45], [0.2, 0.6], [0.45, 0.6]];

/// A K10+ turns 0.944 of what its wheels' ways and the 137.5 mm between the
/// middles of its tyres say (the gyro in three of its cleanings), an S50
/// 0.982 with 239 mm (two cleanings): its tyres bear outward of their
/// middles.
#[test]
fn the_robots_turn_as_far_as_the_real_ones() {
    let k10_plus = Model::parse(include_str!("../../../../../../robots/k10-plus/robot.sdf"));
    for (model, track, real) in [(k10_plus.unwrap(), 0.1375, 0.944), (s50(), 0.239, 0.982)] {
        for duty in TURNS {
            let ratio = turned_over_wheels(&model, track, duty);
            println!("{} {duty:?}: {ratio:.4}", model.name);
            assert!((ratio - real).abs() < 0.008, "{duty:?}: {ratio}");
        }
    }
}
