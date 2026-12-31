// SPDX-License-Identifier: Apache-2.0
use super::*;
use roxmltree::Document;

fn optics(base: Pose) -> (Beacon, Receivers) {
    let rx = Document::parse(include_str!("../../../../../robots/s50/robot.sdf")).unwrap();
    let tx = Document::parse(include_str!("../../../../../robots/s50/dock.sdf")).unwrap();
    (
        Beacon::parse(
            tx.root_element().first_element_child().unwrap(),
            base,
            crate::description::s50().shell_x,
        )
        .unwrap(),
        Receivers::parse(rx.root_element().first_element_child().unwrap()).unwrap(),
    )
}

fn grid(wall: bool) -> Lidar {
    let cells = (0..10000)
        .map(|i| if wall && i % 100 == 16 { '#' } else { '.' })
        .collect::<String>();
    Lidar::new(100, 100, 0.05, &cells, [0.5, 2.5, 0.], 0, [0.; 3]).unwrap()
}

#[test]
fn shield_and_side_sectors_in_the_dock_frame() {
    let scene = grid(false);
    let (tx, rx) = optics(Pose::IDENTITY);
    let sample = |x, y| {
        tx.visible(
            0,
            &rx,
            &Body {
                pose: [x, y, PI],
                ..Body::default()
            },
            &scene,
        )
    };
    for x in [0.232, 0.35, 0.60] {
        assert_eq!(sample(x, 0.), [1, 3, 2]);
    }
    // A 15 mm lateral miss exceeds pad tolerance. Give a side cue
    // while there is still room to steer into the final approach.
    assert_eq!(sample(0.35, -0.015), [1, 1, 3]);
    assert_eq!(sample(0.35, 0.015), [3, 2, 2]);
    assert_eq!(sample(0.60, -0.05), [1, 1, 1]);
    assert_eq!(sample(0.60, 0.05), [2, 2, 2]);
    assert_eq!(sample(0.60, -0.2), [4, 4, 4]);
    assert_eq!(sample(0.60, 0.2), [8, 8, 8]);
    let (tx, rx) = optics(Pose::from_parts(
        Vector::new(1., 1., 0.),
        Rotation::from_rotation_z(PI / 2.),
    ));
    assert_eq!(
        tx.visible(
            0,
            &rx,
            &Body {
                pose: [1., 1.6, -PI / 2.],
                ..Body::default()
            },
            &scene
        ),
        [1, 3, 2]
    );
}

#[test]
fn both_front_eyes_keep_their_sector_across_small_seated_offsets() {
    let scene = grid(false);
    let (tx, rx) = optics(Pose::IDENTITY);
    let dock = crate::dock::Dock::load(&crate::dock::fixture([0.; 3]), Pose::IDENTITY)
        .unwrap()
        .unwrap();
    // Nominal alignment and 8 mm of bumper travel, on either side.
    for x in [0.232, 0.224] {
        for y in [-0.009, 0.009] {
            let body = Body {
                pose: [x, y, PI],
                ..Body::default()
            };
            assert!(dock.seated(&body));
            let [left, _, right] = tx.visible(0, &rx, &body, &scene);
            assert_eq!([left, right], [1, 2], "x={x}, y={y}");
        }
    }
}

#[test]
fn occlusion_bearing_distance_and_height_are_independent() {
    let (tx, rx) = optics(Pose::IDENTITY);
    let clear = grid(false);
    let body = Body {
        pose: [0.6, 0., PI],
        ..Body::default()
    };
    assert_eq!(tx.visible(0, &rx, &body, &clear), [1, 3, 2]);
    assert_eq!(tx.visible(0, &rx, &body, &grid(true)), [0; 3]);
    assert_eq!(tx.visible(0, &rx, &Body { z: 0.6, ..body }, &clear), [0; 3]);
    for (x, yaw, masks) in [
        (0.6, 0., [0, 3, 0]),
        (-0.3, 0., [0; 3]),
        (2., PI, [1, 0, 2]),
        (4., PI, [0; 3]),
    ] {
        assert_eq!(
            tx.visible(
                0,
                &rx,
                &Body {
                    pose: [x, 0., yaw],
                    ..body
                },
                &clear
            ),
            masks
        );
    }
}
