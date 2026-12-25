// SPDX-License-Identifier: Apache-2.0
// The mechanical engine alone in a scene (`Run`, also driven by the default
// scene's tests), and what a bath mat does to it: a child module `mats` of
// `physics::tests`.
// Some of these tests run on macOS only; what they use is unused elsewhere.
#![cfg_attr(not(target_os = "macos"), allow(dead_code, unused_imports))]
use super::*;

/// The mechanical engine alone in a scene, without the sensors: the same
/// bodies and floor the worker builds, a fraction of its cost.
pub(super) struct Run {
    pub(super) dynamics: crate::physics::dynamics::Dynamics,
    fit: Fit,
    integ: [f64; 2],
}

impl Run {
    pub(super) fn new(spec: &crate::library_runner::engine::SceneSpec, ground: &Arc<Ground>, pose: [f64; 3]) -> Self {
        let scan = lidar::Lidar::new(spec.width, spec.height, spec.cell, &spec.grid, pose, 0, [0.0; 3])
            .unwrap()
            .attach_ground(Some(ground.clone()))
            .unwrap();
        let (mesh, map_to_world) = scan.mesh_frame().expect("a mesh scene");
        let mut run = Self::on(&mesh, map_to_world, scan.relief(), &scan.region_friction());
        run.settle();
        run
    }

    /// The robot with its axle on the world origin, heading along +X, on
    /// `mesh`.
    fn on(
        mesh: &MeshScene,
        map_to_world: rapier3d_f64::prelude::Pose,
        relief: Option<Arc<Surface>>,
        regions: &[(u32, f64)],
    ) -> Self {
        let model = &description::s50().model;
        let fit = Fit::new(model);
        let mut dynamics = crate::physics::dynamics::Dynamics::new(model, fit.floor_friction);
        for _ in 0..SETTLE {
            dynamics.step([0.0; 2]);
        }
        let (axle, origin) = (dynamics.state().axle, dynamics.state().origin);
        dynamics.place(origin[0] - axle[0], origin[1] - axle[1], 0.0);
        dynamics.set_surface(relief);
        dynamics.install_mesh(mesh, map_to_world, WALL_FRICTION);
        dynamics.set_floor_regions(regions);
        Self { dynamics, fit, integ: [0.0; 2] }
    }

    fn settle(&mut self) {
        for _ in 0..200 {
            self.dynamics.step([0.0; 2]);
        }
    }

    fn rim(&self) -> [f64; 2] {
        let s = self.dynamics.state();
        [0, 1].map(|i| s.wheels[i].speed * self.fit.wheel[i])
    }

    /// The axle's map pose.
    pub(super) fn pose(&self, start: [f64; 3]) -> [f64; 3] {
        let s = self.dynamics.state();
        let (sn, cs) = start[2].sin_cos();
        let [u, b, _] = s.axle;
        [start[0] + cs * u - sn * b, start[1] + sn * u + cs * b, start[2] + s.attitude[2]]
    }

    /// The PI drive of the test rig on both rim speeds.
    pub(super) fn drive(&mut self, seconds: f64, left: f64, right: f64) {
        let target = [left, right];
        for _ in 0..(seconds / crate::physics::dynamics::DT).round() as u64 {
            let rim = self.rim();
            let mut duty = [0.0; 2];
            for i in 0..2 {
                let err = target[i] - rim[i];
                self.integ[i] = (self.integ[i] + 0.03 * err).clamp(-1.0, 1.0);
                duty[i] = (self.integ[i] + 0.8 * err).clamp(-1.0, 1.0);
            }
            self.dynamics.step(duty);
        }
    }
}

/// The top and the four sides of a box, wound outwards, as floor triangles.
fn slab([x0, x1]: [f64; 2], [y0, y1]: [f64; 2], [z0, z1]: [f64; 2]) -> Vec<[f64; 9]> {
    let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        [[a, b, c], [a, c, d]].map(|t| [t[0][0], t[0][1], t[0][2], t[1][0], t[1][1], t[1][2], t[2][0], t[2][1], t[2][2]])
    };
    [
        quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]),
        quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]),
        quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]),
        quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]),
        quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]),
    ]
    .concat()
}

/// Drives at 0.2 m/s for 4 s into a slab of floor whose near edge is 2.5 cm
/// ahead of the castor. Returns the distance covered and whether the bumper
/// shell was ever pushed.
fn into_slab(z: [f64; 2]) -> (f64, bool) {
    let mut floor = vec![[-2., -2., 0., 2., -2., 0., 2., 2., 0.], [-2., -2., 0., 2., 2., 0., -2., 2., 0.]];
    floor.extend(slab([0.17, 1.5], [-1., 1.], z));
    let mesh = MeshScene::new(patch(&floor), None, None);
    let mut run = Run::on(&mesh, rapier3d_f64::prelude::Pose::IDENTITY, None, &[]);
    run.settle();
    let mut pressed = false;
    for _ in 0..40 {
        run.drive(0.1, 0.2, 0.2);
        pressed |= run.dynamics.state().bumper < -0.001;
    }
    (run.dynamics.state().axle[0], pressed)
}

/// A bath mat modelled level over a floor that falls away to a drain stands
/// 13 mm above it: higher than the castor roller's axle, under the bumper
/// shell. The robot is held and nothing tells its firmware. The same 8 mm
/// mat lying on the floor is driven over.
#[test]
fn a_mat_floating_over_the_floor_holds_the_castor_unseen() {
    let (held, pressed) = into_slab([0.005, 0.013]);
    assert!(held < 0.06 && !pressed, "floating mat: {held} m, bumper {pressed}");
    let (crossed, _) = into_slab([-0.001, 0.008]);
    assert!(crossed > 0.5, "seated mat: {crossed} m");
}

/// Across the bath mat of the default scene: west along its near edge, a
/// quarter turn right onto it, forward. A scene whose mat stands proud of
/// the floor holds the robot here.
#[cfg(target_os = "macos")]
#[test]
fn the_default_scene_bath_mat_is_crossed() {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenes/default/house.json");
    let command = crate::scene::json::scene_file(&path).unwrap();
    let spec = crate::library_runner::engine::SceneSpec::parse(&command).unwrap();
    let ground = Ground::load_for(&spec.ground, spec.width, spec.height, spec.cell, &spec.grid, spec.start, description::s50())
        .unwrap()
        .expect("a scene with ground");
    let start = [1.6953, 11.5049, 3.162];
    let mut run = Run::new(&spec, &ground, start);
    for (seconds, left, right) in [(1.0, 0.27, 0.27), (1.15, 0.19, -0.19), (4.0, 0.2, 0.2)] {
        run.drive(seconds, left, right);
    }
    let [x, y, _] = run.pose(start);
    assert!(y > 11.75, "held at the mat's edge: x {x:.3} y {y:.3}");
}
