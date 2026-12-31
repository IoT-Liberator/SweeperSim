// SPDX-License-Identifier: Apache-2.0
//! Meshes that break a rule of `robots/README.md`, in a folder of the user's
//! own: each costs its files, not the robot, and the reason names the file.

use std::path::{Path, PathBuf};
use sweepersim_engine::view::{robot_model, RobotModel};

fn repository() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The S50's description with the box robot's mesh as `robot/` and as `dock/`.
struct Folder(PathBuf);

impl Folder {
    fn new(name: &str) -> Self {
        let folder =
            std::env::temp_dir().join(format!("sweepersim-mesh-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&folder);
        for mesh in ["robot", "dock"] {
            std::fs::create_dir_all(folder.join(mesh)).unwrap();
            for file in ["scene.json", "mesh.bin"] {
                std::fs::copy(
                    repository().join("examples/box-robot/robot").join(file),
                    folder.join(mesh).join(file),
                )
                .unwrap();
            }
        }
        std::fs::copy(
            repository().join("robots/s50/robot.sdf"),
            folder.join("robot.sdf"),
        )
        .unwrap();
        Self(folder)
    }

    fn model(&self) -> RobotModel {
        robot_model(&self.0.join("robot.sdf"), None).unwrap()
    }

    fn replace(&self, file: &str, sound: &str, wrong: &str) {
        let path = self.0.join(file);
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains(sound), "{sound}");
        std::fs::write(path, text.replacen(sound, wrong, 1)).unwrap();
    }

    /// The first texture-less material gets the texture `name`.
    fn texture(&self, name: &str) {
        self.replace(
            "robot/scene.json",
            "\"texture\": null",
            &format!("\"texture\": \"{name}\""),
        );
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// A PNG of one colour, or only its header where `rows` is false.
fn png(path: &Path, width: u32, height: u32, rows: bool) {
    let mut encoder = png::Encoder::new(std::fs::File::create(path).unwrap(), width, height);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().unwrap();
    if rows {
        writer
            .write_image_data(&vec![255; (width * height * 4) as usize])
            .unwrap();
    }
}

#[test]
fn a_sound_mesh_is_drawn_from_its_files() {
    let folder = Folder::new("sound");
    png(&folder.0.join("robot/diffuse-0.png"), 8, 4, true);
    folder.texture("diffuse-0.png");
    let model = folder.model();
    assert_eq!(model.fault, None);
    assert_eq!(model.robot.manifest.parts.len(), 4);
    assert_eq!(
        model.robot.textures["diffuse-0.png"].pixels.len(),
        8 * 4 * 4
    );
    assert!(model.station.is_some());
    // The largest texture, shown by two materials, is within both limits.
    let folder = Folder::new("largest");
    png(&folder.0.join("robot/big.png"), 4096, 4096, true);
    folder.texture("big.png");
    folder.texture("big.png");
    assert_eq!(folder.model().fault, None);
}

#[test]
fn a_part_of_a_removable_part_is_drawn_only_while_that_is_on_or_off() {
    for (key, on, off) in [("with", true, false), ("without", false, true)] {
        let folder = Folder::new(key);
        folder.replace(
            "robot/scene.json",
            "\"bone\": \"Bumper\"",
            &format!("\"bone\": \"Bumper\", \"{key}\": \"bin\""),
        );
        let model = folder.model();
        assert_eq!(
            (model.fault, model.fitted_at_start),
            (None, [true, false, false])
        );
        let bumper = model
            .robot
            .manifest
            .parts
            .iter()
            .find(|p| p.bone == "Bumper")
            .unwrap();
        assert_eq!(
            [true, false].map(|bin| bumper.drawn([bin, false, false])),
            [on, off],
            "{key}"
        );
        let case = model
            .robot
            .manifest
            .parts
            .iter()
            .find(|p| p.bone == "Case")
            .unwrap();
        assert!(case.drawn([false; 3]));
    }
}

#[test]
fn a_broken_robot_mesh_is_replaced_by_the_collision_shapes_and_named() {
    type Break = fn(&Folder);
    let manifest: [(&str, &str, &str); 20] = [
        (
            "unknown-key",
            "\"version\": 1,",
            "\"version\": 1, \"scale\": 2,",
        ),
        ("version", "\"version\": 1,", "\"version\": 2,"),
        ("other-robot", "\"id\": 1,", "\"id\": 7,"),
        (
            "counts",
            "\"vertexCount\": 96,",
            "\"vertexCount\": 5000001,",
        ),
        ("bone", "\"bone\": \"Bumper\"", "\"bone\": \"Tail\""),
        ("pivot", "\"Left\": [", "\"Fork\": ["),
        ("short-pivot", "\"Case\": [0, 0, 0]", "\"Case\": [0]"),
        ("material", "\"material\": 1,", "\"material\": 9,"),
        ("gap", "\"firstIndex\": 36,", "\"firstIndex\": 39,"),
        (
            "overflow",
            "\"indexCount\": 36}",
            "\"indexCount\": 18446744073709551615}",
        ),
        (
            "not-triangles",
            "\"indexCount\": 36}",
            "\"indexCount\": 35}",
        ),
        ("colour", "\"color\": [0.85", "\"color\": [1.5"),
        (
            "backdrop",
            "\"version\": 1,",
            "\"version\": 1, \"backdrop\": [[1e30, 0, 0], [0, 0, 0], [0, 0, 0]],",
        ),
        (
            "plate",
            "\"version\": 1,",
            "\"version\": 1, \"plate\": {\"center\": [0, 0], \"size\": [1, 1]},",
        ),
        ("far-pivot", "\"Case\": [0, 0, 0]", "\"Case\": [1e9, 0, 0]"),
        (
            "outside",
            "\"texture\": null",
            "\"texture\": \"../diffuse-0.png\"",
        ),
        (
            "absent",
            "\"texture\": null",
            "\"texture\": \"diffuse-7.png\"",
        ),
        (
            "no-such-part",
            "\"bone\": \"Bumper\"",
            "\"bone\": \"Bumper\", \"with\": \"lid\"",
        ),
        // The S50 has a switch for its dust bin only.
        (
            "part-not-had",
            "\"bone\": \"Bumper\"",
            "\"bone\": \"Bumper\", \"without\": \"cloth\"",
        ),
        (
            "with-and-without",
            "\"bone\": \"Bumper\"",
            "\"bone\": \"Bumper\", \"with\": \"bin\", \"without\": \"bin\"",
        ),
    ];
    let mut cases: Vec<(&str, Box<dyn Fn(&Folder)>)> = manifest
        .into_iter()
        .map(|(name, sound, wrong)| {
            let broken: Box<dyn Fn(&Folder)> =
                Box::new(move |f| f.replace("robot/scene.json", sound, wrong));
            (name, broken)
        })
        .collect();
    let files: [(&str, Break); 7] = [
        ("length", |f| {
            std::fs::write(f.0.join("robot/mesh.bin"), [0; 100]).unwrap()
        }),
        ("index", |f| {
            let path = f.0.join("robot/mesh.bin");
            let mut data = std::fs::read(&path).unwrap();
            let end = data.len();
            data[end - 4..].copy_from_slice(&96u32.to_le_bytes());
            std::fs::write(path, data).unwrap();
        }),
        ("manifest-size", |f| {
            std::fs::write(f.0.join("robot/scene.json"), vec![b' '; (1 << 20) + 1]).unwrap()
        }),
        ("data-is-a-folder", |f| {
            std::fs::remove_file(f.0.join("robot/mesh.bin")).unwrap();
            std::fs::create_dir(f.0.join("robot/mesh.bin")).unwrap();
        }),
        // Refused from the header: the file holds none of its pixels.
        ("wide-texture", |f| {
            png(&f.0.join("robot/big.png"), 60_000, 60_000, false);
            f.texture("big.png");
        }),
        ("texture-file", |f| {
            std::fs::write(f.0.join("robot/bad.png"), b"not a picture").unwrap();
            f.texture("bad.png");
        }),
        // One texture within the limit, shown by so many materials that the
        // copies an app may hold are not.
        ("texture-copies", |f| {
            png(&f.0.join("robot/big.png"), 4096, 4096, true);
            for _ in 0..3 {
                f.texture("big.png");
            }
        }),
    ];
    for (name, broken) in files {
        cases.push((name, Box::new(broken)));
    }
    for (name, broken) in cases {
        let folder = Folder::new(name);
        broken(&folder);
        let model = folder.model();
        let fault = model
            .fault
            .unwrap_or_else(|| panic!("{name}: drawn as it is"));
        assert!(
            fault.contains(&*folder.0.join("robot").to_string_lossy()),
            "{name}: {fault}"
        );
        assert!(
            fault.ends_with("drawn from its collision shapes."),
            "{name}: {fault}"
        );
        assert!(
            model.station.is_some(),
            "{name}: the station's own drawing is sound"
        );
        assert!(
            model.robot.manifest.pivots.contains_key("Scanner"),
            "{name}: not the shapes"
        );
    }
}

#[test]
fn a_broken_station_mesh_gives_way_to_the_shapes() {
    let folder = Folder::new("station");
    folder.replace("dock/scene.json", "\"version\": 1,", "\"version\": 2,");
    let model = folder.model();
    let fault = model.fault.unwrap();
    assert!(
        fault.contains("dock") && fault.ends_with("drawing is not used."),
        "{fault}"
    );
    assert!(model.station.is_none() && model.robot.manifest.parts.len() == 4);
    let scenes = repository().join("robots/s50/dock.sdf");
    let model = robot_model(&folder.0.join("robot.sdf"), Some(&scenes)).unwrap();
    assert!(model.station.is_some() && model.fault.is_some());
}

/// Where each vertex of a mesh is, millimetres.
fn places(mesh: &sweepersim_engine::view::Mesh) -> Vec<[f32; 3]> {
    mesh.data[..32 * mesh.manifest.vertex_count]
        .chunks_exact(32)
        .map(|v| {
            std::array::from_fn(|i| f32::from_le_bytes(v[4 * i..4 * i + 4].try_into().unwrap()))
        })
        .collect()
}

fn bounds(places: &[[f32; 3]]) -> [[f32; 3]; 2] {
    places
        .iter()
        .fold([[f32::MAX; 3], [f32::MIN; 3]], |[lo, hi], p| {
            [
                std::array::from_fn(|i| lo[i].min(p[i])),
                std::array::from_fn(|i| hi[i].max(p[i])),
            ]
        })
}

/// A station's drawing stands where its description does: the origin at the
/// middle of its rear edge on the floor, +X into the room, so that a scene's
/// pose places both.
#[test]
fn a_stations_drawing_is_in_the_frame_of_its_description() {
    for (robot, depth, width) in [
        ("s50", 130., 151.),
        ("s6-pure", 130., 151.),
        ("mjstg1", 126., 145.),
        ("k10-plus", 210., 261.),
    ] {
        let model = robot_model(
            &repository().join("robots").join(robot).join("robot.sdf"),
            None,
        )
        .unwrap();
        let at = places(&model.station.unwrap());
        let [lo, hi] = bounds(&at);
        for (got, want) in [
            (lo[0], 0.),
            (hi[0], depth),
            (lo[1], -width / 2.),
            (hi[1], width / 2.),
            (lo[2], 0.),
        ] {
            assert!((got - want).abs() < 1.5, "{robot}: {lo:?} {hi:?}");
        }
        // What stands up is at the back.
        let high: Vec<f32> = at.iter().filter(|p| p[2] > 60.).map(|p| p[0]).collect();
        assert!(
            high.iter().sum::<f32>() / (high.len() as f32) < depth / 2.,
            "{robot}"
        );
    }
}

/// Without a drawing of its station a robot has one made from the station's
/// boxes: its own station's, else the scene's.
#[test]
fn a_station_without_a_drawing_is_made_from_its_shapes() {
    let folder = Folder::new("station-shapes");
    std::fs::remove_dir_all(folder.0.join("dock")).unwrap();
    let scenes = repository().join("robots/s50/dock.sdf");
    let at = |scene: Option<&Path>| {
        let model = robot_model(&folder.0.join("robot.sdf"), scene).unwrap();
        assert_eq!(model.fault, None);
        model.station.map(|mesh| bounds(&places(&mesh)))
    };
    assert_eq!(at(None), None, "no station anywhere");
    assert_eq!(
        at(Some(&scenes)),
        Some([[0., -75.5, 0.], [130., 75.5, 98.]])
    );
    // A robot drawn from its shapes too.
    std::fs::remove_dir_all(folder.0.join("robot")).unwrap();
    assert!(at(Some(&scenes)).is_some());
    let own = repository().join("robots/k10-plus/robot.sdf");
    std::fs::copy(own, folder.0.join("robot.sdf")).unwrap();
    let [_, high] = at(Some(&scenes)).unwrap();
    assert!(
        (high[2] - 115.).abs() < 0.01,
        "the K10+ meets its own station: {high:?}"
    );
}
