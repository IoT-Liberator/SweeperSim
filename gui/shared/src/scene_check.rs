// SPDX-License-Identifier: Apache-2.0
//! Offline cross-platform check of the built-in robots' meshes, through the
//! reader the apps use.
use glam::DVec3;
use roxmltree::Node;
use std::{
    collections::{BTreeMap, BTreeSet},
    fs,
    path::{Path, PathBuf},
};
use sweepersim_gui_shared::robot_model::{Model, BONES, ROBOTS};

fn pose(n: Node<'_, '_>, key: &str) -> DVec3 {
    let Some(s) = n.children().find(|c| c.tag_name().name() == key) else {
        return DVec3::ZERO;
    };
    let mut it = s.text().unwrap().split_ascii_whitespace();
    DVec3::from_array(std::array::from_fn(|_| {
        it.next().unwrap().parse::<f64>().unwrap() * 1000.
    }))
}
fn pivots(file: &Path) -> BTreeMap<&'static str, DVec3> {
    let s = fs::read_to_string(file).unwrap();
    let doc = roxmltree::Document::parse(&s).unwrap();
    let m = doc.descendants().find(|q| q.has_tag_name("model")).unwrap();
    let mut out = BTreeMap::from([("Case", DVec3::ZERO), ("Dock", DVec3::ZERO)]);
    for (name, bone) in [
        ("wheel_left", "Left"),
        ("wheel_right", "Right"),
        ("caster_fork", "Fork"),
        ("caster_wheel", "Roller"),
        ("hub_left", "ArmL"),
        ("hub_right", "ArmR"),
        ("front_bumper", "Bumper"),
        ("lds_cap", "Cap"),
    ] {
        if let Some(link) = m
            .children()
            .find(|n| n.has_tag_name("link") && n.attribute("name") == Some(name))
        {
            out.insert(bone, pose(link, "pose"));
        }
    }
    // A wheel on a swinging arm: the arm's bone turns about its joint.
    for (side, bone) in [("left", "ArmL"), ("right", "ArmR")] {
        let name = format!("suspension_{side}");
        let arm = m.children().find(|n| {
            n.attribute("name") == Some(name.as_str()) && n.attribute("type") == Some("revolute")
        });
        if let Some(arm) = arm {
            *out.get_mut(bone).unwrap() += pose(arm, "pose");
        }
    }
    if let Some(scanner) = m
        .descendants()
        .find(|n| n.has_tag_name("collision") && n.attribute("name") == Some("turret"))
    {
        for k in ["Scanner", "Beam"] {
            out.insert(k, pose(scanner, "pose"));
        }
    }
    let tools = m
        .children()
        .find(|n| n.tag_name().name() == "cleaning_mechanisms")
        .unwrap();
    let find = |tag: &str| tools.children().find(|n| n.tag_name().name() == tag);
    out.insert("Main", pose(find("main_brush").unwrap(), "position"));
    if let Some(b) = find("side_brushes") {
        out.insert("SideA", pose(b, "left_position"));
        out.insert("SideB", pose(b, "right_position"));
    } else {
        out.insert("SideA", pose(find("side_brush").unwrap(), "position"));
    }
    out
}
fn png(path: &Path, (w, h): (u32, u32)) {
    let buf = fs::read(path).unwrap();
    assert_eq!(&buf[..8], b"\x89PNG\r\n\x1a\n");
    let mut rest = &buf[8..];
    let mut srgb = false;
    let mut start = true;
    let mut data = false;
    loop {
        let n = u32::from_be_bytes(rest[..4].try_into().unwrap()) as usize;
        let key = &rest[4..8];
        let body = &rest[8..8 + n];
        assert_eq!(
            &rest[8 + n..12 + n],
            crc32fast::hash(&rest[4..8 + n]).to_be_bytes()
        );
        rest = &rest[n + 12..];
        if start {
            assert_eq!(key, b"IHDR");
        }
        match key {
            b"IHDR" => {
                assert!(start);
                assert_eq!(&body[..4], w.to_be_bytes());
                assert_eq!(&body[4..8], h.to_be_bytes());
                assert_eq!(&body[8..], [8, 6, 0, 0, 0]);
            }
            b"sRGB" => {
                assert!(!data && !srgb && body.len() == 1 && body[0] <= 3);
                srgb = true;
            }
            b"IDAT" => data = true,
            b"IEND" => {
                assert!(body.is_empty() && srgb && data && rest.is_empty());
                break;
            }
            _ => panic!("Unexpected chunk in {}", path.display()),
        }
        start = false;
    }
}
/// The files of one mesh directory, and the textures they name.
fn files(folder: &Path, sizes: &[(u32, u32)]) {
    let scene: serde_json::Value =
        serde_json::from_slice(&fs::read(folder.join("scene.json")).unwrap()).unwrap();
    let mut files = BTreeSet::from(["scene.json".to_string(), "mesh.bin".to_string()]);
    let mut tex = BTreeSet::new();
    for (i, &size) in sizes.iter().enumerate() {
        let file = format!("diffuse-{i}.png");
        png(&folder.join(&file), size);
        files.insert(file.clone());
        tex.insert(file);
    }
    assert_eq!(
        files,
        fs::read_dir(folder)
            .unwrap()
            .map(|f| f.unwrap().file_name().into_string().unwrap())
            .collect()
    );
    let mut named = BTreeSet::new();
    for m in scene["materials"].as_array().unwrap() {
        const ALWAYS: [&str; 5] = ["color", "emission", "metalness", "roughness", "texture"];
        const LOOK: [&str; 4] = ["specular", "reflection", "softbox", "lamp"];
        let m = m.as_object().unwrap();
        assert!(ALWAYS.iter().all(|k| m.contains_key(*k)));
        assert!(m.keys().all(|k| ALWAYS.iter().chain(&LOOK).any(|a| a == k)));
        if let Some(name) = m["texture"].as_str() {
            named.insert(name.to_string());
        }
    }
    assert_eq!(tex, named);
}
fn check(folder: &Path, name: &str, sizes: Option<[&[(u32, u32)]; 2]>) {
    let sdf = folder.join("robot.sdf");
    let mut pivots_in_files = BTreeSet::new();
    for (i, part) in ["robot", "dock"].into_iter().enumerate() {
        let mesh = folder.join(part);
        if let Some(sizes) = sizes {
            files(&mesh, sizes[i]);
        }
        let scene: serde_json::Value =
            serde_json::from_slice(&fs::read(mesh.join("scene.json")).unwrap()).unwrap();
        for key in scene["pivots"].as_object().unwrap().keys() {
            assert!(pivots_in_files.insert(key.clone()), "{name} / {key} twice");
            assert_eq!(key == "Dock", part == "dock", "{name} / {key} in {part}");
        }
    }
    let model = Model::load(sdf.to_str().unwrap(), None).unwrap();
    assert_eq!(model.fault, None, "{name}");
    let expected = pivots(&sdf);
    assert_eq!(pivots_in_files.len(), expected.len());
    assert_eq!(
        expected.keys().copied().collect::<BTreeSet<_>>(),
        model.parts.iter().map(|p| p.bone.as_str()).collect()
    );
    for (bone, p) in &expected {
        let at = BONES.iter().position(|k| k == bone).unwrap();
        assert!(
            pivots_in_files.contains(*bone)
                && DVec3::from_array(model.pivots[at].map(f64::from)).distance(*p) < 0.001,
            "{name} / {bone} pivot"
        );
    }
    let mut seen = BTreeSet::new();
    for (i, m) in model.materials.iter().enumerate() {
        assert!(m
            .color
            .into_iter()
            .chain(m.emission)
            .chain([m.roughness, m.metalness])
            .all(|v| (0.0..=1.0).contains(&v)));
        if let Some(path) = &m.texture {
            let image = &model.images[&i];
            assert_eq!(
                image.pixels.len(),
                image.width as usize * image.height as usize * 4
            );
            assert!(image.pixels.iter().any(|&v| v != 0));
            assert!(!path.is_empty());
            seen.insert(image.path.clone());
        }
    }
    if let Some(sizes) = sizes {
        assert_eq!(seen.len(), sizes.iter().map(|s| s.len()).sum::<usize>());
    }
    let verts: Vec<_> = model
        .vertices
        .chunks_exact(32)
        .map(|p| {
            let v: [f64; 8] = std::array::from_fn(|i| {
                f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap()) as f64
            });
            let normal = DVec3::from_slice(&v[3..]);
            assert!((normal.length_squared() - 1.).abs() < 1e-5);
            (DVec3::from_slice(&v), normal, [v[6], v[7]])
        })
        .collect();
    let mut used = BTreeSet::new();
    for part in &model.parts {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        used.insert(part.material);
        let start = part.first_index * 4;
        for (i, t) in model.indices[start..start + part.index_count * 4]
            .chunks_exact(12)
            .enumerate()
        {
            let [a, b, c] = [0, 4, 8]
                .map(|off| verts[u32::from_le_bytes(t[off..off + 4].try_into().unwrap()) as usize]);
            let cross = (b.0 - a.0).cross(c.0 - a.0);
            assert!(
                cross.length_squared() > 0. && cross.dot(a.1 + b.1 + c.1) >= 0.,
                "{name} triangle {}",
                part.first_index / 3 + i
            );
            for v in [a.2, b.2, c.2] {
                for j in 0..2 {
                    lo[j] = lo[j].min(v[j]);
                    hi[j] = hi[j].max(v[j]);
                }
            }
        }
        if model.materials[part.material].texture.is_some() {
            for j in 0..2 {
                assert!(lo[j] > -0.01 && lo[j] <= 0. && hi[j] >= 1. && hi[j] < 1.01);
            }
        }
    }
    assert_eq!(used.len(), model.materials.len());
    println!(
        "PASS {name}  {} vertices, {} triangles, {} pivots, {} materials, {} textures",
        verts.len(),
        model.indices.len() / 12,
        expected.len(),
        used.len(),
        seen.len()
    );
}
fn main() {
    let base = Path::new(env!("CARGO_MANIFEST_DIR"))
        .ancestors()
        .nth(2)
        .unwrap();
    let robots = std::env::args_os()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| base.join("robots"));
    // Texture sizes of the robot's mesh and of the station's, for the meshes
    // whose sizes are known here.
    type Sizes = [&'static [(u32, u32)]; 2];
    let sizes: [(&str, Sizes); 4] = [
        ("s50", [&[(768, 768)], &[(768, 192)]]),
        ("s6-pure", [&[(936, 261), (1170, 378)], &[(768, 192)]]),
        ("mjstg1", [&[(720, 240)], &[(720, 240)]]),
        ("k10-plus", [&[(720, 240), (720, 240)], &[(720, 240)]]),
    ];
    for robot in &ROBOTS {
        let known = sizes.iter().find(|(dir, _)| *dir == robot.dir);
        check(&robots.join(robot.dir), robot.dir, known.map(|k| k.1));
    }
}
