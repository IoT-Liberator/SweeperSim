// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::scene::mesh::tests::{patch, square};
use sweepersim_error::Error;

#[test]
fn geometry_words_round_trip_paths_with_spaces() {
    let spec = GroundSpec {
        mesh: Some("/Volumes/Some Disk/scène 2/room.mesh".into()),
        surface: Some("rel/a%b=c.xml".into()),
        soft: None,
        dock: None,
    };
    let words = spec.words().unwrap();
    assert_eq!(
        words,
        " mesh=/Volumes/Some%20Disk/sc%C3%A8ne%202/room.mesh surface=rel/a%25b%3Dc.xml"
    );
    let line = format!("lidar 1 1 1 0 0 0 . 0 0 0 0{words}");
    let (rest, back) = GroundSpec::split(&line).unwrap();
    assert_eq!(rest, "lidar 1 1 1 0 0 0 . 0 0 0 0");
    assert_eq!(back, spec);
    // Any order, and none at all.
    let (rest, back) = GroundSpec::split("lidar 1 1 1 0 0 0 . surface=b mesh=a  ").unwrap();
    assert_eq!(
        (rest, back.mesh.unwrap(), back.surface.unwrap()),
        ("lidar 1 1 1 0 0 0 .", "a".into(), "b".into())
    );
    let (rest, back) = GroundSpec::split("lidar 1 1 1 0 0 0 .\n").unwrap();
    assert_eq!((rest, back.is_empty()), ("lidar 1 1 1 0 0 0 .", true));
    assert_eq!(GroundSpec::default().words().unwrap(), "");
}

#[test]
fn bad_geometry_words_are_refused() {
    for (line, error) in [
        ("lidar 1 1 1 0 0 0 . mesh=a mesh=b", "twice"),
        ("lidar 1 1 1 0 0 0 . view=a", "unknown"),
        ("lidar 1 1 1 0 0 0 . mesh=", "empty"),
        ("lidar 1 1 1 0 0 0 . mesh=a%2", "bad escape"),
        ("lidar 1 1 1 0 0 0 . mesh=a%+1", "bad escape"),
        ("lidar 1 1 1 0 0 0 . mesh=%FF", "not UTF-8"),
    ] {
        let got = GroundSpec::split(line)
            .err()
            .map_or_else(String::new, |e| e.to_string());
        assert!(got.to_string().contains(error), "{line}: {got:?}");
    }
    // A geometry word before the grid stays in the command, where the
    // grid parsers refuse it.
    let (rest, spec) = GroundSpec::split("lidar 1 1 1 0 0 0 mesh=a .").unwrap();
    assert_eq!(
        (rest, spec.is_empty()),
        ("lidar 1 1 1 0 0 0 mesh=a .", true)
    );
}

#[test]
fn relative_paths_resolve_against_the_naming_file() {
    let spec = GroundSpec {
        mesh: Some("../m/room.mesh".into()),
        surface: Some("/abs/s.xml".into()),
        soft: None,
        dock: None,
    };
    let spec = spec.resolved(Path::new("/data/scenes"));
    assert_eq!(spec.mesh.unwrap(), Path::new("/data/scenes/../m/room.mesh"));
    assert_eq!(spec.surface.unwrap(), Path::new("/abs/s.xml"));
}

fn relief(elements: &str) -> Result<Surface, Error> {
    let xml = format!(r#"<surface width="4" height="4" cell="1">{elements}</surface>"#);
    Surface::parse(&xml, 4, 4, 1.0, &".".repeat(16), [0.0; 3])
}

/// A 4 m floor with a 10 mm riser along x = 3 m.
fn stepped() -> MeshScene {
    let mut rows = square(3., 0.).to_vec();
    rows.extend([
        [3., 0., 0., 3., 4., 0., 3., 4., 0.01],
        [3., 0., 0., 3., 4., 0.01, 3., 0., 0.01],
        [3., 0., 0.01, 4., 0., 0.01, 4., 4., 0.01],
        [3., 0., 0.01, 4., 4., 0.01, 3., 4., 0.01],
    ]);
    MeshScene::new(patch(&rows), None, None)
}

#[test]
fn a_relief_over_a_mesh_brings_no_surfaces_of_its_own() {
    let mesh = stepped();
    let tiles =
        r#"<tiles zones="A" x="0" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let rug = |x: f64| {
        format!(r#"<rug x="{x}" y="1" width="1" height="1" rise=".007" edge=".025" texture="0"/>"#)
    };
    // Tiles anywhere, a rug well away from the riser.
    Ground::check_relief(
        &mesh,
        &relief(&format!("{tiles}{}", rug(1.0))).unwrap(),
        0.18,
    )
    .unwrap();
    // A rug whose floor shift would reach the riser.
    let near = Ground::check_relief(&mesh, &relief(&rug(1.7)).unwrap(), 0.18).unwrap_err();
    assert!(
        near.to_string().contains("rug lies within 0.38 m"),
        "{near}"
    );
    let drain = r#"<drain x="2.5" y="2" drop=".02" polygon="2 1 2.9 1 2.9 3 2 3"/>"#;
    assert!(Ground::check_relief(&mesh, &relief(drain).unwrap(), 0.18)
        .unwrap_err()
        .to_string()
        .contains("drain"));
    for solid in [
        r#"<platform x="1" y="0" width="1" height="1" rise=".01"/>"#,
        r#"<skirting x="1" y="0" x2="1" y2="2" width=".012" height=".06" friction=".4"/>"#,
        r#"<threshold x="1" y="2" x2="2" y2="2" width=".045" height=".010" bevel=".015" friction=".28"/>"#,
    ] {
        let got = Ground::check_relief(&mesh, &relief(solid).unwrap(), 0.18).unwrap_err();
        assert!(got.to_string().contains("has its own levels"), "{got}");
    }
}

/// The `stepped` mesh's floor triangles: the low floor 0–1, the riser
/// 2–3, the high floor 4–5. A 7 mm slab with square edges from (1, 1)
/// to (2, 2) on the low floor: 6 onwards.
fn slabbed() -> (MeshScene, std::ops::Range<u32>) {
    let mut rows = square(3., 0.).to_vec();
    rows.extend([
        [3., 0., 0., 3., 4., 0., 3., 4., 0.01],
        [3., 0., 0., 3., 4., 0.01, 3., 0., 0.01],
        [3., 0., 0.01, 4., 0., 0.01, 4., 4., 0.01],
        [3., 0., 0.01, 4., 4., 0.01, 3., 4., 0.01],
    ]);
    let first = rows.len() as u32;
    crate::physics::dynamics::rug_edge::prism(
        &mut rows,
        [1., 1.5],
        0.,
        &crate::physics::dynamics::rug_edge::rug_profile(0.007, 1., 0.),
        [-0.5, 0.5],
    );
    let end = rows.len() as u32;
    (MeshScene::new(patch(&rows), None, None), first..end)
}

fn table() -> Vec<(String, [f64; 2])> {
    vec![
        ("laminate_wood".into(), [0.7, 0.6]),
        ("low_pile_carpet".into(), [0.88, 0.78]),
        ("dry_tile".into(), [0.8, 0.65]),
    ]
}

#[test]
fn a_region_takes_the_floor_triangles_wholly_inside_its_outline() {
    let (mesh, slab) = slabbed();
    let surface = relief(
        r#"<region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>
               <region surface="dry_tile" polygon="2.999 -1 5 -1 5 5 2.999 5"/>"#,
    )
    .unwrap();
    assert!(!surface.has_relief());
    let regions = Ground::resolve_regions(&mesh, &surface.regions, &table()).unwrap();
    // The slab's top, risers and bottom, drawn by its edges (within the
    // 1 mm tolerance), at the carpet's static coefficient; not the low
    // floor's two triangles that run under and beyond it.
    assert_eq!(regions[0].surface, "low_pile_carpet");
    assert_eq!(regions[0].friction, 0.88);
    assert_eq!(regions[0].triangles, slab.collect::<Vec<_>>());
    // The high floor and its riser, on the outline's edge.
    assert_eq!(regions[1].triangles, vec![2, 3, 4, 5]);
    let ground = Ground {
        mesh: None,
        relief: None,
        regions,
        glass: Vec::new(),
        finishes: Vec::new(),
    };
    assert_eq!(ground.region_friction()[0], (6, 0.88));
    assert_eq!(ground.region_friction().last(), Some(&(5, 0.8)));
    // A triangle in two regions takes the later one.
    let both = relief(r#"<region surface="dry_tile" x="0.9" y="0.9" width="1.2" height="1.2"/><region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>"#)
        .unwrap();
    let regions = Ground::resolve_regions(&mesh, &both.regions, &table()).unwrap();
    let friction: std::collections::HashMap<u32, f64> = Ground {
        mesh: None,
        relief: None,
        regions,
        glass: Vec::new(),
        finishes: Vec::new(),
    }
    .region_friction()
    .into_iter()
    .collect();
    assert_eq!(friction[&6], 0.88);
}

#[test]
fn regions_naming_no_listed_surface_or_no_triangle_are_refused() {
    let (mesh, _) = slabbed();
    let unknown =
        relief(r#"<region surface="shag_pile" x="1" y="1" width="1" height="1"/>"#).unwrap();
    let got = Ground::resolve_regions(&mesh, &unknown.regions, &table()).unwrap_err();
    assert!(
        got.to_string()
            .contains("region 1 names the floor surface \"shag_pile\"")
            && got
                .to_string()
                .contains("laminate_wood, low_pile_carpet, dry_tile"),
        "{got}"
    );
    // A rectangle that cuts every triangle it reaches.
    let none =
        relief(r#"<region surface="dry_tile" x="0.5" y="0.5" width="0.2" height="0.2"/>"#).unwrap();
    let got = Ground::resolve_regions(&mesh, &none.regions, &table()).unwrap_err();
    assert!(
        got.to_string()
            .contains("region 1 (dry_tile) holds no floor triangle"),
        "{got}"
    );
    for (element, error) in [
        (
            r#"<region x="1" y="1" width="1" height="1"/>"#,
            "surface name",
        ),
        (
            r#"<region surface="dry_tile" x="1" y="1" width="0" height="1"/>"#,
            "positive",
        ),
        (
            r#"<region surface="dry_tile" x="1" y="1" height="1"/>"#,
            "polygon or width",
        ),
        (
            r#"<region surface="dry_tile" polygon="0 0 1 0 1"/>"#,
            "three",
        ),
        (
            r#"<region surface="dry_tile" polygon="0 0 1 1 2 2"/>"#,
            "no area",
        ),
    ] {
        let got = relief(element)
            .err()
            .map_or_else(String::new, |e| e.to_string());
        assert!(got.to_string().contains(error), "{element}: {got}");
    }
}

/// A scene's geometry written to a directory of its own: the mesh
/// `slabbed` (when `mesh`) and a surface file of `elements`.
fn files(name: &str, mesh: bool, elements: &str) -> GroundSpec {
    let dir = std::env::temp_dir().join(format!("ground-regions-{}-{name}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let surface = dir.join("surface.xml");
    std::fs::write(
        &surface,
        format!(r#"<surface width="4" height="4" cell="1">{elements}</surface>"#),
    )
    .unwrap();
    let mesh = mesh.then(|| {
        let (scene, _) = slabbed();
        let floor = scene.layers().next().unwrap().1;
        let rows: Vec<String> = floor
            .as_trimesh()
            .unwrap()
            .triangles()
            .map(|t| {
                [t.a, t.b, t.c]
                    .iter()
                    .flat_map(|p| [p.x, p.y, p.z])
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect();
        let path = dir.join("room.mesh");
        std::fs::write(
            &path,
            format!(
                "mesh1 4 4 1 {}\n{}\n{}\n0\n0\n",
                ".".repeat(16),
                rows.len(),
                rows.join("\n")
            ),
        )
        .unwrap();
        path
    });
    GroundSpec {
        mesh,
        surface: Some(surface),
        soft: None,
        dock: None,
    }
}

#[test]
fn floor_regions_load_with_the_scene_and_are_no_relief() {
    let load = |spec: &GroundSpec| Ground::load(spec, 4, 4, 1.0, &".".repeat(16), [0.5, 0.5, 0.0]);
    let carpet = r#"<region surface="low_pile_carpet" x="1" y="1" width="1" height="1"/>"#;
    // Regions alone: the floor regions, and no relief to carry.
    let ground = load(&files("alone", true, carpet)).unwrap().unwrap();
    assert!(ground.relief.is_none());
    assert_eq!(ground.regions.len(), 1);
    assert_eq!(
        ground.regions[0].friction,
        crate::description::s50()
            .model
            .floor_friction
            .iter()
            .find(|s| s.0 == "low_pile_carpet")
            .unwrap()
            .1[0]
    );
    // With relief beside them, the relief as before.
    let tiles =
        r#"<tiles zones="A" x="0" y="0" dx=".6" dy=".6" depth=".00006" span=".018" stagger="0"/>"#;
    let ground = load(&files("tiles", true, &format!("{tiles}{carpet}")))
        .unwrap()
        .unwrap();
    assert!(ground.relief.as_ref().is_some_and(|r| r.regions.is_empty()));
    assert_eq!(ground.regions.len(), 1);
    // An unknown name, and regions over a grid scene, refuse the scene.
    let got = load(&files(
        "unknown",
        true,
        r#"<region surface="shag_pile" x="1" y="1" width="1" height="1"/>"#,
    ))
    .err()
    .unwrap();
    assert!(
        got.to_string().starts_with("surface ")
            && got
                .to_string()
                .contains("surface.xml: region 1 names the floor surface \"shag_pile\""),
        "{got}"
    );
    let got = load(&files("grid", false, carpet)).err().unwrap();
    assert!(
        got.to_string().contains("floor regions need a mesh floor"),
        "{got}"
    );
    // An empty surface file stays the relief it always was.
    assert!(load(&files("empty", true, ""))
        .unwrap()
        .unwrap()
        .relief
        .is_some());
}
