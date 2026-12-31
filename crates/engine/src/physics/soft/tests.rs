// SPDX-License-Identifier: Apache-2.0
use super::*;
const SAMPLE: &str = r#"<soft>
        <sack center="1 1 0.25" size="1 1 0.64" />
        <upholstery center="3 2 0.20" size="1.6 0.8 0.4" />
        </soft>"#;

#[test]
fn one_kilogram_calibration_hardening_and_damping_are_passive() {
    let specs = parse(SAMPLE).unwrap();
    for (spec, nz, depth) in [
        (&specs[0], 0., 0.036),
        (&specs[0], -1., 0.055),
        (&specs[1], 0., 0.006),
    ] {
        let at = |d: f64, v: f64| {
            let (f, u) = spec.elastic(d, d * spec.retained(), nz);
            (spec.damped(f, v, 1.), u)
        };
        let f = at(depth, 0.).0;
        assert!((f - WEIGHT).abs() < 1e-10);
        assert!(at(depth * 2., 0.).0 > 2. * f);
        assert_eq!(at(0., 0.3).0, 0.);
        let mut work = 0.;
        for i in 1..=1000 {
            let d = depth * (i as f64 - 0.5) / 1000.;
            let (load, u) = at(d, 0.06);
            let unload = spec.damped(spec.elastic(d, depth * spec.retained(), nz).0, -0.06, 1.);
            assert!(load >= unload && unload >= 0. && u >= 0.);
            work += (load - unload) * depth / 1000.;
        }
        assert!(work > 0.);
        assert_eq!(at(depth, -1.).0, 0.);
    }
}

#[test]
fn local_set_survives_a_minute_foam_recovers_and_stops_at_wood() {
    for s in parse(SAMPLE).unwrap() {
        let mut b = Furnishing::new(s);
        let left = Vector::NEG_X * b.spec.half.x;
        let peak = b.spec.limit();
        b.press(left, Vector::NEG_X, 2. * peak);
        let d = b.measured().dent;
        assert!(d > 0.9 * peak && d <= peak);
        assert!(b
            .nodes
            .iter()
            .filter(|n| n.rest.x > 0.)
            .all(|n| n.depth == 0.));
        for _ in 0..4000 {
            b.relax();
        }
        let ten = b.measured().dent;
        for _ in 0..20000 {
            b.relax();
        }
        let minute = b.measured().dent;
        if b.skin.kind == 1 {
            assert!(d > ten && ten > minute && (minute / d - 0.32).abs() < 1e-6);
            let set = b.press(left, Vector::NEG_X, minute * 0.5);
            assert_eq!(b.spec.elastic(minute * 0.5, set, 0.).0, 0.);
        } else {
            assert_eq!((peak, ten, minute), (0.022, 0., 0.));
        }
    }
}

#[test]
fn recontact_must_reach_the_recovering_cloth() {
    for s in parse(SAMPLE).unwrap() {
        let mut b = Furnishing::new(s);
        let at = Vector::NEG_X * b.spec.half.x;
        b.press(at, -Vector::X, 0.015);
        b.relax();
        b.relax();
        let gap = b.press(at, -Vector::X, 0.009);
        assert!(gap > 0.009);
        assert_eq!(b.spec.elastic(0.009, gap, 0.).0, 0.);
        assert!(b.spec.elastic(0.016, gap, 0.).0 > 0.);
    }
}

#[test]
fn shallow_cap_uses_the_actual_floor_section() {
    let s = parse(r#"<soft><sack center="0 0 -0.27" size="1 1 0.6"/></soft>"#)
        .unwrap()
        .remove(0);
    assert!((s.footprint() - 0.5 * 0.19_f64.sqrt()).abs() < 1e-12);
}

#[test]
fn foam_seams_stay_closed_under_edge_and_corner_presses() {
    let mut spec = parse(SAMPLE).unwrap().remove(1);
    spec.pose = Pose::IDENTITY;
    let h = spec.half;
    for seam in [h.with_z(0.), h] {
        let mut b = Furnishing::new(spec.clone());
        let before = b.skin.clone();
        let site = seam - Vector::Y * 0.008 - Vector::Z * 0.005;
        b.press(site, Vector::X, 0.020);
        let mut uses = std::collections::BTreeMap::new();
        for f in b.skin.faces.iter() {
            for j in 0..3 {
                let (a, c) = (f[j], f[(j + 1) % 3]);
                *uses.entry((a.min(c), a.max(c))).or_insert(0) += 1;
            }
        }
        assert!(uses.values().all(|&n| n == 2), "open boundary at {seam:?}");
        let vertex = b.nodes.iter().position(|n| n.rest == seam).unwrap();
        assert!(b.nodes[vertex].depth > 0.015);
        // A back wall or even the far face would be past the cutoff.
        // Aim through the displaced seam and a fan on either side.
        let toward = -(seam / h).normalize();
        for u in [0.25, 0.5, 1.] {
            let target = seam.lerp(b.skin.vertices[vertex], u);
            for i in -12..=12 {
                let delta = (Vector::X - Vector::Y) * (i as f64 * 0.0005);
                let eye = target - toward * 0.5 + delta;
                let hit = b.skin.ray_between(&before, u, eye, toward, 0.55);
                assert!(hit.is_some(), "leak at {seam:?}, u={u}, ray={i}");
            }
        }
    }
}

#[test]
fn rays_follow_the_displaced_surface_and_resolve_substeps() {
    let mut b = Furnishing::new(parse(SAMPLE).unwrap().remove(1));
    let before = b.skin.clone();
    let at = Vector::new(1., 2., 0.20);
    let cast = |skin: &Skin, u| skin.ray_between(&before, u, at, Vector::X, 4.).unwrap();
    assert!((cast(&b.skin, 0.) - 1.20).abs() < 1e-10);
    b.press(Vector::NEG_X * b.spec.half.x, Vector::NEG_X, 0.01);
    b.skin.pose.translation.x += 0.1;
    for u in [0., 0.25, 0.5, 1.] {
        assert!((cast(&b.skin, u) - (1.20 + 0.11 * u)).abs() < 1e-10);
    }
    assert_eq!(b.skin.ray(at, Vector::X, 1.29), None);
    assert_eq!(b.skin.ray(at, Vector::NEG_X, 3.), None);
}

fn refused(xml: &str, expected: &[&str]) {
    let path = std::env::temp_dir().join(format!(
        "invalid-soft-{}-{:?}.xml",
        std::process::id(),
        std::thread::current().id()
    ));
    std::fs::write(&path, xml).unwrap();
    let error = load(&path).err();
    std::fs::remove_file(&path).unwrap();
    let error = error.unwrap_or_else(|| panic!("accepted {xml}"));
    assert!(
        error.to_string().contains(&*path.display().to_string()),
        "{error}"
    );
    for word in expected {
        assert!(error.to_string().contains(word), "{error} lacks {word}");
    }
}

#[test]
fn a_named_soft_file_must_exist_and_declare_a_body() {
    let path = std::env::temp_dir().join(format!("absent-soft-{}.xml", std::process::id()));
    let error = load(&path).err().unwrap();
    assert!(
        error.to_string().contains(&*path.display().to_string())
            && error.to_string().contains("<soft>"),
        "{error}"
    );
    refused("<soft/>", &["<soft>"]);
    refused("<soft><!-- empty --></soft>", &["<soft>"]);
}

#[test]
fn each_material_attribute_rejects_nonphysical_and_nonfinite_values_at_load() {
    for (kind, names) in [
        (
            "sack",
            "sink rim_sink damping recovery mass pull retained friction",
        ),
        ("upholstery", "sink thickness damping recovery friction"),
    ] {
        for name in names.split_whitespace() {
            for value in ["NaN", "inf", "-inf", "0", "-1", "1e-300", "1e300"] {
                let xml = format!(
                    r#"<soft><{kind} center="0 0 .25" size="1 1 .64" {name}="{value}"/></soft>"#
                );
                refused(&xml, &[kind, name]);
            }
        }
    }
}

#[test]
fn all_dimensions_and_coordinates_are_bounded_but_poses_can_be_signed() {
    for name in ["size", "center", "floor", "yaw"] {
        for value in ["NaN", "inf", "-inf", "1e300", "-1e300", "0", "-1", "1e-300"] {
            if name != "size" && matches!(value, "0" | "-1" | "1e-300") {
                continue;
            }
            let mut xml = SAMPLE.to_owned();
            match name {
                "size" => xml = xml.replace("1 1 0.64", &format!("1 {value} 0.64")),
                "center" => xml = xml.replace("1 1 0.25", &format!("{value} 1 0.25")),
                _ => xml = xml.replace("<sack ", &format!(r#"<sack {name}="{value}" "#)),
            }
            refused(&xml, &["sack", name]);
        }
    }
    assert!(
        parse(r#"<soft><sack center="-1 0 -.1" size="1 1 .6" floor="-.3" yaw="-1"/></soft>"#)
            .is_ok()
    );
}

#[test]
fn a_nearly_flat_sack_is_refused_before_building_either_hull() {
    refused(
        r#"<soft><sack center="0 0 0" size="1 1 .6" floor=".29999999999999993"/></soft>"#,
        &["sack", "floor"],
    );
}

#[test]
fn soft_rest_envelopes_may_touch_but_not_overlap_or_contain_one_another() {
    let pair = |x| {
        format!(
            r#"<soft>
            <sack center="0 0 .25" size="1 1 .64"/>
            <upholstery center="{x} 0 .25" size=".2 .2 .2"/>
        </soft>"#
        )
    };
    assert!(parse(&pair(0.6)).is_ok());
    refused(&pair(0.599), &["sack", "upholstery", "overlap"]);
    refused(&pair(0.), &["sack", "upholstery", "overlap"]);
    let sack = r#"<sack center="0 0 .25" size="1 1 .64"/>"#;
    refused(&format!("<soft>{sack}{sack}</soft>"), &["sack", "overlap"]);
    let boxes = r#"<soft><upholstery center="0 0 .2" size="1 .2 .4" yaw=".78"/>
            <upholstery center="0 0 .2" size="1 .2 .4" yaw="-.78"/></soft>"#;
    refused(boxes, &["upholstery", "overlap"]);

    // Distinct locations exercise the triangle budget independently of overlap.
    let row = |count| {
        let bodies: String = (0..count)
            .map(|x| format!(r#"<upholstery center="{x} 0 .2" size=".8 .8 .4"/>"#))
            .collect();
        format!("<soft>{bodies}</soft>")
    };
    let capacity = MAX_TRIANGLES / BOX_FACES;
    assert_eq!(parse(&row(capacity)).unwrap().len(), capacity);
    refused(&row(capacity + 1), &["upholstery", "triangles"]);
}

#[test]
fn scene_paths_and_shapes_are_unambiguous() {
    use crate::scene::geometry_files::GroundSpec;
    let (grid, s) =
        GroundSpec::split("lidar 1 1 1 0 0 0 . soft=two%20bodies.xml mesh=box").unwrap();
    assert_eq!(grid, "lidar 1 1 1 0 0 0 .");
    assert_eq!(
        s.resolved(Path::new("/r")).words().unwrap(),
        if cfg!(windows) {
            " mesh=/r%5Cbox soft=/r%5Ctwo%20bodies.xml"
        } else {
            " mesh=/r/box soft=/r/two%20bodies.xml"
        }
    );
    assert!(GroundSpec::split("lidar 1 1 1 0 0 0 . soft=a soft=b").is_err());
    for v in [
        "mass=\"0\"",
        "retained=\"1\"",
        "rim_sink=\"nan\"",
        "floor=\"2\"",
        "misspelt=\"3\"",
    ] {
        assert!(parse(&SAMPLE.replace("<sack ", &format!("<sack {v} "))).is_err());
    }
    assert!(parse(&SAMPLE.replace("<upholstery ", "<upholstery thickness=\"0.001\" ")).is_err());
    let many = SAMPLE
        .replace("<soft>", "")
        .replace("</soft>", "")
        .repeat(6);
    assert!(parse(&format!("<soft>{many}</soft>")).is_err());
    for s in parse(SAMPLE).unwrap() {
        let skin = Skin::rest(&s);
        assert_eq!(
            skin.faces.len(),
            if s.kind() == 1 { SACK_FACES } else { BOX_FACES }
        );
        assert!(s.overlaps(
            s.pose.translation.x,
            s.pose.translation.y,
            0.,
            [0.015, 0.08],
            0.1765
        ));
        assert!(!s.overlaps(-2., -2., 0., [0.015, 0.08], 0.1765));
    }
}
