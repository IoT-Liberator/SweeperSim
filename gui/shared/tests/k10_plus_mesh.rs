// SPDX-License-Identifier: Apache-2.0
//! The K10+ is drawn where its description says it is. The maker's size and the
//! sizes of the moving parts hold to a millimetre; places taken from
//! photographs to the 8 mm that `robots/k10-plus/README.md` gives.
use roxmltree::{Document, Node};
use serde_json::Value;
use std::{fs, path::Path};

const PLACE: f64 = 8.;
const SIZE: f64 = 1.;
/// Materials of the drawing that stand for optics and for contact metal.
const GLASS: u32 = 0x080c14;
const GOLD: u32 = 0xc59961;

type Point = [f64; 3];

struct Vertex {
    at: Point,
    bone: String,
    colour: u32,
}

fn mesh(folder: &Path) -> Vec<Vertex> {
    let scene: Value =
        serde_json::from_slice(&fs::read(folder.join("scene.json")).unwrap()).unwrap();
    let data = fs::read(folder.join("mesh.bin")).unwrap();
    let count = scene["vertexCount"].as_u64().unwrap() as usize;
    let word = |byte: usize| <[u8; 4]>::try_from(&data[byte..byte + 4]).unwrap();
    let mut out = Vec::new();
    for part in scene["parts"].as_array().unwrap() {
        let material = &scene["materials"][part["material"].as_u64().unwrap() as usize];
        let colour = (0..3).fold(0, |all, i| {
            all << 8 | (material["color"][i].as_f64().unwrap() * 255.).round() as u32
        });
        let first = part["firstIndex"].as_u64().unwrap() as usize;
        for i in first..first + part["indexCount"].as_u64().unwrap() as usize {
            let index = u32::from_le_bytes(word(32 * count + 4 * i)) as usize;
            out.push(Vertex {
                at: std::array::from_fn(|k| f32::from_le_bytes(word(32 * index + 4 * k)).into()),
                bone: part["bone"].as_str().unwrap().into(),
                colour,
            });
        }
    }
    out
}

fn child<'a>(node: Node<'a, 'a>, name: &str) -> Node<'a, 'a> {
    node.descendants()
        .find(|n| n.tag_name().name() == name || n.attribute("name") == Some(name))
        .unwrap_or_else(|| panic!("no {name} in the description"))
}

/// The first numbers of `name`'s element `field`, metres as millimetres.
fn millimetres(node: Node<'_, '_>, name: &str, field: &str) -> Vec<f64> {
    child(child(node, name), field)
        .text()
        .unwrap()
        .split_whitespace()
        .map(|w| w.parse::<f64>().unwrap() * 1000.)
        .collect()
}

fn bounds<'a>(vertices: impl Iterator<Item = &'a Vertex>) -> (Point, Point) {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for v in vertices {
        for k in 0..3 {
            low[k] = low[k].min(v.at[k]);
            high[k] = high[k].max(v.at[k]);
        }
    }
    assert!(low[0].is_finite(), "nothing drawn here");
    (low, high)
}

fn near(what: &str, drawn: f64, described: f64, limit: f64) {
    assert!(
        (drawn - described).abs() <= limit,
        "{what}: drawn {drawn:.2}, described {described:.2}"
    );
}

#[test]
fn the_drawing_fits_the_description() {
    let robot = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/k10-plus");
    let text = fs::read_to_string(robot.join("robot.sdf")).unwrap();
    let document = Document::parse(&text).unwrap();
    let sdf = document.root_element();
    let all = mesh(&robot.join("robot"));
    let bone = |name: &'static str| all.iter().filter(move |v| v.bone == name);

    // The maker's size.
    let shell = millimetres(sdf, "shell", "radius")[0];
    let body = all
        .iter()
        .filter(|v| v.bone == "Case" || v.bone == "Bumper");
    let reach = body.fold(0_f64, |r, v| r.max(v.at[0].hypot(v.at[1])));
    near("radius", reach, shell, SIZE);
    near("height", bounds(all.iter()).1[2], 92., SIZE);

    // Wheels and castor, about their axles.
    for (link, part, tyre) in [
        ("wheel_left", "Left", "tyre"),
        ("wheel_right", "Right", "tyre"),
        ("caster_wheel", "Roller", "roller"),
    ] {
        let axle = millimetres(sdf, link, "pose");
        let shape = child(sdf, tyre);
        let radius = child(shape, "radius")
            .text()
            .unwrap()
            .parse::<f64>()
            .unwrap()
            * 1000.;
        let width = child(shape, "length")
            .text()
            .unwrap()
            .parse::<f64>()
            .unwrap()
            * 1000.;
        let drawn = bone(part).fold(0_f64, |r, v| {
            r.max((v.at[0] - axle[0]).hypot(v.at[2] - axle[2]))
        });
        near(part, drawn, radius, SIZE);
        let (low, high) = bounds(bone(part));
        near(part, high[1] - low[1], width, SIZE);
        near(part, (high[1] + low[1]) / 2., axle[1], SIZE);
    }

    // Scanner, its cap, bumper.
    let turret = millimetres(sdf, "turret", "pose");
    let (low, high) = bounds(bone("Scanner"));
    let half = millimetres(sdf, "turret", "length")[0] / 2.;
    near("scanner x", (low[0] + high[0]) / 2., turret[0], PLACE);
    near("scanner y", (low[1] + high[1]) / 2., turret[1], PLACE);
    assert!(low[2] >= turret[2] - half - SIZE && high[2] <= turret[2] + half + SIZE);
    let (low, high) = bounds(bone("Cap"));
    near(
        "cap radius",
        high[0].max(-low[0]),
        millimetres(sdf, "cap", "radius")[0],
        SIZE,
    );
    near("cap top", high[2], 92., SIZE);
    let (low, high) = bounds(bone("Bumper"));
    let height = millimetres(sdf, "shell", "length")[0];
    let middle = millimetres(sdf, "shell", "pose")[2];
    near("bumper bottom", low[2], middle - height / 2., PLACE);
    near("bumper top", high[2], middle + height / 2., PLACE);
    near("bumper front", high[0], shell, SIZE);
    assert!(low[0] > -PLACE, "the bumper covers the front half");

    // Brushes.
    let main = millimetres(sdf, "main_brush", "position");
    let width = millimetres(sdf, "main_brush", "width")[0];
    let (low, high) = bounds(bone("Main"));
    near("main brush width", high[1] - low[1], width, PLACE);
    near("main brush x", (low[0] + high[0]) / 2., main[0], PLACE);
    let side = millimetres(sdf, "side_brush", "position");
    let sweep = millimetres(sdf, "side_brush", "sweep_radius")[0];
    let drawn = bone("SideA").fold(0_f64, |r, v| {
        r.max((v.at[0] - side[0]).hypot(v.at[1] - side[1]))
    });
    near("side brush", drawn, sweep, PLACE);
    assert!(bone("SideB").next().is_none(), "one side brush");

    // What the underside shows of the floor sensors and the contacts.
    let below = |colour: u32, x: f64, y: f64, within: f64| {
        all.iter().filter(move |v| {
            v.bone == "Case"
                && v.colour == colour
                && v.at[2] < 15.
                && (v.at[0] - x).hypot(v.at[1] - y) < within
        })
    };
    for sensor in [
        "cliff_front_left",
        "cliff_front_right",
        "cliff_side_left",
        "cliff_side_right",
    ] {
        let p = millimetres(sdf, sensor, "pose");
        let (low, high) = bounds(below(GLASS, p[0], p[1], 2. * PLACE));
        let off = ((low[0] + high[0]) / 2. - p[0]).hypot((low[1] + high[1]) / 2. - p[1]);
        near(sensor, off, 0., PLACE);
    }
    let contacts = child(sdf, "charging_contacts");
    let size = millimetres(contacts, "charging_contacts", "size");
    for contact in ["left", "right"] {
        let p = millimetres(contacts, contact, contact);
        let (low, high) = bounds(below(GOLD, p[0], p[1], 2. * PLACE));
        for k in 0..2 {
            near(contact, (low[k] + high[k]) / 2., p[k], PLACE);
            near(contact, high[k] - low[k], size[k], SIZE);
        }
    }

    // The docking receivers look out through the bumper.
    let receivers = child(sdf, "receivers");
    for receiver in ["front_center", "front_left", "front_right"] {
        let p = millimetres(receivers, receiver, "position");
        let off = bone("Bumper")
            .filter(|v| v.colour == GLASS)
            .map(|v| (0..3).map(|k| (v.at[k] - p[k]).powi(2)).sum::<f64>().sqrt())
            .fold(f64::INFINITY, f64::min);
        near(receiver, off, 0., PLACE);
    }
}
