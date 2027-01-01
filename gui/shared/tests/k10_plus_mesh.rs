// SPDX-License-Identifier: Apache-2.0
//! The K10+ is drawn where its description says it is. The maker's size and the
//! sizes of the moving parts hold to a millimetre; places taken from
//! photographs to the 8 mm that `robots/k10-plus/physics.md` gives.
use roxmltree::{Document, Node};
use std::{fs, path::Path};
use sweepersim_engine::{session::Removable, view::Mesh};

const PLACE: f64 = 8.;
const SIZE: f64 = 1.;
/// Materials of the drawing that stand for optics and for contact metal.
const RECEIVER_GLASS: u32 = 0x0c0d13;
const FLOOR_GLASS: u32 = 0x101117;
const GOLD: u32 = 0xd6ac74;
/// The colour of the mop cloth.
const CLOTH: u32 = 0xeceeea;
/// Height below which the drawing shows the floor sensors' windows.
const UNDERSIDE: f64 = 25.;

type Point = [f64; 3];

struct Vertex {
    at: Point,
    bone: String,
    colour: u32,
    bristles: bool,
}

/// The removable parts that are on: bin, cloth, tank.
type Fitted = [bool; 3];

/// What is drawn of the K10+ with `fitted` on it.
fn mesh(folder: &Path, fitted: Fitted) -> Vec<Vertex> {
    let mesh = Mesh::read(folder, 5, &Removable::ALL).unwrap();
    let word = |bytes: &[u8], at: usize| <[u8; 4]>::try_from(&bytes[at..at + 4]).unwrap();
    let mut out = Vec::new();
    for part in mesh.manifest.parts.iter().filter(|part| part.drawn(fitted)) {
        let colour = mesh.manifest.materials[part.material].color;
        let colour = colour[..3]
            .iter()
            .fold(0, |all, &c| all << 8 | (c * 255.).round() as u32);
        for i in part.first_index..part.first_index + part.index_count {
            let index = u32::from_le_bytes(word(mesh.indices(), 4 * i)) as usize;
            out.push(Vertex {
                at: std::array::from_fn(|k| {
                    f32::from_le_bytes(word(mesh.vertices(), 32 * index + 4 * k)).into()
                }),
                bone: part.bone.clone(),
                colour,
                bristles: part.bristles,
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
    // As a run starts: the bin on, no cloth.
    let all = mesh(&robot.join("robot"), [true, false, false]);
    let bone = |name: &'static str| all.iter().filter(move |v| v.bone == name);

    // The maker's size.
    let shell = millimetres(sdf, "shell", "radius")[0];
    let body = all
        .iter()
        .filter(|v| v.bone == "Case" || v.bone == "Bumper");
    let (across, reach) = body.fold((0_f64, 0_f64), |(a, r), v| {
        (a.max(v.at[1].abs()), r.max(v.at[0].hypot(v.at[1])))
    });
    near("radius across", across, shell, SIZE);
    // At the rear the dust bin's release stands proud of that circle.
    near("reach", reach, shell, 2. * SIZE);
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
    let cap = millimetres(sdf, "lds_cap", "pose");
    let radius = millimetres(sdf, "cap", "radius")[0];
    near("cap radius", (high[0] - low[0]) / 2., radius, SIZE);
    near("cap x", (low[0] + high[0]) / 2., cap[0], SIZE);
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
    // The cleaning width is the bristles'; the roller's ends reach further.
    let (first, last) = bounds(bone("Main").filter(|v| v.bristles));
    near("main brush width", last[1] - first[1], width, PLACE);
    near("main brush x", (low[0] + high[0]) / 2., main[0], PLACE);
    let side = millimetres(sdf, "side_brush", "position");
    let sweep = millimetres(sdf, "side_brush", "sweep_radius")[0];
    let drawn = bone("SideA").fold(0_f64, |r, v| {
        r.max((v.at[0] - side[0]).hypot(v.at[1] - side[1]))
    });
    near("side brush", drawn, sweep, PLACE);
    assert!(bone("SideB").next().is_none(), "one side brush");

    // What the underside shows of the floor sensors.
    let below = |colour: u32, x: f64, y: f64, within: f64| {
        all.iter().filter(move |v| {
            v.bone == "Case"
                && v.colour == colour
                && v.at[2] < UNDERSIDE
                && (v.at[0] - x).hypot(v.at[1] - y) < within
        })
    };
    let sensors = ["cliff_left", "cliff_front", "cliff_right"]
        .map(|name| (name, millimetres(sdf, name, "pose")));
    for (sensor, p) in &sensors {
        let (low, high) = bounds(below(FLOOR_GLASS, p[0], p[1], 2. * PLACE));
        let off = ((low[0] + high[0]) / 2. - p[0]).hypot((low[1] + high[1]) / 2. - p[1]);
        near(sensor, off, 0., PLACE);
    }
    // And no window of a sensor the robot does not have.
    for v in all
        .iter()
        .filter(|v| v.bone == "Case" && v.colour == FLOOR_GLASS && v.at[2] < UNDERSIDE)
    {
        let nearest = sensors
            .iter()
            .map(|(_, p)| (v.at[0] - p[0]).hypot(v.at[1] - p[1]));
        let nearest = nearest.fold(f64::INFINITY, f64::min);
        assert!(
            nearest < 2. * PLACE,
            "a window no sensor looks through at {:?}",
            v.at
        );
    }

    // The two charging bars on the rear face: width across the way each faces,
    // height upright.
    let contacts = child(sdf, "charging_contacts");
    let size = millimetres(contacts, "charging_contacts", "size");
    for contact in ["left", "right"] {
        let p = millimetres(contacts, contact, contact);
        let yaw = p[3] / 1000.;
        let bar = all.iter().filter(|v| {
            v.bone == "Case"
                && v.colour == GOLD
                && (v.at[0] - p[0]).hypot(v.at[1] - p[1]) < 2. * PLACE
        });
        let turned: Vec<Vertex> = bar
            .map(|v| {
                let [x, y] = [v.at[0] - p[0], v.at[1] - p[1]];
                let out = x * yaw.cos() + y * yaw.sin();
                let across = y * yaw.cos() - x * yaw.sin();
                Vertex {
                    at: [across, v.at[2] - p[2], out],
                    bone: v.bone.clone(),
                    colour: v.colour,
                    bristles: v.bristles,
                }
            })
            .collect();
        let (low, high) = bounds(turned.iter());
        for k in 0..2 {
            near(contact, (low[k] + high[k]) / 2., 0., PLACE);
            near(contact, high[k] - low[k], size[k], SIZE);
        }
        near(contact, high[2], 0., PLACE);
    }

    // The docking receivers look out through the bumper: two behind the front
    // window, one behind the slot on the right.
    let receivers = child(sdf, "receivers");
    for receiver in ["front_left", "front_right", "right_side"] {
        let p = millimetres(receivers, receiver, "position");
        let off = bone("Bumper")
            .filter(|v| v.colour == RECEIVER_GLASS)
            .map(|v| (0..3).map(|k| (v.at[k] - p[k]).powi(2)).sum::<f64>().sqrt())
            .fold(f64::INFINITY, f64::min);
        near(receiver, off, 0., PLACE);
    }
}

/// The cloth and its plate lie under the body where the description's mop is,
/// and the dust bin goes with everything of it.
#[test]
fn the_drawing_shows_what_is_fitted() {
    let robot = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/k10-plus");
    let text = fs::read_to_string(robot.join("robot.sdf")).unwrap();
    let document = Document::parse(&text).unwrap();
    let sdf = document.root_element();
    let drawn = |fitted| mesh(&robot.join("robot"), fitted);

    let cloth = |v: &&Vertex| v.colour == CLOTH && v.at[2] < SIZE * 8.;
    assert!(
        drawn([true, false, false]).iter().find(cloth).is_none(),
        "no cloth yet"
    );
    let mopping = drawn([true, true, false]);
    let (low, high) = bounds(mopping.iter().filter(cloth));
    let mop = millimetres(sdf, "mop_module", "position");
    near("cloth underside", low[2], mop[2], PLACE);
    assert!(
        (low[0]..high[0]).contains(&mop[0]) && (low[1]..high[1]).contains(&mop[1]),
        "{low:?} {high:?}"
    );
    near("cloth centred", (low[1] + high[1]) / 2., mop[1], SIZE);
    let shell = millimetres(sdf, "shell", "radius")[0];
    assert!(low[0] > -shell && high[1] < shell, "under the body");

    // The bin is what stands this far back above the floor's height.
    let bin = |v: &&Vertex| v.at[0] < -120. && v.at[2] > 20.;
    assert!(drawn([true, false, false]).iter().find(bin).is_some());
    for cloth_on in [false, true] {
        assert!(
            drawn([false, cloth_on, false]).iter().find(bin).is_none(),
            "the bin is off"
        );
    }
}
