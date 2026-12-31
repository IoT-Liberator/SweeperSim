// SPDX-License-Identifier: Apache-2.0
//! The readers of a user's files, each given good files changed in many ways.

use crate::{
    description::{mesh_file::Mesh, Robot},
    scene::{command::SceneSpec, floor_relief::Surface, json, mesh::MeshScene},
};
use std::path::{Path, PathBuf};
use sweepersim_mutated_input::Fuzz;

const GRID: &str = "#####..##..#####";

fn tree() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn folder(name: &str) -> PathBuf {
    let path =
        std::env::temp_dir().join(format!("sweepersim-mutated-{name}-{}", std::process::id()));
    std::fs::create_dir_all(&path).unwrap();
    path
}

fn text(input: &[u8]) -> std::borrow::Cow<'_, str> {
    String::from_utf8_lossy(input)
}

#[test]
fn changed_scene_files_and_commands() {
    let scene = format!(
        r#"{{"version":1,"width":4,"height":4,"cell":0.5,"grid":"{GRID}","dockApproach":[1,1,0],"dock":[1,0.5,1.5],
        "dockFile":"dock.sdf","drop":[1,1,1,2],"magneticFieldUt":[20,0,-44],"mesh":"a b.mesh","surface":"s.xml",
        "soft":"f.xml","name":"A \u0041 room","segments":[{{"id":1,"name":"x","x":1,"y":1}}]}}"#
    );
    Fuzz::new("scene JSON").run(&[scene.as_bytes()], |input| {
        let text = text(input);
        if let Ok(command) = json::scene_from_json_in(&text, Path::new("/scenes")) {
            let _ = SceneSpec::parse(&command);
        }
        if let Ok(members) = json::json_members(&text) {
            crate::scene::format::unread(&members);
        }
    });
    let command = format!("lidar 4 4 0.5 1 1 0 {GRID} 1 1 1 2 mesh=a%20b surface=s soft=f dock=1,0.5,1.5,d magneticFieldUt=20,0,-44");
    Fuzz::new("scene command").run(&[command.as_bytes()], |input| {
        let _ = SceneSpec::parse(&text(input));
    });
}

#[test]
fn changed_floor_mesh_surface_and_soft_bodies() {
    let mesh = format!(
        "mesh1 4 4 0.5 {GRID}\n2\n0 0 0 2 0 0 2 2 0\n0 0 0 2 2 0 0 2 0\n1\n0.5 0.5 0 1 0.5 0 1 0.5 0.1\n0\n"
    );
    Fuzz::new("static mesh").run(&[mesh.as_bytes()], |input| {
        let _ = MeshScene::parse(&text(input), 4, 4, 0.5, GRID);
    });
    let surface = r#"<surface width="4" height="4" cell=".5"><tiles zones="AB" x="0" y="0" dx=".4" dy=".2" stagger=".5" depth=".00005" span=".016"/>
        <drain x="1" y="1" drop=".02" polygon="0 0 2 0 2 2 0 2"/><rug x=".5" y=".5" width="1" height="1" rise=".006" edge=".03" texture=".001"/>
        <platform x="1" y="0" width="1" height="1" rise=".010"/><skirting x="1" y="0" x2="1" y2="2" width=".012" height=".06" friction=".4"/>
        <threshold high="right" x="1" y="1" x2="2" y2="1" width=".045" bevel=".015" height=".010" friction=".28"/>
        <glass x="1" y="1" x2="2" y2="1" bottom="0" height="1.9" width=".008"/>
        <region surface="low_pile_carpet" polygon="0 0 1 0 1 1"/></surface>"#;
    Fuzz::new("surface XML").run(&[surface.as_bytes()], |input| {
        let _ = Surface::parse(&text(input), 4, 4, 0.5, GRID, [1.0, 1.0, 0.0]);
    });
    let soft = r#"<soft><sack center="1.40 2 0.25" size="1 1 0.64" floor="0" mass="4"/>
        <upholstery center="3.40 2 0.20" size="1.6 0.8 0.4" thickness="0.022" yaw=".5"/></soft>"#;
    Fuzz::new("soft bodies XML").run(&[soft.as_bytes()], |input| {
        let _ = crate::physics::soft::parse(&text(input));
    });
}

#[test]
fn changed_robot_descriptions() {
    let robots = [
        "robots/s50/robot.sdf",
        "robots/k10-plus/robot.sdf",
        "examples/box-robot/robot.sdf",
    ];
    let robots = robots.map(|path| std::fs::read(tree().join(path)).unwrap());
    let good: Vec<&[u8]> = robots.iter().map(Vec::as_slice).collect();
    Fuzz::new("robot SDF").inputs(1500).run(&good, |input| {
        let text = text(input);
        let _ = Robot::parse(&text);
        if let Ok(document) = roxmltree::Document::parse(&text) {
            let model = document
                .root_element()
                .children()
                .find(|n| n.has_tag_name("model"));
            model.map(crate::description::format::unread);
        }
    });
}

#[test]
fn changed_descriptions_that_include_a_model() {
    let unit = std::fs::read(tree().join("robots/k10-plus/units/first.sdf")).unwrap();
    let beside = tree().join("robots/k10-plus/units/first.sdf");
    let by_name = String::from_utf8(unit.clone())
        .unwrap()
        .replace("../robot.sdf", "model://switchbot_k10_plus");
    let added = by_name.replace(
        "</experimental:params>",
        r#"<sensor element_id="chassis::lds" action="modify"><sim:sector_time action="add">0.001</sim:sector_time></sensor>
           <sensor element_id="chassis" name="extra" type="imu" action="add"/></experimental:params>"#,
    );
    for seed in [&unit, by_name.as_bytes(), added.as_bytes()] {
        let read = crate::description::include::resolve(&text(seed), Some(&beside)).unwrap();
        assert!(read.base.is_some());
        Robot::parse(&read.text).unwrap();
    }
    Fuzz::new("unit SDF").inputs(1500).run(
        &[&unit, by_name.as_bytes(), added.as_bytes()],
        |input| {
            if let Ok(read) = crate::description::include::resolve(&text(input), Some(&beside)) {
                let _ = Robot::parse(&read.text);
            }
        },
    );
}

#[test]
fn changed_station_descriptions() {
    let stations = ["robots/s50/dock.sdf", "robots/k10-plus/dock.sdf"];
    let stations = stations.map(|path| std::fs::read(tree().join(path)).unwrap());
    let good: Vec<&[u8]> = stations.iter().map(Vec::as_slice).collect();
    let file = folder("station").join("dock.sdf");
    let spec = crate::scene::geometry_files::GroundSpec {
        dock: Some(crate::dock::Placement {
            file: file.clone(),
            at: [1.0, 1.0, 0.0],
        }),
        ..Default::default()
    };
    Fuzz::new("station SDF").inputs(1000).run(&good, |input| {
        std::fs::write(&file, input).unwrap();
        let _ = crate::dock::Dock::load_for(
            &spec,
            rapier3d_f64::prelude::Pose::IDENTITY,
            crate::description::s50(),
        );
    });
}

/// A 2 x 2 texture.
fn png() -> Vec<u8> {
    let mut file = Vec::new();
    let mut encoder = png::Encoder::new(&mut file, 2, 2);
    encoder.set_color(png::ColorType::Rgba);
    encoder.set_depth(png::BitDepth::Eight);
    encoder
        .write_header()
        .unwrap()
        .write_image_data(&[200; 16])
        .unwrap();
    file
}

#[test]
fn changed_drawings() {
    let drawing = tree().join("examples/box-robot/robot");
    let manifest = std::fs::read_to_string(drawing.join("scene.json")).unwrap();
    let manifest = manifest.replacen("\"texture\": null", "\"texture\": \"diffuse-0.png\"", 1);
    let data = std::fs::read(drawing.join("mesh.bin")).unwrap();
    let folder = folder("drawing");
    let files = [
        ("scene.json", manifest.into_bytes()),
        ("mesh.bin", data),
        ("diffuse-0.png", png()),
    ];
    for (name, good) in &files {
        std::fs::write(folder.join(name), good).unwrap();
    }
    Mesh::read(&folder, 1, &[]).unwrap();
    for (name, good) in &files {
        Fuzz::new(name).inputs(700).run(&[good], |input| {
            std::fs::write(folder.join(name), input).unwrap();
            let _ = Mesh::read(&folder, 1, &[]);
        });
        std::fs::write(folder.join(name), good).unwrap();
    }
}

#[test]
fn changed_slam_records() {
    use crate::slam::record;
    let mut packet = [0; record::PACKET];
    packet[..2].copy_from_slice(&[0xfa, 0xa0]);
    Fuzz::new("LiDAR packet").run(&[&packet], |input| {
        let mut raw = [0; record::PACKET];
        let length = input.len().min(record::PACKET);
        raw[..length].copy_from_slice(&input[..length]);
        let _ = record::decode_packet(&raw, 1, [0; 4]);
    });
    let good = crate::slam::record::tests::written();
    record::read(&good).unwrap();
    Fuzz::new("SLAM record").run(&[good.as_bytes()], |input| {
        let _ = record::read(&text(input));
    });
}
