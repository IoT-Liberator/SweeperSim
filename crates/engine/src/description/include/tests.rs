// SPDX-License-Identifier: Apache-2.0
use super::*;
use crate::description::{resolve_value, Model, Robot};

const BOX: &str = include_str!("../../../../../examples/box-robot/robot.sdf");

/// A unit's file of the box robot with these parameters.
fn unit(uri: &str, params: &str) -> String {
    format!(
        r#"<sdf version="1.9" xmlns:sim="urn:iot-liberator:sim" xmlns:experimental="http://sdformat.org/schemas/experimental">
  <model name="box"><include><uri>{uri}</uri><experimental:params>{params}</experimental:params></include></model>
</sdf>"#
    )
}

/// The box robot with a scanner and an IMU to change, in a folder of its own.
fn tree(name: &str) -> (PathBuf, String) {
    let folder =
        std::env::temp_dir().join(format!("sweepersim-unit-{name}-{}", std::process::id()));
    std::fs::create_dir_all(folder.join("units")).unwrap();
    let model = BOX
        .replacen("model name=\"box_robot\"", "model name=\"box\"", 1)
        .replacen(
            "<link name=\"chassis\">",
            "<link name=\"chassis\">\n      <sensor name=\"imu\" type=\"imu\"><imu><angular_velocity><z><noise><bias_mean>0</bias_mean></noise></z></angular_velocity></imu></sensor>",
            1,
        );
    std::fs::write(folder.join("robot.sdf"), &model).unwrap();
    (folder, model)
}

fn read(folder: &Path, params: &str) -> Result<Resolved, Error> {
    let file = folder.join("units/a.sdf");
    std::fs::write(&file, unit("../robot.sdf", params)).unwrap();
    resolve(&unit("../robot.sdf", params), Some(&file))
}

const BIAS: &str = r#"<sensor element_id="chassis::imu" action="modify"><imu><angular_velocity><z><noise>
    <bias_mean sim:uncertainty="0.001" sim:tolerance="-0.02 0.02" sim:source="a &gt; b">0.01</bias_mean>
  </noise></z></angular_velocity></imu></sensor>
  <joint element_id="drive_left" action="modify"><sim:encoder><sim:ticks_per_wheel_revolution>601</sim:ticks_per_wheel_revolution></sim:encoder></joint>"#;

#[test]
fn a_unit_gives_the_tree_of_the_model_edited_by_hand() {
    let (folder, model) = tree("same");
    let resolved = read(&folder, BIAS).unwrap();
    let ticks = model
        .split("<sim:ticks_per_wheel_revolution>")
        .nth(1)
        .and_then(|rest| rest.split('<').next())
        .unwrap();
    let by_hand = model
        .replacen("<bias_mean>0</bias_mean>", "<bias_mean>0.01</bias_mean>", 1)
        .replacen(
            &format!("<sim:ticks_per_wheel_revolution>{ticks}<"),
            "<sim:ticks_per_wheel_revolution>601<",
            1,
        );
    assert_eq!(resolved.text, by_hand);
    assert_eq!(resolved.base, Some(Base::Folder(folder.join("units/.."))));
    let shown: Vec<_> = resolved
        .changes
        .iter()
        .map(|c| (c.path.as_str(), c.from.as_deref(), c.to.as_str()))
        .collect();
    assert_eq!(
        shown,
        [
            (
                "sensor chassis::imu/imu/angular_velocity/z/noise/bias_mean",
                Some("0"),
                "0.01"
            ),
            (
                "joint drive_left/sim:encoder/sim:ticks_per_wheel_revolution",
                Some(ticks),
                "601"
            ),
        ]
    );
    // And through the one place that reads files.
    let chosen = resolve_value(folder.join("units/a.sdf").to_str().unwrap()).unwrap();
    let hand = Robot::parse(&by_hand).unwrap();
    assert_eq!(chosen.robot.model, hand.model);
    assert_eq!(chosen.text(), by_hand);
}

#[test]
fn an_added_element_goes_where_it_is_said() {
    let (folder, _) = tree("add");
    let resolved = read(
        &folder,
        r#"<joint element_id="drive_left" action="modify"><sim:note action="add">1</sim:note></joint>
           <sensor element_id="chassis" name="second" type="imu" action="add"><update_rate>50</update_rate></sensor>"#,
    )
    .unwrap();
    let model = Model::parse(&resolved.text).unwrap();
    let second = model.sensors.iter().find(|s| s.name == "second").unwrap();
    assert_eq!(second.update_rate, Some(50.0));
    assert!(resolved.text.contains("<sim:note>1</sim:note></joint>"));
    assert!(resolved.changes.iter().all(|c| c.from.is_none()));
}

#[test]
fn what_is_not_read_is_refused_by_its_path() {
    let (folder, _) = tree("refused");
    let imu = |inner: &str| {
        format!(r#"<sensor element_id="chassis::imu" action="modify">{inner}</sensor>"#)
    };
    for (params, said) in [
        (
            r#"<sensor element_id="chassis::nose" action="modify"/>"#.to_string(),
            "experimental:params/sensor chassis::nose: the model has no \"nose\" there",
        ),
        (
            r#"<link element_id="chassis::imu" action="modify"/>"#.into(),
            "has no \"imu\"",
        ),
        (
            r#"<sensor element_id="chassis::imu" action="remove"/>"#.into(),
            "only modify and add",
        ),
        (
            imu("<update_rate>5</update_rate>"),
            "sensor chassis::imu/update_rate: the model has no such element",
        ),
        (
            imu(r#"<imu><angular_velocity action="add"/></imu>"#),
            "sensor chassis::imu/imu/angular_velocity: action",
        ),
        (imu(r#"<imu kind="x"/>"#), "unknown attribute kind"),
        (imu("<imu>5</imu>"), "holds elements"),
        (imu(r#"<imu action="add"/>"#), "has one already"),
        (BIAS.repeat(2), "changed twice"),
    ] {
        let why = read(&folder, &params).unwrap_err().to_string();
        assert!(why.contains(said), "{why} does not say {said}");
    }
}

#[test]
fn only_one_model_beside_or_above_is_included() {
    let (folder, model) = tree("include");
    let file = folder.join("units/a.sdf");
    let refused = |uri: &str| {
        std::fs::write(&file, unit(uri, "")).unwrap();
        let why = resolve_value(file.to_str().unwrap()).unwrap_err();
        format!("{why:#}")
    };
    for (uri, said) in [
        ("http://example.org/robot.sdf", "expected model://NAME"),
        ("/robot.sdf", "expected model://NAME"),
        ("sub/robot.sdf", "expected model://NAME"),
        ("..", "expected model://NAME"),
        ("../missing.sdf", "model/include/uri: ../missing.sdf"),
        ("a.sdf", "includes itself"),
        ("model://nothing", "not a built-in model"),
    ] {
        let why = refused(uri);
        assert!(why.contains(said), "{uri}: {why}");
    }
    std::fs::write(folder.join("units/b.sdf"), unit("a.sdf", "")).unwrap();
    assert!(refused("b.sdf").contains("includes another model in turn"));
    std::fs::write(
        folder.join("other.sdf"),
        model.replace("name=\"box\"", "name=\"tin\""),
    )
    .unwrap();
    assert!(refused("../other.sdf").contains("give it the same name"));
    // Nothing beside the include, and no include outside a model.
    let extra = unit("../robot.sdf", "").replace("</include>", "</include><static>true</static>");
    let why = resolve(&extra, Some(&file)).unwrap_err().to_string();
    assert!(why.contains("model/static"), "{why}");
    let bare = "<sdf><include><uri>a.sdf</uri></include></sdf>";
    assert!(resolve(bare, None).is_err());
}

#[test]
fn a_file_kept_anywhere_names_a_built_in_model() {
    let folder = std::env::temp_dir().join(format!("sweepersim-unit-own-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = folder.join("mine.sdf");
    let text = unit(
        "model://Switchbot-K10-Plus",
        r#"<sensor element_id="chassis::lds" action="modify"><sim:beam_elevation_deg>0.5</sim:beam_elevation_deg></sensor>"#,
    )
    .replace("name=\"box\"", "name=\"switchbot_k10_plus\"");
    std::fs::write(&file, text).unwrap();
    let chosen = resolve_value(file.to_str().unwrap()).unwrap();
    assert_eq!(chosen.base, Some(Base::BuiltIn("k10-plus")));
    assert_eq!(chosen.robot.scanner().elevation, 0.5_f64.to_radians());
    // The built-in drawing is found, not the shapes.
    let drawn = |value: &Path| crate::view::robot_model(value, None).unwrap();
    let robots = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
    let own = drawn(&file);
    let shipped = drawn(&robots.join("k10-plus/robot.sdf"));
    assert_eq!(own.fault, None);
    assert_eq!(own.robot.data, shipped.robot.data);
}

/// The one measured robot that is kept: it is read, it changes what it says
/// and nothing else, and `names --robot` shows it.
#[test]
fn the_measured_k10_plus_is_the_model_with_its_own_figures() {
    let robots = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/k10-plus");
    let file = robots.join("units/first.sdf");
    let file = file.to_str().unwrap();
    let own = resolve_value(file).unwrap();
    let nominal = resolve_value("switchbot_k10_plus").unwrap();
    assert_eq!(own.changes.len(), 6);
    assert_eq!(own.robot.scanner().zero_error, (-0.3_f64).to_radians());
    assert_eq!(nominal.robot.scanner().zero_error, 0.0);
    // The bearings of the old description, `zero=123.7` on the scanner: the
    // module's angle 0.9 * bin, clockwise from that zero.
    for bin in 0..400 {
        let old = -(123.7 + 0.9 * bin as f64).to_radians();
        let new = own.robot.scanner().beam_angle(bin, 0.0);
        assert!((new - old).abs() < 1e-12, "bin {bin}: {new} {old}");
    }
    assert_eq!(own.robot.scanner().elevation, 0.96_f64.to_radians());
    assert_eq!(nominal.robot.scanner().elevation, 1.0_f64.to_radians());
    let imu = own.robot.model.sensors.iter().find_map(|s| s.imu).unwrap();
    assert_eq!(imu.gyro_bias_mean, [0.0, 0.0, 0.0192]);
    assert_eq!(imu.gyro_bias_stddev, [0.0087, 0.0087, 0.0]);
    assert_eq!(imu.accel_bias_mean, [0.0, -0.0735, 0.0]);
    let names = crate::host::firmware_names(Some(file)).unwrap();
    assert!(
        names.contains("sensor chassis::lds/sim:beam_elevation_deg: 1.0 -> 0.96\n"),
        "{names}"
    );
    assert!(crate::host::unread_members(None, Some(file)).is_empty());
}

/// The measured S50: what it changes, and that the two figures that belong
/// together are both there.
#[test]
fn the_measured_s50_is_the_model_with_its_own_figures() {
    let robots = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots/s50");
    let file = robots.join("units/first.sdf");
    let own = resolve_value(file.to_str().unwrap()).unwrap();
    let nominal = resolve_value("roborock_s50").unwrap();
    assert_eq!(own.changes.len(), 11);
    // The factory trims of one pair of compass chips; the model has none.
    let trims = |robot: &crate::description::Robot| {
        let sensors = robot.model.sensors.iter();
        sensors
            .filter_map(|s| s.qmc.as_ref().map(|q| q.trim))
            .collect::<Vec<_>>()
    };
    assert_eq!(trims(&own.robot), [[0, 1, 0], [0, -3, 15]]);
    assert_eq!(trims(&nominal.robot), [[0; 3]; 2]);
    assert_eq!(own.robot.scanner().zero_error, 0.7_f64.to_radians());
    assert_eq!(nominal.robot.scanner().zero_error, 0.0);
    let imu = |robot: &crate::description::Robot| {
        let found = robot
            .model
            .sensors
            .iter()
            .find(|s| s.imu.is_some())
            .unwrap();
        (found.imu.unwrap(), found.clock_error)
    };
    let (mine, clock) = imu(&own.robot);
    assert_eq!((mine.gyro_scale_error, clock), ([0.0, 0.0, -0.013], 0.015));
    assert_eq!(mine.accel_bias_mean, [-0.1275, -0.2452, 0.1471]);
    assert_eq!(mine.accel_bias_stddev, [0.0; 3]);
    let (model, clock) = imu(&nominal.robot);
    assert_eq!((model.gyro_scale_error, clock), ([0.0; 3], 0.0));
}

/// A unit's own latency takes the model's place, one it does not give stays,
/// and a model without any has none.
#[test]
fn a_unit_may_give_its_own_latency() {
    let robots = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../robots");
    let latency = |model: &Model| {
        let sensors = &model.sensors;
        sensors.iter().find(|s| s.imu.is_some()).unwrap().latency
    };
    let folder = std::env::temp_dir().join(format!("sweepersim-late-{}", std::process::id()));
    std::fs::create_dir_all(&folder).unwrap();
    let file = folder.join("mine.sdf");
    let text = unit(
        "model://roborock-s50",
        r#"<sensor element_id="chassis::imu" action="modify"><imu><angular_velocity>
           <sim:latency sim:uncertainty="0.004" sim:source="a measurement">0.031</sim:latency>
           </angular_velocity></imu></sensor>"#,
    )
    .replace("name=\"box\"", "name=\"roborock_s50\"");
    std::fs::write(&file, text).unwrap();
    let own = resolve_value(file.to_str().unwrap()).unwrap();
    assert_eq!(latency(&own.robot.model), [0.031, 0.0]);
    for (name, total) in [("s50", 0.025), ("k10-plus", 0.04)] {
        for path in ["robot.sdf", "units/first.sdf"] {
            let file = robots.join(name).join(path);
            let found = resolve_value(file.to_str().unwrap()).unwrap();
            assert_eq!(latency(&found.robot.model), [total, 0.0], "{name}/{path}");
        }
    }
    let (folder, _) = tree("late");
    let without = read(&folder, "").unwrap();
    assert_eq!(latency(&Model::parse(&without.text).unwrap()), [0.0; 2]);
}
