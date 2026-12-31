// SPDX-License-Identifier: Apache-2.0
use super::*;

// These three fixtures have known mass distributions and the same floor surfaces.
// The registry-wide checks iterate BUILT_INS instead.
const MJSTG1: &str = include_str!("../../../../robots/mjstg1/robot.sdf");
const S6_PURE: &str = include_str!("../../../../robots/s6-pure/robot.sdf");
const CHASSIS_FIXTURES: [&str; 3] = [BUILT_IN, MJSTG1, S6_PURE];

fn sdf(name: &str) -> String {
    format!("{}/../../robots/{name}", env!("CARGO_MANIFEST_DIR"))
}

#[test]
fn revision_strap_must_fit_the_two_pins() {
    let wrong = BUILT_IN.replace("<sim:revision>0", "<sim:revision>4");
    assert!(Robot::parse(&wrong).is_err());
}

#[test]
fn a_scanner_of_more_samples_than_a_scan_holds_is_refused() {
    for count in ["360", "1"] {
        let many = BUILT_IN.replacen(
            &format!("<samples>{count}</samples>"),
            "<samples>4000000000</samples>",
            1,
        );
        let why = Robot::parse(&many).map(|_| ()).unwrap_err();
        assert!(why.to_string().contains("4096"), "{why}");
    }
}

#[test]
fn built_in_ids_are_the_sdf_model_names_in_any_spelling() {
    for (id, text) in BUILT_INS {
        assert_eq!(Robot::parse(text).unwrap().name, id);
        for spelling in [
            id.to_string(),
            id.replace('_', "-"),
            id.to_uppercase(),
            id.replace('_', "-").to_uppercase(),
            {
                let mut mixed = id.replace('_', "-");
                mixed[..1].make_ascii_uppercase();
                mixed
            },
        ] {
            let chosen = resolve_value(&spelling).unwrap();
            assert_eq!(
                (chosen.id(), chosen.source.as_str()),
                (id, format!("builtin:{id}").as_str()),
                "{spelling}"
            );
        }
    }
}

#[test]
fn all_embedded_models_parse_through_the_resolver() {
    assert_eq!(BUILT_INS.len(), sweepersim_robot_catalog::ROBOTS.len());
    for (id, _) in BUILT_INS {
        assert_eq!(resolve_value(id).unwrap().id(), id);
    }
}

#[test]
fn a_file_path_loads_that_file() {
    let path = sdf("s6-pure/robot.sdf");
    let chosen = resolve_value(&path).unwrap();
    assert_eq!(
        (chosen.id(), chosen.source.as_str()),
        ("roborock_s6_pure", path.as_str())
    );
    // The file of an embedded model is that model.
    let same = resolve_value(&sdf("s50/robot.sdf")).unwrap();
    assert_eq!(same.text(), resolve_value("roborock-s50").unwrap().text());
    assert_ne!(same.text(), chosen.text());
}

#[test]
fn a_path_that_looks_like_an_id_is_a_file_first() {
    let dir = std::env::temp_dir().join(format!("robot-resolve-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("roborock_s50.sdf");
    std::fs::write(&file, include_str!("../../../../robots/mjstg1/robot.sdf")).unwrap();
    let path = file.to_str().unwrap();
    assert_eq!(resolve_value(path).unwrap().id(), "xiaomi_mijia_g1_mjstg1");
    // Without separator or suffix, ids come first even if a file would match.
    assert_eq!(
        resolve_value("roborock_s50").unwrap().source,
        "builtin:roborock_s50"
    );
    assert_eq!(
        resolve_value("builtin:roborock_s50").unwrap().source,
        "builtin:roborock_s50"
    );
    // A path-like value naming no file is not an id either.
    assert!(resolve_value("roborock_s50.sdf")
        .unwrap_err()
        .to_string()
        .contains("not an existing file"));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn unknown_values_name_both_readings() {
    let e = resolve_value("nonsense").unwrap_err();
    assert_eq!(
        e.to_string(),
        format!(
            "robot model nonsense: not a built-in model ({}) and not an existing file",
            sweepersim_robot_catalog::ROBOTS.map(|r| r.name).join(", ")
        )
    );
    assert!(resolve_value("no/such/file.sdf")
        .unwrap_err()
        .to_string()
        .contains("not an existing file"));
}

#[test]
fn a_broken_file_reports_its_name_and_the_parser_message() {
    let dir = std::env::temp_dir().join(format!("robot-broken-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("broken.sdf");
    std::fs::write(
        &file,
        BUILT_IN.replace("<effort>0.65</effort>", "<effort>strong</effort>"),
    )
    .unwrap();
    let path = file.to_str().unwrap();
    let e = resolve_value(path).unwrap_err();
    assert!(
        e.to_string().starts_with(&format!("robot model {path}: "))
            && e.to_string().len() > path.len() + 20,
        "{e}"
    );
    std::fs::write(&file, "not xml").unwrap();
    assert!(resolve_value(path)
        .unwrap_err()
        .to_string()
        .starts_with(&format!("robot model {path}: ")));
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn the_help_rule_names_every_built_in() {
    for (id, _) in BUILT_INS {
        assert!(RULE.contains(id));
    }
}

#[test]
fn builtin_model_ids_list_the_built_ins_default_first() {
    assert!(builtin_model_ids().starts_with(&[
        "roborock_s50",
        "roborock_s6_pure",
        "xiaomi_mijia_g1_mjstg1"
    ]));
    assert_eq!(
        builtin_model_ids().len(),
        sweepersim_robot_catalog::ROBOTS.len()
    );
    for id in builtin_model_ids() {
        assert_eq!(resolve_value(id).unwrap().id(), *id);
    }
}

#[test]
fn the_help_rule_names_exactly_the_builtin_model_ids() {
    let mut named: Vec<&str> = RULE
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .filter(|t| t.contains('_') && t.chars().any(|c| c.is_ascii_alphanumeric()))
        .collect();
    let mut ids = builtin_model_ids().to_vec();
    named.sort_unstable();
    ids.sort_unstable();
    assert_eq!(named, ids);
}

#[test]
fn the_s50_model_gives_the_values_the_firmware_expects() {
    let robot = Robot::parse(BUILT_IN).unwrap();
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} vs {b}");
    assert_eq!(robot.name, "roborock_s50");
    // 262 pulses over the 0.220 m circumference of a 70 mm wheel.
    assert!((robot.pitch - 0.220 / 262.0).abs() < 1e-6);
    near(robot.radius, 0.1765);
    near(robot.shell_x, 0.0);
    assert_eq!(
        robot.cliff,
        [
            [0.155, 0.047],
            [0.155, -0.047],
            [0.061, 0.150],
            [0.061, -0.150]
        ]
    );
    let scanner = robot.lidar.unwrap();
    assert_eq!(
        (scanner.forward, scanner.range_min, scanner.range),
        (0.031, 0.15, 6.0)
    );
    assert_eq!((scanner.hz, scanner.bins), (5.0, 360));
    // Lens offset and sector timing from interoperability analysis.
    assert_eq!(
        (scanner.lens[0], scanner.lens[1].to_degrees()),
        (0.020, 7.0)
    );
    assert_eq!(scanner.sector_time, 512e-6);
    assert_eq!(scanner.phase, lidar::DEFAULT_PHASE);
    let model = &robot.model;
    assert_eq!(
        model.floor_friction[0],
        ("laminate_wood".into(), [0.70, 0.60])
    );
    near(model.bumper_trigger, 0.0045);
    assert_eq!(model.encoder_ticks, [262.0; 2]);
}

#[test]
fn a_description_says_where_bin_zero_points() {
    let turned = BUILT_IN.replace(
        "<sim:phase_deg>98.4</sim:phase_deg>",
        "<sim:phase_deg>-90</sim:phase_deg>",
    );
    assert_eq!(
        Robot::parse(&turned).unwrap().lidar.unwrap().phase,
        (-90_f64).to_radians()
    );
}

#[test]
fn wheel_current_and_torque_match_both_drive_joints_at_reference_voltage() {
    let robot = Robot::parse(BUILT_IN).unwrap();
    let m = robot.model.wheel_motor.unwrap();
    assert_eq!(robot.motor_feedback.unwrap().wheel_counts, None);
    let v = m.reference_v;
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-10, "{a} vs {b}");
    for name in ["drive_left", "drive_right"] {
        let drive = joint(&robot.model, name);
        near(
            m.current(1., v, 0.) * m.torque_nm_per_a,
            drive.effort.unwrap(),
        );
        near(-m.current(0., v, 1.) * m.torque_nm_per_a, drive.damping);
        let free = (drive.effort.unwrap() - drive.friction) / drive.damping;
        near(m.current(1., v, free), 0.20);
        near(m.current(1., v, free) * m.torque_nm_per_a, drive.friction);
        near(m.current(-1., v, -free), -0.20);
        near(m.current(1., v, v / m.back_emf_v_per_rad_s), 0.);
    }
    near(m.current(2., v, 0.), 1.30);
    near(m.current(-2., v, 0.), -1.30);
    near(m.current(0.5, 12., 0.), 0.50);
    assert!(m.current(-0.5, v, 3.) < m.current(-0.5, v, 0.));
}

#[test]
fn wheel_motor_parameters_come_from_the_description_and_measured_counts_stand_without_one() {
    for text in [MJSTG1, S6_PURE] {
        assert!(Robot::parse(text).unwrap().model.wheel_motor.is_none());
    }
    let custom = BUILT_IN.replace("resistance_ohm>12<", "resistance_ohm>10<");
    let motor = Robot::parse(&custom).unwrap().model.wheel_motor.unwrap();
    assert_eq!(motor.current(1., 12., 0.), 1.2);
    let broken = BUILT_IN.replace("resistance_ohm>12<", "resistance_ohm>0<");
    assert!(Robot::parse(&broken)
        .unwrap_err()
        .to_string()
        .contains("resistance_ohm"));
    let broken = BUILT_IN.replace("current_ma>1320", "current_ma>0");
    assert!(Robot::parse(&broken)
        .unwrap_err()
        .to_string()
        .contains("current_ma"));
    let unmodelled = BUILT_IN.replace("sim:wheel_motor", "sim:unused").replace(
        "<sim:motor_feedback>",
        "<sim:motor_feedback><sim:wheel_counts>500 940</sim:wheel_counts>",
    );
    let robot = Robot::parse(&unmodelled).unwrap();
    assert!(robot.model.wheel_motor.is_none());
    assert_eq!(
        robot.motor_feedback.unwrap().wheel_counts,
        Some([500., 940.])
    );
}

#[test]
fn cleaning_parameters_are_optional_and_reject_invalid_loads() {
    let parsed = |xml: &str| Robot::parse(xml).unwrap().motor_feedback.unwrap();
    let unmodelled = BUILT_IN.replace("sim:rotor_dynamics", "sim:unused");
    assert!(parsed(&unmodelled).cleaning.is_none());
    let spec = parsed(BUILT_IN).cleaning.unwrap();
    assert!((spec.speed[0] * spec.pulses_per_turn / std::f64::consts::TAU - 1800.).abs() < 1e-9);
    let bad = BUILT_IN.replace("restriction>0<", "restriction>1.1<");
    assert!(Robot::parse(&bad)
        .unwrap_err()
        .to_string()
        .contains("rotor_dynamics"));
    let bad = BUILT_IN.replace("stall_a>3.0", "stall_a>0.1");
    assert!(Robot::parse(&bad)
        .unwrap_err()
        .to_string()
        .contains("rotor_dynamics"));
    for text in [MJSTG1, S6_PURE] {
        assert!(Robot::parse(text)
            .unwrap()
            .motor_feedback
            .and_then(|m| m.cleaning)
            .is_none());
    }
}

#[test]
fn switches_follow_the_board_description_and_joint_travel() {
    let custom = BUILT_IN
        .replace(
            ">-0.012</sim:wheel_drop_switch_trigger>",
            ">-0.010</sim:wheel_drop_switch_trigger>",
        )
        .replace(
            ">0.0015</sim:trigger_displacement>",
            ">0.002</sim:trigger_displacement>",
        );
    let robot = Robot::parse(&custom).unwrap();
    assert!(robot.switches.is_some());
    assert_eq!(robot.model.wheel_drop_trigger, [-0.010; 2]);
    assert_eq!(robot.model.lds_cap_trigger, Some(0.002));
    assert!(Robot::parse(&BUILT_IN.replace("PC13", "PC16")).is_err());
    for text in [MJSTG1, S6_PURE] {
        assert!(Robot::parse(text).unwrap().switches.is_none());
    }
}

#[test]
fn only_the_s50_wires_the_wall_follow_sensor_to_the_mcu() {
    let robot = Robot::parse(BUILT_IN).unwrap();
    let sensor = robot
        .model
        .sensors
        .iter()
        .find(|s| s.name == "wall_follow")
        .unwrap();
    let (range, response) = (
        sensor.lidar.map(|l| l.range[1]),
        sensor.wall.clone().unwrap(),
    );
    assert_eq!(range, Some(0.055));
    assert_eq!(response.counts[..3], [4096.0, 3415.0, 2886.0]);
    assert_eq!(
        (response.spacing, response.miss, response.near),
        (5.0, 1023.0 as u16, 3415)
    );
    assert_eq!(response.edge_radius, Some(0.175));
    assert_eq!(sensor.pose[..2], [0.03918, -0.16021]);
    for text in [MJSTG1, S6_PURE] {
        assert!(Robot::parse(text)
            .unwrap()
            .model
            .sensors
            .iter()
            .all(|s| s.wall.is_none()));
    }
    // A curve that does not fall is refused.
    let broken = BUILT_IN.replace("4096 3415", "3415 4096");
    assert!(Robot::parse(&broken)
        .unwrap_err()
        .to_string()
        .contains("falling counts"));
}

#[test]
fn qmc_characteristics_and_seed_are_per_sensor() {
    let custom = BUILT_IN
        .replacen("24345</sim:noise_seed>", "0x5F19</sim:noise_seed>", 1)
        .replacen(
            "0.2 0.2 2</sim:noise_rms_ut>",
            "1 2 3</sim:noise_rms_ut>",
            1,
        )
        .replacen("2400</sim:min_mv>", "2600</sim:min_mv>", 1);
    let robot = Robot::parse(&custom).unwrap();
    let mut parts = robot.model.sensors.iter().filter_map(|s| s.qmc.clone());
    let right = parts.next().unwrap();
    let left = parts.next().unwrap();
    assert_eq!((right.seed, left.seed), (24345, 24346));
    assert_eq!(right.noise_rms_ut, [1., 2., 3.]);
    assert_eq!(left.noise_rms_ut, [0.2, 0.2, 2.]);
    assert_eq!((right.min_mv, left.min_mv), (2600, 2400));
    assert_eq!(right.counts_per_ut, [100., 25., 16.66, 10.]);
    assert_eq!((right.offset_limit_ut, right.trim_step), (1., 0.02));
    assert_eq!(
        (left.self_test_ut, left.self_test_us),
        ([104., 104., -260.], 3000)
    );
    let bad_seed = custom.replace("0x5F19", "0xZZ");
    assert!(Robot::parse(&bad_seed)
        .unwrap_err()
        .to_string()
        .contains("0x and hex digits"));
    let no_noise = custom.replace("1 2 3</sim:noise_rms_ut>", "0 0 0</sim:noise_rms_ut>");
    assert!(Robot::parse(&no_noise)
        .unwrap_err()
        .to_string()
        .contains("positive noise"));
    for text in [MJSTG1, S6_PURE] {
        assert!(Robot::parse(text)
            .unwrap()
            .model
            .sensors
            .iter()
            .all(|s| s.qmc.is_none()));
    }
}

#[test]
fn chassis_fixtures_have_consistent_geometry_and_floor_surfaces() {
    for text in CHASSIS_FIXTURES {
        let robot = Robot::parse(text).unwrap();
        assert!(robot.pitch > 0.0 && robot.pitch < 0.01, "{}", robot.name);
        assert!(robot.shell_x.abs() < 0.05);
        assert!(!robot.cliff.is_empty());
        for [x, y] in &robot.cliff {
            // Model positions refer to the shell centre.
            assert!(
                (x - robot.shell_x).hypot(*y) < robot.radius,
                "{} cliff {x} {y}",
                robot.name
            );
        }
        if let Some(scanner) = robot.lidar {
            assert!((scanner.forward - robot.shell_x).abs() < robot.radius);
            assert!(scanner.range > scanner.range_min && scanner.bins >= 360);
        }
        let grip = robot.model.floor_friction[0].1;
        assert!(grip[1] <= grip[0] && grip[0] < 1.5);
        // Every model names the same floor surfaces, so that a scene's
        // floor regions load whichever robot runs.
        let names = |r: &Robot| {
            r.model
                .floor_friction
                .iter()
                .map(|s| s.0.clone())
                .collect::<Vec<_>>()
        };
        assert_eq!(
            names(&robot),
            names(&Robot::parse(BUILT_IN).unwrap()),
            "{}",
            robot.name
        );
        assert!(
            robot.model.floor_friction.iter().all(|(_, [s, k])| k <= s),
            "{}",
            robot.name
        );
    }
    assert!(Robot::parse(MJSTG1).unwrap().lidar.is_none());
    assert!(!Robot::parse(MJSTG1).unwrap().scanner().enabled);
}

#[test]
fn a_release_displacement_is_at_most_the_trigger() {
    let with = |value: &str| {
        let element = format!("</sim:trigger_displacement><sim:release_displacement>{value}</sim:release_displacement>");
        Model::parse(&BUILT_IN.replacen("</sim:trigger_displacement>", &element, 1))
    };
    let trigger = Model::parse(BUILT_IN).unwrap().bumper_release;
    assert_eq!(trigger, 0.0045);
    assert_eq!(with("0.001").unwrap().bumper_release, 0.001);
    for refused in ["0", "0.005"] {
        assert_eq!(
            with(refused).unwrap_err().to_string(),
            "joint front_bumper_slide/sim:release_displacement: must be positive and at most the trigger"
        );
    }
}

#[test]
fn an_arm_turns_about_a_sideways_axis_through_a_pivot_off_its_axle() {
    let k10 = include_str!("../../../../robots/k10-plus/robot.sdf");
    assert!(Model::parse(k10).is_ok());
    // Turning the other way, about another axis, and a pivot above the axle.
    let broken = [
        ("<xyz>0 1 0</xyz>", "<xyz>0 -1 0</xyz>"),
        ("<xyz>0 1 0</xyz>", "<xyz>1 0 0</xyz>"),
        ("0.041 0 -0.008", "0 0 -0.008"),
    ];
    for (from, to) in broken {
        let at = k10.find(r#"<joint name="suspension_left""#).unwrap();
        let text = format!("{}{}", &k10[..at], k10[at..].replacen(from, to, 1));
        let error = Model::parse(&text).unwrap_err().to_string();
        assert!(
            error.starts_with("joint suspension_left: must be"),
            "{error}"
        );
    }
}

#[test]
fn missing_and_malformed_elements_are_named() {
    let broken = BUILT_IN.replace("<effort>0.65</effort>", "<effort>strong</effort>");
    assert_eq!(
        Robot::parse(&broken).unwrap_err().to_string(),
        "joint drive_left/axis/limit/effort: expected a number"
    );
    let broken = BUILT_IN
        .replace("sim:trigger_displacement>0.0045", "sim:trigger>0.0045")
        .replace("0.0045</sim:trigger_displacement>", "0.0045</sim:trigger>");
    assert_eq!(
        Robot::parse(&broken).unwrap_err().to_string(),
        "joint front_bumper_slide/sim:trigger_displacement: missing"
    );
    let broken = BUILT_IN.replace(
        r#"<link name="wheel_right">"#,
        r#"<link name="wheel_spare">"#,
    );
    assert_eq!(
        Robot::parse(&broken).unwrap_err().to_string(),
        "link wheel_right: missing"
    );
    assert!(Robot::parse("<sdf><model>").is_err());
}

fn joint<'a>(model: &'a Model, name: &str) -> &'a Joint {
    model.joints.iter().find(|j| j.name == name).unwrap()
}

#[test]
fn chassis_fixture_masses_and_moments_add_up_to_the_whole_robot() {
    // Mass, centre of mass and principal moments of the whole robot, as
    // the chassis comment of each file gives them.
    let whole = [
        (3.5, [0.020, 0.0, 0.045], [0.029, 0.029, 0.043]),
        (2.8, [0.015, 0.0, 0.038], [0.023, 0.023, 0.043]),
        (3.2, [0.020, 0.0, 0.044], [0.026514, 0.026514, 0.039314]),
    ];
    for (text, (mass, com, moments)) in CHASSIS_FIXTURES.into_iter().zip(whole) {
        let model = Model::parse(text).unwrap();
        let total: f64 = model.links.iter().map(|l| l.mass).sum();
        let centre = |l: &Link| [0, 1, 2].map(|i| l.pose[i] + l.inertial[i]);
        let c = [0, 1, 2].map(|i| {
            model
                .links
                .iter()
                .map(|l| l.mass * centre(l)[i])
                .sum::<f64>()
                / total
        });
        let about = |axis: usize| -> f64 {
            let (a, b) = ((axis + 1) % 3, (axis + 2) % 3);
            model
                .links
                .iter()
                .map(|l| {
                    let d = [0, 1, 2].map(|i| centre(l)[i] - c[i]);
                    l.inertia[axis] + l.mass * (d[a] * d[a] + d[b] * d[b])
                })
                .sum()
        };
        assert!((total - mass).abs() < 1e-9, "{} {total}", model.name);
        for i in 0..3 {
            assert!((c[i] - com[i]).abs() < 2e-6, "{} centre {c:?}", model.name);
            assert!(
                (about(i) - moments[i]).abs() < 5e-6,
                "{} inertia {}",
                model.name,
                about(i)
            );
        }

        // The castor swivels freely about a vertical axis and its roller
        // trails that axis by 60 to 80 % of its radius.
        let swivel = joint(&model, "caster_swivel");
        let axle = joint(&model, "caster_axle");
        let free = |j: &Joint| (j.kind, j.axis, j.limits);
        assert_eq!(free(swivel), (JointKind::Revolute, [0.0, 0.0, 1.0], None));
        assert_eq!(free(axle), (JointKind::Revolute, [0.0, 1.0, 0.0], None));
        assert_eq!((swivel.parent, axle.parent), (0, swivel.child));
        let roller = &model.links[axle.child];
        let Shape::Cylinder { radius, .. } = roller.collisions[0].shape else {
            panic!("{} roller", model.name)
        };
        let trail = swivel.origin[0] - roller.pose[0];
        assert!(
            trail > 0.6 * radius && trail < 0.8 * radius,
            "{} trail {trail}",
            model.name
        );
        assert_eq!(roller.pose[2], radius);

        // At ride height each suspension spring carries its wheel's share
        // of the weight, less the weight of the wheel module below it.
        let left = joint(&model, "suspension_left");
        let unsprung =
            model.links[left.child].mass + model.links[joint(&model, "drive_left").child].mass;
        let x = [swivel.origin[0], left.origin[0]];
        let share = total * crate::sensors::imu::GRAVITY * (x[0] - c[0]) / (x[0] - x[1]) / 2.0;
        let spring = -left.spring_stiffness * left.spring_reference;
        let expected = share - unsprung * crate::sensors::imu::GRAVITY;
        assert!(
            (spring - expected).abs() < 0.05,
            "{} spring {spring} N",
            model.name
        );
    }
}

#[test]
fn the_s50_full_model_reads_every_value() {
    let model = Model::parse(BUILT_IN).unwrap();
    assert_eq!(model.name, "roborock_s50");
    let names: Vec<_> = model.links.iter().map(|l| l.name.as_str()).collect();
    assert_eq!(
        names,
        [
            "chassis",
            "hub_left",
            "wheel_left",
            "hub_right",
            "wheel_right",
            "front_bumper",
            "lds_cap",
            "caster_fork",
            "caster_wheel"
        ]
    );
    assert_eq!(model.joints.len(), 8);
    let chassis = &model.links[0];
    assert_eq!(
        (chassis.mass, chassis.inertial),
        (2.99, [0.015973, 0.0, 0.045686, 0.0, 0.0, 0.0])
    );
    assert_eq!(chassis.inertia, [0.021683, 0.026307, 0.033386]);
    let body = &chassis.collisions[0];
    assert_eq!((body.name.as_str(), body.mu), ("body", 1.0));
    assert_eq!(
        body.shape,
        Shape::Cylinder {
            radius: 0.172,
            length: 0.065
        }
    );

    let drive = joint(&model, "drive_left");
    assert_eq!(
        (drive.kind, drive.axis, drive.limits),
        (JointKind::Revolute, [0.0, 1.0, 0.0], None)
    );
    assert_eq!(drive.origin, [0.0, 0.1195, 0.035]);
    assert_eq!((drive.effort, drive.velocity), (Some(0.65), Some(14.2857)));
    assert_eq!((drive.damping, drive.friction), (0.0455, 0.1));
    // The bare wheel, and the rotor seen through the gearbox on the
    // joint: 0.0005 kg·m² together at the axle.
    assert_eq!(model.links[drive.child].inertia[1], 0.000089);
    assert_eq!(drive.rotor_inertia, 0.000411);
    assert_eq!(joint(&model, "caster_axle").rotor_inertia, 0.0);
    let tyre = &model.links[drive.child].collisions[0];
    assert_eq!(
        (tyre.name.as_str(), tyre.mu, tyre.pose[3]),
        ("tyre", 1.0, 1.570796)
    );
    let suspension = joint(&model, "suspension_right");
    assert_eq!(
        (suspension.kind, suspension.axis),
        (JointKind::Prismatic, [0.0, 0.0, 1.0])
    );
    assert_eq!(suspension.limits, Some([-0.014, 0.012]));
    assert_eq!(
        (
            suspension.spring_stiffness,
            suspension.spring_reference,
            suspension.damping
        ),
        (630.0, -0.021143, 22.0)
    );
    let bumper = joint(&model, "front_bumper_slide");
    assert_eq!(
        (bumper.axis, bumper.limits),
        ([1.0, 0.0, 0.0], Some([-0.009, 0.0]))
    );
    assert_eq!(
        (bumper.spring_stiffness, bumper.spring_reference),
        (450.0, 0.0011111111)
    );
    assert_eq!(joint(&model, "lds_cap_press").limits, Some([-0.003, 0.0]));
    let swivel = joint(&model, "caster_swivel");
    assert_eq!(
        (swivel.origin, swivel.damping, swivel.effort),
        ([0.144, 0.0, 0.025], 0.0001, None)
    );
    let roller = &model.links[joint(&model, "caster_axle").child].collisions[0];
    assert_eq!((roller.name.as_str(), roller.mu), ("roller", 0.5));
    assert_eq!(
        roller.shape,
        Shape::Cylinder {
            radius: 0.0125,
            length: 0.01
        }
    );

    assert_eq!(model.bumper_trigger, 0.0045);
    assert_eq!(model.bumper_coverage, 3.141593);
    assert_eq!(model.bumper_switches, [[0.0, 1.570796], [-1.570796, 0.0]]);
    assert_eq!(model.wheel_drop_trigger, [-0.012; 2]);
    assert_eq!(model.encoder_ticks, [262.0; 2]);
    assert_eq!(model.lds_cap_trigger, Some(0.0015));
    assert_eq!(model.floor_friction.len(), 8);
    assert_eq!(
        model.floor_friction[0],
        ("laminate_wood".to_string(), [0.7, 0.6])
    );
    assert_eq!(
        model.floor_friction[6..],
        [
            ("metal".to_string(), [0.6, 0.5]),
            ("concrete".to_string(), [0.75, 0.6])
        ]
    );

    let sensors: Vec<_> = model
        .sensors
        .iter()
        .map(|s| (s.name.as_str(), s.kind.as_str(), s.link))
        .collect();
    assert_eq!(
        sensors,
        [
            ("imu", "imu", 0),
            ("lds", "lidar", 0),
            ("cliff_front_left", "lidar", 0),
            ("cliff_front_right", "lidar", 0),
            ("cliff_side_left", "lidar", 0),
            ("cliff_side_right", "lidar", 0),
            ("wall_follow", "lidar", 0),
            ("compass_right", "magnetometer", 0),
            ("compass_left", "magnetometer", 0),
        ]
    );
    let imu = &model.sensors[0];
    assert_eq!(
        (imu.pose, imu.update_rate),
        ([0.103, 0.0, 0.077, 0.0, 0.0, 0.0], Some(100.0))
    );
    let noise = imu.imu.unwrap();
    assert_eq!(
        (noise.gyro_stddev, noise.gyro_bias_stddev),
        ([0.000849; 3], [0.0087; 3])
    );
    assert_eq!(
        (noise.accel_stddev, noise.accel_bias_stddev),
        ([0.009552, 0.010613, 0.012736], [0.1; 3])
    );
    let scanner = crate::description::s50().scanner();
    assert_eq!(
        (scanner.noise.ray, scanner.noise.turn),
        ([0.0, 0.0027], [0.0005, 0.0])
    );
    let lds = &model.sensors[1];
    assert_eq!(
        (lds.update_rate, lds.lidar),
        (
            Some(5.0),
            Some(LidarScan {
                samples: 360,
                angles: [-3.141592, 3.124139],
                range: [0.15, 6.0]
            })
        )
    );
    let cliff = &model.sensors[2];
    assert_eq!(cliff.pose, [0.155, 0.047, 0.015, 0.0, 1.570796, 0.0]);
    assert_eq!((cliff.threshold, cliff.fov), (Some(0.035), None));
    assert_eq!(
        cliff.lidar.map(|l| (l.samples, l.range)),
        Some((1, [0.005, 0.1]))
    );
    assert_eq!(model.sensors[6].pose[5], -1.117011);

    let xiaomi = Model::parse(MJSTG1).unwrap();
    assert_eq!(xiaomi.lds_cap_trigger, None);
    assert!(xiaomi.sensors.iter().any(|s| s.fov == Some(0.349066)));
}

#[test]
fn revolute_limits_count_turns_unless_unlimited() {
    let swivel = |text: &str| joint(&Model::parse(text).unwrap(), "caster_swivel").limits;
    assert_eq!(swivel(BUILT_IN), None);
    // Five turns either way is a limit, not a free joint.
    let limited = BUILT_IN.replacen(
        "<lower>-10000000000000000</lower>\n          <upper>10000000000000000</upper>\n        </limit>\n        <dynamics>\n          <damping>0.0001</damping>",
        "<lower>-31.4</lower>\n          <upper>31.4</upper>\n        </limit>\n        <dynamics>\n          <damping>0.0001</damping>",
        1,
    );
    assert_eq!(swivel(&limited), Some([-31.4, 31.4]));
    // A continuous joint ignores its limits.
    let continuous = limited.replace(
        r#"<joint name="caster_swivel" type="revolute">"#,
        r#"<joint name="caster_swivel" type="continuous">"#,
    );
    assert_eq!(swivel(&continuous), None);
}

#[test]
fn the_full_model_names_what_is_wrong() {
    let broken = BUILT_IN.replace("<child>caster_fork</child>", "<child>caster_arm</child>");
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        r#"joint caster_swivel/child: no link named "caster_arm""#
    );
    let broken = BUILT_IN.replace("<mu>0.5</mu>", "<mu>smooth</mu>");
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "link caster_wheel/collision roller/surface/friction/ode/mu: expected a number"
    );
    let broken = BUILT_IN.replace("<child>caster_fork</child>", "<child>caster_wheel</child>");
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "model roborock_s50: link caster_wheel has more than one parent"
    );
    let broken = BUILT_IN.replace("<lower>-0.009</lower>", "");
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "joint front_bumper_slide/axis/limit: needs a lower and an upper limit around the model pose"
    );
    let broken = BUILT_IN.replace(
        "<sim:angular_coverage_rad>3.141593</sim:angular_coverage_rad>",
        "<sim:angular_coverage_rad>0</sim:angular_coverage_rad>",
    );
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "joint front_bumper_slide/sim:angular_coverage_rad: must be within (0, 2π]"
    );
    let broken = BUILT_IN.replace(
        "<pose>0.135 0 0.0125 0 0 0</pose>",
        r#"<pose relative_to="caster_fork">-0.009 0 -0.0125 0 0 0</pose>"#,
    );
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        r#"link caster_wheel/pose: relative_to "caster_fork" is not supported"#
    );
    let broken = BUILT_IN.replace(
        "<pose>0.144 0 0.025 0 0 0</pose>",
        r#"<pose degrees="true">0.144 0 0.025 0 0 0</pose>"#,
    );
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "link caster_fork/pose: degrees are not supported"
    );
    let broken = BUILT_IN.replacen("<sim:rotor_inertia>0.000411</sim:rotor_inertia>", "", 1);
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "joint drive_left/sim:rotor_inertia: missing"
    );
    let broken = BUILT_IN.replace(r#"<collision name="shell">"#, r#"<collision name="skin">"#);
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "link front_bumper: needs a cylinder collision named shell"
    );
    let broken = BUILT_IN.replace(
        r#"<joint name="caster_swivel""#,
        r#"<joint name="caster_pivot""#,
    );
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "joint caster_swivel: missing"
    );
    let broken = BUILT_IN.replace(
        r#"<joint name="drive_left" type="revolute">"#,
        r#"<joint name="drive_left" type="prismatic">"#,
    );
    assert_eq!(
        Model::parse(&broken).unwrap_err().to_string(),
        "joint drive_left: must be revolute"
    );
}

#[test]
fn a_description_without_processors_is_refused_with_the_lines_to_add() {
    let from = BUILT_IN.find("<sim:processors").unwrap();
    let to = BUILT_IN.find("</sim:processors>").unwrap() + "</sim:processors>".len();
    let old = BUILT_IN.replace(&BUILT_IN[from..to], "");
    let error = Robot::parse(&old).unwrap_err().to_string();
    assert!(
        error
            .to_string()
            .starts_with("no <sim:processors>. Add inside <model>"),
        "{error}"
    );
    // The lines shown are lines that load.
    let shown =
        &error[error.find("    <sim:profile>").unwrap()..error.find("\nA robot whose").unwrap()];
    let model = "<model name=\"roborock_s50\">\n";
    let repaired = old
        .replace("<sim:profile>1</sim:profile>", "")
        .replace("<sim:board>s50_mainboard</sim:board>", "")
        .replace(model, &format!("{model}{shown}\n"));
    let repaired = Robot::parse(&repaired).unwrap();
    let s50 = Robot::parse(BUILT_IN).unwrap();
    assert_eq!(repaired.processors, s50.processors);
    assert_eq!(
        (
            repaired.model.profile,
            repaired.board,
            repaired.tightly_coupled
        ),
        (1, s50.board, Some(false))
    );
}

#[test]
fn every_built_in_states_its_profile_board_and_processors() {
    for entry in sweepersim_robot_catalog::ROBOTS {
        let robot = Robot::parse(entry.sdf).unwrap();
        assert_eq!(robot.model.profile, entry.id, "{}", entry.name);
        let board = robot.board.as_deref().expect(entry.name);
        assert!(
            sweepersim_robot_catalog::by_name(board).is_none(),
            "{board} is a robot's name"
        );
        // One processor that navigates and drives, or one for each.
        let pair = (robot.slot(Role::Navigation), robot.slot(Role::Motion));
        assert!(
            robot.slot(Role::Both).is_some() || pair == (Some("ap"), Some("mcu")),
            "{}",
            entry.name
        );
    }
}

/// The K10+ is a built-in robot, chosen by its model's name like the others.
#[test]
fn the_k10_plus_is_built_in() {
    let entry = sweepersim_robot_catalog::by_name("switchbot_k10_plus").expect("in the registry");
    assert_eq!(
        (entry.id, entry.dir, entry.side_brushes, entry.turret),
        (5, "k10-plus", 1, true)
    );
    let chosen = resolve_value("switchbot_k10_plus").unwrap();
    assert_eq!(chosen.source, "builtin:switchbot_k10_plus");
    // Its beam has a measured width; the S50's was not measured.
    let beam = chosen.robot.scanner().beam.unwrap();
    assert_eq!(
        (beam.wavelength, beam.divergence, beam.merge),
        (793., 1.4f64.to_radians(), 0.1)
    );
    assert_eq!(crate::description::s50().scanner().beam, None);
}

#[test]
fn processors_must_make_a_wiring_the_engine_knows() {
    let mcu = "name=\"mcu\" chip=\"STM32F103\" role=\"motion\"";
    for (wrong, message) in [
        (
            mcu.replace("motion", "navigation"),
            "one navigation and one motion",
        ),
        (mcu.replace("motion", "driving"), "role must be"),
        (mcu.replace("\"mcu\"", "\"ap\""), "must be unique"),
        (mcu.replace("chip=\"STM32F103\" ", ""), "needs chip"),
        (
            format!("{mcu} linux=\"maybe\""),
            "linux must be true or false",
        ),
    ] {
        let sdf = BUILT_IN.replace(mcu, &wrong);
        assert_ne!(sdf, BUILT_IN);
        let error = Robot::parse(&sdf).unwrap_err().to_string();
        assert!(error.to_string().contains(message), "{wrong}: {error}");
    }
}

#[test]
fn a_slot_name_cannot_take_the_engines_signals() {
    let named = |name: &str| {
        let renamed = BUILT_IN.replace("name=\"mcu\"", &format!("name=\"{name}\""));
        let renamed = renamed.replace("processor=\"mcu\"", &format!("processor=\"{name}\""));
        Robot::parse(&renamed.replace(">mcu:", &format!(">{name}:")))
    };
    for name in [
        "motor",
        "navigation",
        "panel",
        "lidar",
        "sense",
        "link",
        "world",
        "engine",
        "all",
    ] {
        let error = named(name)
            .err()
            .unwrap_or_else(|| panic!("{name} loads"))
            .to_string();
        assert!(
            error.to_string().contains("the engine's"),
            "{name}: {error}"
        );
    }
    for name in ["m.cu", " a p,=", "MCU", "a:1"] {
        let error = named(name)
            .err()
            .unwrap_or_else(|| panic!("{name} loads"))
            .to_string();
        assert!(error.to_string().contains("a-z, 0-9"), "{name}: {error}");
    }
    assert!(named("radio_2-b").is_ok());
}

#[test]
fn a_misspelling_in_the_declarations_is_refused() {
    let block =
        BUILT_IN.find("<sim:processors").unwrap()..BUILT_IN.find("</sim:processors>").unwrap() + 17;
    let twice = |part: &str| (part.to_string(), format!("{part}{part}"));
    let swap = |from: &str, to: &str| (from.to_string(), to.to_string());
    let motion = "role=\"motion\"/>";
    for ((from, to), message) in [
        (
            swap(motion, "role=\"motion\" optinal=\"true\"/>"),
            "unknown attribute optinal",
        ),
        (
            swap("<sim:processors ", "<sim:processors coupled=\"no\" "),
            "unknown attribute coupled",
        ),
        (
            swap(
                "</sim:processors>",
                "<sim:procesor name=\"radio\"/></sim:processors>",
            ),
            "unknown element procesor",
        ),
        (
            swap(
                "</sim:processors>",
                "<processor name=\"radio\"/></sim:processors>",
            ),
            "unknown element processor",
        ),
        (
            swap(motion, "role=\"motion\"><sim:pin/></sim:processor>"),
            "unknown element pin",
        ),
        (
            swap("<sim:profile>1", "<sim:profile version=\"2\">1"),
            "unknown attribute version",
        ),
        (
            swap("<sim:board>", "<sim:board><sim:name/>"),
            "unknown element name",
        ),
        (twice(&BUILT_IN[block]), "sim:processors: given twice"),
        (
            twice("<sim:profile>1</sim:profile>"),
            "sim:profile: given twice",
        ),
        (
            twice("<sim:board>s50_mainboard</sim:board>"),
            "sim:board: given twice",
        ),
    ] {
        let sdf = BUILT_IN.replacen(&from, &to, 1);
        assert_ne!(sdf, BUILT_IN, "{from}");
        let error = Robot::parse(&sdf)
            .err()
            .unwrap_or_else(|| panic!("{to} loads"))
            .to_string();
        assert!(error.to_string().contains(message), "{to}: {error}");
    }
}

#[test]
fn an_unconfirmed_pairing_is_not_stated_as_fact() {
    let g1 = resolve_value("xiaomi_mijia_g1_mjstg1").unwrap().robot;
    assert!(
        g1.processors.iter().all(|p| p.chip == "unknown"),
        "{:?}",
        g1.processors
    );
}

/// A floor sensor the physics would not read is refused, not left out.
#[test]
fn a_fifth_floor_sensor_or_one_that_is_no_ray_is_refused() {
    let start = BUILT_IN.find(r#"<sensor name="cliff_front_left""#).unwrap();
    let end = start + BUILT_IN[start..].find("</sensor>").unwrap() + "</sensor>".len();
    let sensor = &BUILT_IN[start..end];
    let mut fifth = BUILT_IN.to_string();
    fifth.insert_str(end, &sensor.replace("cliff_front_left", "cliff_rear"));
    assert!(Robot::parse(&fifth)
        .unwrap_err()
        .to_string()
        .contains("at most 4 floor sensors"));
    let other = BUILT_IN.replace(
        sensor,
        &sensor.replace(r#"type="lidar""#, r#"type="sonar""#),
    );
    assert!(Robot::parse(&other)
        .unwrap_err()
        .to_string()
        .contains("cliff_front_left is a sonar"));
}

#[test]
fn a_robot_without_an_stm32_has_battery_switches_and_sensors() {
    // The S50 as a robot with one Linux processor and its own board: no
    // pin, bus or converter figure of the S50 is left in it.
    let mut text = BUILT_IN.replace(
        "<sim:board>s50_mainboard</sim:board>",
        "<sim:board>other_board</sim:board>",
    );
    let cut = |text: &mut String, from: &str, to: &str| {
        let start = text.find(from).unwrap_or_else(|| panic!("no {from}"));
        let end = start + text[start..].find(to).unwrap() + to.len();
        text.replace_range(start..end, "");
    };
    cut(&mut text, "<sim:processors", "</sim:processors>");
    cut(&mut text, "<sim:wires>", "</sim:wires>");
    cut(&mut text, "<sim:circuits>", "</sim:circuits>");
    for tag in [
        "rtc_marker",
        "rtc_epoch",
        "rtc_hz",
        "id_phase",
        "current_phase",
        "voltage_phase",
        "adc_v",
        "pack_scale_v",
        "discharge_a_per_v",
        "charge_a_per_v",
        "input_scale_v",
        "input_scale_a",
    ] {
        cut(&mut text, &format!("<sim:{tag}>"), &format!("</sim:{tag}>"));
    }
    let text = text.replace("<sim:board>other_board</sim:board>", r#"<sim:board>other_board</sim:board>
        <sim:processors tightly_coupled="unknown"><sim:processor name="ap" chip="RK3308" role="both"/></sim:processors>
        <sim:wires><sim:wire signal="wheel_left_pwm">ap:GPIO4_D6</sim:wire></sim:wires>"#);
    let robot = Robot::parse(&text).unwrap();
    assert!(robot.charging.is_some() && robot.switches.is_some());
    assert!(robot.model.sensors.iter().any(|s| s.wall.is_some()));
}

/// A robot is known by its profile and board, not by its name.
#[test]
fn a_renamed_s50_keeps_its_profile() {
    let renamed = BUILT_IN.replace("<model name=\"roborock_s50\">", "<model name=\"my_robot\">");
    assert_ne!(renamed, BUILT_IN);
    let (mine, s50) = (
        Robot::parse(&renamed).unwrap(),
        Robot::parse(BUILT_IN).unwrap(),
    );
    assert_eq!(mine.name, "my_robot");
    assert_eq!(
        (mine.model.profile, mine.board, mine.processors),
        (s50.model.profile, s50.board, s50.processors)
    );
}

/// A wire and a circuit on a processor the robot does not have are the same
/// mistake and get the same sentence.
#[test]
fn a_wire_on_a_missing_processor_is_refused() {
    let wrong = BUILT_IN.replacen(
        "\"encoder_left\">mcu:PE9<",
        "\"encoder_left\">motor:PE9<",
        1,
    );
    assert_ne!(wrong, BUILT_IN);
    assert_eq!(
        Robot::parse(&wrong).unwrap_err().to_string(),
        "sim:wires: encoder_left: there is no processor motor"
    );
}

/// A side brush's blades: the built-in robots say how many and where, and a
/// description may not give more than a mark can hold.
#[test]
fn side_brushes_say_their_blades() {
    for entry in sweepersim_robot_catalog::ROBOTS {
        assert!(
            entry.sdf.contains("<sim:blades>") && entry.sdf.contains("<sim:blade_yaw>"),
            "{}",
            entry.dir
        );
    }
    let brush = &Robot::parse(BUILT_IN).unwrap().model.side_brushes[0];
    assert_eq!((brush.blades, brush.blade_yaw), (3, -0.42));
    for wrong in ["7", "0", "2.5"] {
        let text = BUILT_IN.replace("<sim:blades>3<", &format!("<sim:blades>{wrong}<"));
        assert!(
            Robot::parse(&text)
                .unwrap_err()
                .to_string()
                .contains("1 to 6 blades"),
            "{wrong}"
        );
    }
}

/// A brush block that lacks a figure or whose place cannot be read is an
/// error, not a robot without that brush.
#[test]
fn an_incomplete_brush_is_refused() {
    // A robot without motor figures: nothing else reads its brushes.
    let text = MJSTG1;
    for (block, tag) in [
        ("main_brush", "rpm"),
        ("main_brush", "position"),
        ("side_brushes", "sweep_radius"),
    ] {
        let start = text.find(&format!("<sim:{block}>")).unwrap();
        let (open, close) = (format!("<sim:{tag}>"), format!("</sim:{tag}>"));
        let from = start + text[start..].find(&open).unwrap();
        let to = from + text[from..].find(&close).unwrap() + close.len();
        for broken in ["", &format!("{open}x{close}")] {
            let sdf = format!("{}{broken}{}", &text[..from], &text[to..]);
            let said = Robot::parse(&sdf)
                .err()
                .unwrap_or_else(|| panic!("{block}/{tag} {broken:?} was taken"));
            assert!(said.to_string().contains(block), "{said}");
        }
    }
}

/// What one robot of a model may differ in has its place in any description,
/// and one that says nothing of it reads as before.
#[test]
fn a_description_has_room_for_the_errors_of_one_robot() {
    let s50 = BUILT_IN;
    let plain = Robot::parse(s50).unwrap();
    let imu = |robot: &Robot| robot.model.sensors.iter().find_map(|s| s.imu).unwrap();
    assert_eq!(
        (imu(&plain).gyro_bias_mean, imu(&plain).accel_bias_mean),
        ([0.0; 3], [0.0; 3])
    );
    assert_eq!(imu(&plain).gyro_scale_error, [0.0; 3]);
    assert_eq!(plain.scanner().zero_error, 0.0);
    let own = s50
        .replacen(
            "<bias_stddev>",
            "<bias_mean>0.02</bias_mean><bias_stddev>",
            1,
        )
        .replace(
            "<sim:scale_error>0</sim:scale_error>",
            "<sim:scale_error>-0.01</sim:scale_error>",
        )
        .replace("<sim:zero_error_deg>0<", "<sim:zero_error_deg>0.5<");
    let own = Robot::parse(&own).unwrap();
    assert_eq!(imu(&own).gyro_bias_mean, [0.02, 0.0, 0.0]);
    assert_eq!(imu(&own).gyro_scale_error, [0.0, 0.0, -0.01]);
    assert_eq!(own.scanner().zero_error, 0.5_f64.to_radians());
    // The design's bearing of bin 0 stays what the software knows.
    assert_eq!(own.scanner().phase, plain.scanner().phase);
}

#[test]
fn the_latency_of_an_imu_is_seconds_from_none_to_one() {
    let latency = |text: &str| -> Result<[f64; 2], sweepersim_error::Error> {
        let model = Model::parse(text)?;
        let imu = model.sensors.iter().find(|s| s.imu.is_some()).unwrap();
        Ok(imu.latency)
    };
    let with = |value: &str| {
        BUILT_IN.replacen(
            "<linear_acceleration>",
            &format!("<linear_acceleration><sim:latency>{value}</sim:latency>"),
            1,
        )
    };
    assert_eq!(latency(&with("0.012")).unwrap(), [0.025, 0.012]);
    assert_eq!(latency(&with("0")).unwrap(), [0.025, 0.0]);
    for value in ["-0.001", "1.5", "NaN", "inf", "soon"] {
        let why = latency(&with(value)).unwrap_err().to_string();
        assert!(why.contains("latency"), "{value}: {why}");
    }
}
