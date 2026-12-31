// SPDX-License-Identifier: Apache-2.0
use super::*;

#[test]
fn durations_and_paces() {
    assert_eq!(duration_ns("600s"), Ok(600_000_000_000));
    assert_eq!(duration_ns("250ms"), Ok(250_000_000));
    assert_eq!(duration_ns("1.5s"), Ok(1_500_000_000));
    assert_eq!(duration_ns("10m"), Ok(600_000_000_000));
    assert_eq!(duration_ns("0"), Ok(0));
    assert!(duration_ns("60").is_err());
    assert!(duration_ns("-1s").is_err());
    assert!(duration_ns("3 parsecs").is_err());
    assert_eq!(pace("max"), Ok(Pace::Maximum));
    assert_eq!(pace("realtime"), Ok(Pace::RealTime));
    assert_eq!(
        pace("2.5x"),
        Ok(Pace::Factor(NonZeroU64::new(2500).unwrap()))
    );
    assert!(pace("0").is_err());
}

#[test]
fn magnetic_field_option_overrides_config_and_rejects_nonfinite_components() {
    let mut spec = RunSpec::default();
    let values = [20., 0., -44.].map(Value::Number);
    set(
        &mut spec,
        "scene.magnetic_field_ut",
        Value::List(values.into()),
        Path::new(""),
    )
    .unwrap();
    assert_eq!(spec.magnetic_field_ut.unwrap().to_string(), "20,0,-44");
    set(
        &mut spec,
        "magnetic-field-ut",
        Value::Text("10,-3,1".into()),
        Path::new(""),
    )
    .unwrap();
    assert_eq!(spec.magnetic_field_ut.unwrap().to_string(), "10,-3,1");
    assert_eq!(
        parse(&["--magnetic-field-ut=10,-3,1".into()])
            .unwrap()
            .magnetic_field_ut,
        spec.magnetic_field_ut
    );
    for bad in ["0,1", "0,NaN,0", "1,2,3,4"] {
        assert!(parse(&["--magnetic-field-ut".into(), bad.into()]).is_err());
    }
}

#[test]
fn map_saving_is_off_unless_asked_for() {
    assert!(!parse(&[]).unwrap().map_saving);
    assert!(parse(&["--map-saving".to_string()]).unwrap().map_saving);
    let given = parse(&["--chip-id-file=mine.bin".to_string()]).unwrap();
    assert_eq!(given.chip_id_file, Some("mine.bin".into()));
    assert!(
        !parse(&["--map-saving=false".to_string()])
            .unwrap()
            .map_saving
    );
}

#[test]
fn the_ap_speed_comes_from_the_flag_or_the_file() {
    let flag = parse(&["--ap-speed".to_string(), "2.5".to_string()]).unwrap();
    assert_eq!(flag.ap_speed.to_string(), "2.5");
    assert!(parse(&[]).unwrap().ap_speed.is_default());
    assert_eq!(parse(&[]).unwrap().ap_speed.to_string(), "4");
    assert!(!parse(&["--ap-speed".to_string(), "1".to_string()])
        .unwrap()
        .ap_speed
        .is_default());
    assert!(parse(&["--ap-speed".to_string(), "0".to_string()]).is_err());
    let dir = std::env::temp_dir().join(format!("sweepersim-ap-speed-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("speed.toml");
    std::fs::write(&file, "[processors.ap]\nspeed = 2\n").unwrap();
    let from_file = parse(&["--config".to_string(), file.display().to_string()]).unwrap();
    assert_eq!(from_file.ap_speed.slice_bytes(), 800_000);
    let _ = std::fs::remove_dir_all(dir);
}

#[test]
fn toml_and_json_files_flatten_to_the_same_settings() {
    let toml_text = r#"
            robot = "roborock_s50"   # the model
            seed = 7
            [scene]
            file = "scenes/room.json"
            start = [0.8, 1.2, 0.0]
            [processors.mcu]
            library = "lib # not a comment.dylib"
            [run]
            for = "600s"
            trace = true
        "#;
    let json_text = r#"{"robot": "roborock_s50", "seed": 7,
            "scene": {"file": "scenes/room.json", "start": [0.8, 1.2, 0.0]},
            "processors": {"mcu": {"library": "lib # not a comment.dylib"}},
            "run": {"for": "600s", "trace": true}}"#;
    let a = toml(toml_text).unwrap();
    assert_eq!(a, json(json_text).unwrap());
    assert_eq!(
        a[4],
        (
            "processors.mcu.library".into(),
            Value::Text("lib # not a comment.dylib".into())
        )
    );
    let mut spec = RunSpec::default();
    for (key, value) in a {
        set(&mut spec, &key, value, Path::new("/cfg")).unwrap();
    }
    assert_eq!(spec.scene, Some(PathBuf::from("/cfg/scenes/room.json")));
    assert_eq!(spec.start, Some([0.8, 1.2, 0.0]));
    assert_eq!(spec.duration, Some(VirtualDuration(600_000_000_000)));
    assert!(spec.trace);
    assert!(toml("[run\nx = 1").is_err());
    assert!(toml("key = ").is_err());
    assert!(json(r#"{"a": 1, "a": 2}"#).is_err());
}

#[test]
fn flags_override_the_file_and_reject_unknown_names() {
    let args: Vec<String> = [
        "--pace",
        "realtime",
        "--trace",
        "--for=60s",
        "--start",
        "1,2,0.5",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    let spec = parse(&args).unwrap();
    assert_eq!(spec.pace, Some(Pace::RealTime));
    assert!(spec.trace);
    assert_eq!(spec.duration, Some(VirtualDuration(60_000_000_000)));
    assert_eq!(spec.start, Some([1.0, 2.0, 0.5]));
    assert!(parse(&["--warp".to_string(), "9".to_string()]).is_err());
    assert!(parse(&["--for".to_string()]).is_err());
}

#[test]
fn a_misspelt_option_names_the_nearest_one() {
    let said = |args: &[&str]| {
        parse(&args.iter().map(ToString::to_string).collect::<Vec<_>>()).unwrap_err()
    };
    let processor = "unknown option --proccessor; did you mean --processor?";
    assert_eq!(
        said(&["--proccessor", "all=library:x"]),
        Error::refused(processor)
    );
    assert_eq!(
        said(&["--trce"]),
        Error::refused("unknown option --trce; did you mean --trace?")
    );
    assert_eq!(
        said(&["--trce", "--for", "1s"]),
        Error::refused("unknown option --trce; did you mean --trace?")
    );
    assert_eq!(
        said(&["--zzzzzzzz=1"]),
        Error::refused("unknown option --zzzzzzzz")
    );
    assert_eq!(said(&["--for"]), Error::refused("--for needs a value"));
}

#[test]
fn commands_come_from_the_flag_or_the_file_in_their_order() {
    let at = |ms: u64, id: &str| TimedCommand {
        at: VirtualTime(ms * 1_000_000),
        id: id.into(),
    };
    let args = [
        "--command-at",
        "2m",
        "clean",
        "--trace",
        "--command-at",
        "250s",
        "dock",
    ]
    .map(String::from);
    let spec = parse(&args).unwrap();
    assert!(spec.trace);
    assert_eq!(spec.commands, [at(120_000, "clean"), at(250_000, "dock")]);
    assert_eq!(
        parse(&["--command-at=1500ms dock".into()])
            .unwrap()
            .commands,
        [at(1500, "dock")]
    );
    let mut from_file = RunSpec::default();
    for (key, value) in toml("[run]\ncommands = [\"2m clean\", \"250s dock\"]\n").unwrap() {
        set(&mut from_file, &key, value, Path::new("")).unwrap();
    }
    assert_eq!(from_file.commands, spec.commands);
    for bad in [
        &["--command-at", "1s"][..],
        &["--command-at", "soon", "clean"],
        &["--command-at=clean"],
    ] {
        let args: Vec<String> = bad.iter().map(|word| word.to_string()).collect();
        assert!(parse(&args).is_err(), "{bad:?}");
    }
    let valued = parse(&["--command-at", "1s", "clean:room=2"].map(String::from)).unwrap_err();
    assert!(
        valued
            .to_string()
            .contains("the command clean takes no values"),
        "{valued}"
    );
}

#[test]
fn a_changed_run_file_is_refused_or_read() {
    let table = br#"[scene]
file = "scenes/room.json" # here
start = [0.8, 1.2, 0.0]
[processors]
mcu = "library:mcu.so"
"#;
    let object = br#"{"robot":"roborock_s50","scene":{"file":"scenes/room.json","start":[0.8,1.2,0.0]},"seed":3,"trace":true}"#;
    sweepersim_mutated_input::Fuzz::new("run file").run(&[table, object], |input| {
        let text = String::from_utf8_lossy(input);
        let _ = if text.trim_start().starts_with('{') {
            json(&text)
        } else {
            toml(&text)
        };
    });
}

#[test]
fn a_run_file_that_nests_without_end_is_refused() {
    let arrays = format!("{{\"a\":{}", "[".repeat(100_000));
    let objects = "{\"a\":".repeat(100_000);
    let table = format!("a = {}", "[".repeat(100_000));
    for text in [arrays, objects] {
        assert!(json(&text).unwrap_err().to_string().contains("too deep"));
    }
    assert!(toml(&table).is_err());
}

#[test]
fn a_wrong_value_is_reported_under_the_option_that_holds_it() {
    let said = |args: &[&str]| {
        parse(&args.iter().map(ToString::to_string).collect::<Vec<_>>())
            .unwrap_err()
            .to_string()
    };
    assert_eq!(
        said(&["--pace", "soon"]),
        "--pace: expected realtime, max or a factor, not soon"
    );
    assert_eq!(
        said(&["--for=600"]),
        "--for: 600: a duration needs a unit (ns, us, ms, s, m, h)"
    );
}

/// The run file in the module's documentation, with its commented settings.
#[test]
fn the_documented_run_file_is_taken() {
    let documented = include_str!("../options.rs")
        .lines()
        .skip_while(|line| *line != "//! ```toml")
        .skip(1)
        .take_while(|line| *line != "//! ```")
        .map(|line| line.trim_start_matches("//!").trim_start());
    let mut file = String::new();
    for line in documented {
        // A commented line that reads as a setting is one.
        let setting = line.strip_prefix("# ").filter(|line| toml(line).is_ok());
        file += setting.unwrap_or(line);
        file += "\n";
    }
    let mut spec = RunSpec::default();
    for (key, value) in toml(&file).unwrap() {
        assert!(set(&mut spec, &key, value, Path::new("")).unwrap(), "{key}");
    }
    assert!(spec.map_saving);
}
