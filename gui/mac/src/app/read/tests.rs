//! The samples of the finished rows, asked for as the window asks.
use super::*;
use sweepersim_engine::{
    host::{LiveRow, McuRow, PhysicsRow},
    view::Electrical,
};
use sweepersim_gui_shared::{
    catalog,
    channels::Source,
    geometry::{self, Drawn},
    strings as s,
    transfers::Event,
};

const S50: &str = "roborock_s50";

fn ask(what: Value, taken: &Taken) -> Value {
    words(serde_json::from_value(what).unwrap(), taken).unwrap()
}

fn board_names() -> BTreeMap<String, String> {
    let robot = catalog::robot(S50).unwrap();
    let names = [
        "mcu_core",
        "mcu_flash_kib",
        "mcu_ram_kib",
        "clock",
        "console",
        "imu",
        "link",
        "link_dma",
    ];
    let names = names.iter();
    names
        .filter_map(|&key| Some((key.to_owned(), robot.board.get(key)?.to_owned())))
        .collect()
}

#[test]
fn a_board_names_its_parts() {
    let said = ask(
        json!({"names": {"board": board_names(), "lidar": true}}),
        &Taken::default(),
    );
    assert_eq!(said["channels"]["spi2_mosi"]["title"], "SPI2 MOSI");
    assert_eq!(said["peripherals"]["usart1"], "USART1");
    assert!(said["channels"]["scanner"]["listed"].is_string());
}

/// An S50 alone that has told a sample and one transfer of the link.
fn alone() -> Taken<'static> {
    let mut counts = [0; crate::taken::CHANNELS];
    counts[Source::LinkRx as usize] = 12;
    counts[Source::LinkTx as usize] = 3;
    Taken {
        running: true,
        bench: true,
        live: Some(LiveRow {
            sequence: 1,
            ..LiveRow::default()
        }),
        mcu: Some(McuRow::default()),
        registers: [("pc".to_owned(), 0x800_0000)].into(),
        counts,
        ..Taken::default()
    }
}

fn mcu_ask(selection: &str) -> Value {
    json!({"run": 1, "selection": selection, "running": true, "bench": true,
        "emulated": true, "motor": true, "has_board": true, "board": board_names()})
}

#[test]
fn an_mcu_alone_is_worded_from_its_rows() {
    let part = |part: &str, selection: &str, taken: &Taken| {
        ask(json!({ part: mcu_ask(selection) }), taken)
    };
    let card = part("card", "", &alone());
    let rows = card["rows"].as_array().unwrap();
    let value = |id: &str| rows.iter().find(|row| row[0] == id).unwrap()[2].clone();
    assert_eq!(value("flash"), "256 KiB");
    assert_eq!(value("clock"), "72 MHz");
    assert_eq!(card["registers"][0], json!(["PC", "0x08000000"]));
    assert_eq!(card["counts"]["usart2_rx"], "12 B");
    assert_eq!(part("detail", "usart2", &alone())[0][1], "12 B");
    let events = |source, a, b| Taken {
        events: vec![Event(72_000, source, a, b)],
        ..alone()
    };
    let latest = part("latest", "spi2", &events(Source::Imu, 0x75, 0xD1));
    assert!(
        latest[0]
            .as_str()
            .unwrap()
            .ends_with("1.000 ms  SPI2       75 D1"),
        "{latest}"
    );
    let latest = part("latest", "scanner", &events(Source::Scanner, 0xAA, 22));
    assert!(
        latest[0].as_str().unwrap().ends_with("ms  AA 22 B"),
        "{latest}"
    );
    let dump = part("dump", "", &alone());
    assert!(
        dump.as_str().unwrap().contains("PC            0x08000000"),
        "{dump}"
    );
}

unsafe extern "C" fn half_a_size(
    _: *mut c_void,
    text: *const std::ffi::c_char,
    size: f64,
    _: u32,
) -> f64 {
    // SAFETY: the frame hands a NUL-terminated text.
    unsafe { std::ffi::CStr::from_ptr(text) }.count_bytes() as f64 * size * 0.5
}

#[test]
fn the_diagram_is_fitted_with_the_apps_measure() {
    let mut told = mcu_ask("");
    let diagram = |told: &Value, width: Option<Width>| {
        let ask: Ask = serde_json::from_value(told.clone()).unwrap();
        // SAFETY: the measure above reads its text only.
        let frame = width.map(|width| unsafe { Frame::of(&ask, width, std::ptr::null_mut()) });
        mcu::worded(Part::Diagram, &ask, &alone(), frame).unwrap()
    };
    let plain = diagram(&told, None);
    assert_eq!(plain["nodes"].as_array().unwrap().len(), 8);
    assert_eq!(plain["nodes"][0]["value"], "12 B ↓ 3 B ↑");
    assert_eq!(plain["line"], "Cortex-M3 · 72 MHz");
    assert!(plain["nodes"][6]["value"].is_string(), "the wheel counts");
    assert!(plain["nodes"][7]["value"].is_null(), "no body, no bumper");
    assert!(plain["fit"].is_null(), "nothing to fit without a measure");
    (told["width"], told["height"]) = (json!(434), json!(480));
    let fitted = diagram(&told, Some(half_a_size));
    assert!(fitted["fit"]["chip"].as_f64().unwrap() >= 96.);
    assert_eq!(fitted["nodes"][0]["fit"]["value"]["lines"][0], "12 B ↓");
}

/// A board's run: a sample with the bumper's left switch closed.
fn moving() -> Taken<'static> {
    let mut counts = [0; crate::taken::CHANNELS];
    counts[Source::ImuDataReady as usize] = 3;
    Taken {
        running: true,
        live: Some(LiveRow {
            sequence: 1,
            flags: 0xF00 | 1 | 2 | 16,
            pose: [1.25, -4.5, std::f64::consts::FRAC_PI_2],
            rim: [0.125, -0.25],
            bumper: 2,
            imu_hz: 100,
            ..LiveRow::default()
        }),
        counts,
        ..Taken::default()
    }
}

#[test]
fn the_column_says_a_run_only_while_it_goes_on() {
    let what = json!({"column": {"run": 1, "lidar": true, "data_ready": true, "imu_bus": "SPI2"}});
    let column = ask(what.clone(), &moving());
    assert_eq!(column["parts"]["bumper"]["state"], "alert");
    assert_eq!(column["parts"]["imu"]["rate"], "100 Hz");
    let wheel = column["parts"]["wheel0"]["text"].as_str().unwrap();
    assert!(wheel.starts_with("+125 mm/s"), "{wheel}");
    let tiles = column["tiles"].as_array().unwrap();
    assert_eq!(tiles.len(), 6);
    assert_eq!(tiles[0]["value"], "1.25 · -4.50 m");
    let edges = s::sensor_value_edges(3);
    assert!(tiles[4]["help"].as_str().unwrap().ends_with(&edges));

    // A lost span of the transfers takes their count away.
    let lost = Taken {
        gaps: true,
        ..moving()
    };
    let what_without = json!({"column": {"run": 1, "data_ready": true}});
    let said = ask(what_without, &lost);
    assert_eq!(said["tiles"].as_array().unwrap().len(), 5);
    assert!(!said["tiles"][4]["help"]
        .as_str()
        .unwrap()
        .contains("DRDY edges"));

    let stopped = Taken {
        running: false,
        ..moving()
    };
    let said = ask(what, &stopped);
    assert_eq!(said["parts"]["bumper"]["state"], "no_signal");
    assert!(said["tiles"][0]["value"].is_null());
}

#[test]
fn the_joints_and_the_pages_read_the_newest_rows() {
    let step = PhysicsRow {
        ns: 1_000_000_000,
        flags: 1,
        ..PhysicsRow::default()
    };
    let taken = || Taken {
        physics: Some(step),
        samples: 2,
        lost: 5,
        ..moving()
    };
    let joints = ask(
        json!({"joints": {"run": 1, "lidar": true, "tick": 0}}),
        &taken(),
    );
    assert_eq!(joints["single"].as_array().unwrap().len(), 9);
    assert_eq!(joints["paired"].as_array().unwrap().len(), 4);
    assert!(joints["paired"][0]["right"].is_string());

    let page = |ask_for: Value, taken: &Taken| -> String {
        let said = ask(json!({ "page": ask_for }), taken);
        said.as_str().unwrap().to_owned()
    };
    let chassis = page(json!({"name": "chassis", "lidar": true}), &taken());
    let held = format!(
        "T+1.0000 s\n{}   {}",
        s::physics_samples(2),
        s::physics_samples_lost(5)
    );
    assert!(chassis.starts_with(&held), "{chassis}");
    let motors = json!({"name": "motors", "lidar": true});
    assert!(page(motors.clone(), &taken()).contains("1.25"));
    assert_eq!(page(motors, &Taken::default()), s::sensor_value_no_signal());
    let mut scanned = taken();
    (scanned.truth.bin, scanned.truth.bins) = (7., 360);
    let imu = page(json!({"name": "imu", "lidar": true}), &scanned);
    assert!(
        imu.starts_with("IMU 100 Hz") && imu.contains("7.0 / 360"),
        "{imu}"
    );
    let callouts = geometry::read(S50).unwrap().callouts();
    let sensors: Vec<(String, &str)> = callouts
        .iter()
        .map(|c| (c.name.clone(), c.part.name()))
        .collect();
    let sensed = page(json!({"name": "sensors", "sensors": sensors}), &taken());
    let bumper = callouts.iter().find(|c| c.part.name() == "bumper").unwrap();
    assert!(sensed.contains(&bumper.name), "{sensed}");
    let counters = json!({"name": "processors", "counters": {"b": "2", "a": "1"}});
    assert!(page(counters, &taken()).starts_with('a'));
    let power = json!({"name": "power"});
    assert_eq!(page(power.clone(), &taken()), s::inspector_new_recording());
    let record = Electrical::default();
    let recorded = Taken {
        electrical: Some(&record),
        ..taken()
    };
    assert!(page(power, &recorded).starts_with(&s::inspector_power_epoch()));
}

#[test]
fn the_status_and_the_map_are_worded_from_what_the_window_holds() {
    let none = Taken::default();
    let said = ask(
        json!({"sync": {"board": true, "motor": true, "running": true, "asked": 0, "reached": 7.5,
            "gap_ms": 0.5, "seconds": 61.5, "tick": 7200, "clock": "72"}}),
        &none,
    );
    assert_eq!(said["chip"]["speed"], "7.50×");
    assert_eq!(said["chip"]["marks"].as_array().unwrap().len(), 2);
    assert_eq!(
        (&said["tick"], &said["time"]),
        (&json!("7200"), &json!("01:01.500"))
    );
    assert_eq!(said["modelled"], s::status_modelled_time("72"));
    let said = ask(
        json!({"map": {"told": true, "status": 0, "width": 2, "height": 2, "pairs": 2}}),
        &none,
    );
    assert_eq!(said["alignment"], s::map_poses_wanted(2, 5));
}

#[test]
fn before_the_first_run_words_need_no_handle() {
    let what = json!({"column": {"run": 0, "lidar": true, "imu_bus": "SPI2"}});
    let column = read(None, &what.to_string()).unwrap();
    assert_eq!(column["parts"]["imu"]["state"], "no_signal");
    assert_eq!(column["tiles"].as_array().unwrap().len(), 6);
    assert!(column["tiles"][4]["title"]
        .as_str()
        .unwrap()
        .ends_with("SPI2"));
    let card = read(None, &json!({"card": mcu_ask("")}).to_string()).unwrap();
    assert!(card["registers"].is_null(), "{card}");
    assert!(read(None, "\"said\"").is_err());
}
