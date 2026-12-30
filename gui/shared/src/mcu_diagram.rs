// SPDX-License-Identifier: Apache-2.0
//! The texts of the MCU's wiring diagram: what hangs on the microcontroller,
//! the line to each part and the value on it. Ports, buses and timers are
//! written only where the board names them.
use crate::{channels::Source, mcu_readouts::Mcu, strings as s, units};

/// What the diagram says of the robot beyond its board.
pub struct Hardware {
    /// The chips as the description names them.
    pub mcu_chip: Option<String>,
    pub linux_chip: Option<String>,
    /// The wheel encoders' pulses in a turn and rate, and the bumper's travel
    /// in metres; none where the description was not read.
    pub ticks_per_turn: Option<f64>,
    pub sample_hz: Option<f64>,
    pub bumper_trigger: Option<f64>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Part {
    Linux,
    Console,
    Buttons,
    Lamp,
    Imu,
    LeftMotor,
    RightMotor,
    Encoders,
    Bumper,
}

impl Part {
    pub fn id(self) -> &'static str {
        match self {
            Part::Linux => "linux",
            Part::Console => "usart1",
            Part::Buttons => "buttons",
            Part::Lamp => "led",
            Part::Imu => "imu",
            Part::LeftMotor => "left",
            Part::RightMotor => "right",
            Part::Encoders => "enc",
            Part::Bumper => "bumper",
        }
    }
    /// The peripheral of data/channels.json the part hangs on.
    pub fn peripheral(self) -> &'static str {
        match self {
            Part::Linux => "usart2",
            Part::Console => "usart1",
            Part::Buttons | Part::Encoders | Part::Bumper => "gpio",
            Part::Lamp | Part::LeftMotor | Part::RightMotor => "timers",
            Part::Imu => "spi2",
        }
    }
    pub fn left(self) -> bool {
        matches!(
            self,
            Part::Linux | Part::Console | Part::Buttons | Part::Lamp
        )
    }
}

/// A part's box and line.
pub struct Node {
    pub part: Part,
    pub title: String,
    pub subtitle: String,
    /// Shorter words that say the same, the longer first.
    pub title_short: Vec<String>,
    pub subtitle_short: Vec<String>,
    /// Words that say less, for a box that holds none of the others.
    pub title_least: Option<String>,
    pub subtitle_least: Option<String>,
    /// The kind of line, empty where the board names none.
    pub link: String,
    /// The value on the line, none where none is told.
    pub value: Option<String>,
    /// Shorter words for the value, where it has any.
    pub value_short: Vec<String>,
    /// The box and its line in words.
    pub spoken: String,
}

/// The parts, the left side's before the right's.
pub fn nodes(m: &Mcu, h: &Hardware) -> Vec<Node> {
    let board = m.board;
    let fill = |template: &str| board.fill(template).unwrap_or_default();
    let named = |key: &str| board.get(key).map(str::to_owned);
    let joined = |parts: [Option<String>; 2], with: &str| {
        parts.into_iter().flatten().collect::<Vec<_>>().join(with)
    };
    let both = |first: Option<String>, then: Option<String>, say: fn(String, String) -> String| {
        first.zip(then).map(|(a, b)| say(a, b))
    };
    let node = |part, title: String, subtitle: String, link: String, value, spoken: String| Node {
        part,
        title,
        subtitle,
        title_short: Vec::new(),
        subtitle_short: Vec::new(),
        title_least: None,
        subtitle_least: None,
        link,
        value,
        value_short: Vec::new(),
        spoken,
    };
    // What a firmware library has no bus for.
    let simulated = |value: Option<String>| {
        if m.library() {
            Some(s::status_not_simulated())
        } else {
            value
        }
    };
    let linux_chip = h.linux_chip.clone().unwrap_or_else(s::term_linux_cpu);
    let linux = node(
        Part::Linux,
        linux_chip.clone(),
        if m.bench {
            s::mcu_bench_stands_in()
        } else {
            named("linux_port").map_or_else(s::term_linux_cpu, |port| s::mcu_node_linux_cpu(&port))
        },
        // A firmware library has no DMA channels of its own.
        fill(if m.emulated {
            "{link} · {link_dma}"
        } else {
            "{link}"
        }),
        simulated(both(
            m.count(Source::LinkRx),
            m.count(Source::LinkTx),
            |rx, tx| format!("{rx} ↓ {tx} ↑"),
        )),
        s::mcu_node_link(&joined([Some(linux_chip), named("link")], ", ")),
    );
    let console_title =
        named("console").map_or_else(s::panel_mcu_console, |port| s::mcu_node_console(&port));
    let console = node(
        Part::Console,
        console_title.clone(),
        s::mcu_node_readonly(),
        named("console").unwrap_or_default(),
        simulated(m.count(Source::ConsoleTx)),
        console_title,
    );
    let mut buttons = node(
        Part::Buttons,
        s::mcu_node_buttons(),
        format!(
            "{} · {} · {}",
            s::keys_start(),
            s::keys_dock(),
            s::keys_spot()
        ),
        fill("{gpio} · A·B·C"),
        m.keys(),
        s::mcu_node_buttons(),
    );
    buttons.title_least = Some(s::bus_buttons());
    buttons.subtitle_least = Some("A · B · C".to_owned());
    let mut all = vec![linux, console, buttons];
    // Only a board that is described says that there is a lamp.
    if let Some(lamp) = named("lamp") {
        let title = format!("LED · {lamp}");
        let spoken = s::mcu_node_spoken(&title, &s::mcu_unconfirmed());
        let mut lamp = node(
            Part::Lamp,
            title,
            s::mcu_unconfirmed(),
            "PWM".to_owned(),
            m.lamp.map(|pct| format!("{pct:.1} %")),
            spoken,
        );
        lamp.subtitle_short = vec![s::mcu_unconfirmed_short()];
        all.push(lamp);
    }
    let imu_title = board.imu_title();
    let imu_spoken = joined([named("imu"), Some(s::mcu_node_data_ready())], ", ");
    let mut imu = node(
        Part::Imu,
        imu_title.clone(),
        fill("{imu} · DRDY"),
        fill("{imu} · DRDY"),
        simulated(both(
            m.count(Source::Imu),
            m.count(Source::ImuDataReady),
            |bytes, edges| format!("{bytes} · {edges}"),
        )),
        s::mcu_node_spoken(&imu_title, &imu_spoken),
    );
    // The wire is named for data ready, so its edges can go without the word.
    if !m.library() {
        let edges = m.counted(Source::ImuDataReady, false);
        let short = both(m.count(Source::Imu), edges, |bytes, edges| {
            format!("{bytes} · {edges}")
        });
        imu.value_short = short.into_iter().collect();
    }
    all.push(imu);
    let told = m.live.sequence > 0;
    for (part, title, key, side) in [
        (Part::LeftMotor, s::mcu_node_left_motor(), "left_motor", 0),
        (
            Part::RightMotor,
            s::mcu_node_right_motor(),
            "right_motor",
            1,
        ),
    ] {
        let timer = named(key);
        let spoken = timer.as_ref().map_or_else(
            || title.clone(),
            |timer| s::mcu_node_spoken(&title, &format!("{timer} PWM")),
        );
        let link = timer.as_ref().map(|_| "PWM".to_owned()).unwrap_or_default();
        all.push(node(
            part,
            title,
            timer
                .map(|timer| format!("{timer} · PWM"))
                .unwrap_or_default(),
            link,
            told.then(|| format!("{} %", units::percent(m.live.duty[side]))),
            spoken,
        ));
    }
    let turn = h
        .ticks_per_turn
        .map(|n| s::sensor_detail_pulses_per_turn(n.round() as _));
    let rate = h.sample_hz.map(|hz| format!("{hz:.0} Hz"));
    let encoders = [turn.clone(), rate.clone()];
    let shorter = h.ticks_per_turn.map_or_else(Vec::new, |n| {
        let n = n.round() as _;
        [
            s::sensor_detail_pulses_per_turn_short(n),
            s::sensor_detail_per_turn(n),
        ]
        .into_iter()
        .map(|turn| joined([Some(turn), rate.clone()], " · "))
        .collect()
    });
    let mut wheels = node(
        Part::Encoders,
        s::mcu_node_encoders(),
        if turn.is_some() {
            joined(encoders, " · ")
        } else {
            s::sensor_value_no_signal()
        },
        named("exti").unwrap_or_default(),
        told.then(|| format!("L {} / R {}", m.live.pulses[0], m.live.pulses[1])),
        [Some(s::mcu_node_encoders()), turn, rate]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
            .join(", "),
    );
    wheels.subtitle_short = shorter;
    all.push(wheels);
    let distance = h
        .bumper_trigger
        .map(|metres| format!("{}", (metres * 1e4).round() / 10.));
    let travel = distance.as_deref().map(s::mcu_node_threshold);
    let bumper = joined([named("gpio"), travel], " · ");
    let mut switches = node(
        Part::Bumper,
        s::sensor_bumper(),
        bumper.clone(),
        named("gpio").unwrap_or_default(),
        m.bumper(),
        s::mcu_node_spoken(&s::sensor_bumper(), &bumper),
    );
    if let Some(distance) = distance {
        let short = s::mcu_node_threshold_short(&distance);
        switches.subtitle_short = vec![joined([named("gpio"), Some(short)], " · ")];
    }
    all.push(switches);
    all
}
