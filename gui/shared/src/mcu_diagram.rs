// SPDX-License-Identifier: Apache-2.0
//! The texts of the MCU's wiring diagram: what hangs on the microcontroller,
//! the line to each part and the value on it. Ports, buses and timers are
//! written only where the board names them.
use crate::{channels::Source, mcu_readouts::switches, mcu_readouts::Mcu, strings as s, units};

/// What the diagram says of the robot beyond its board.
pub struct Hardware {
    /// The chips as the description names them.
    pub mcu_chip: Option<String>,
    pub linux_chip: Option<String>,
    /// Linux is emulated or stood in for by a library of the board.
    pub linux: bool,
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
    /// The kind of line, empty where the board names none.
    pub link: String,
    /// The value on the line, none where none is told.
    pub value: Option<String>,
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
        link,
        value,
        spoken,
    };
    let linux_chip = h.linux_chip.clone().unwrap_or_else(s::term_linux_cpu);
    let linux = node(
        Part::Linux,
        linux_chip.clone(),
        if m.bench {
            s::mcu_bench_stands_in()
        } else if h.linux {
            named("linux_port").map_or_else(s::term_linux_cpu, |port| s::mcu_node_linux_cpu(&port))
        } else {
            fill("MMIO · {linux_port}")
        },
        // A firmware library has no DMA channels of its own.
        fill(if m.emulated {
            "{link} · {link_dma}"
        } else {
            "{link}"
        }),
        both(
            m.count(Source::LinkRx),
            m.count(Source::LinkTx),
            |rx, tx| format!("{rx} ↓ {tx} ↑"),
        ),
        s::mcu_node_link(&joined([Some(linux_chip), named("link")], ", ")),
    );
    let console_title =
        named("console").map_or_else(s::panel_mcu_console, |port| s::mcu_node_console(&port));
    let console = node(
        Part::Console,
        console_title.clone(),
        s::mcu_node_readonly(),
        named("console").unwrap_or_default(),
        m.count(Source::ConsoleTx),
        console_title,
    );
    // The bench presses no key.
    let released = m.bench && m.row.is_some();
    let buttons = node(
        Part::Buttons,
        s::mcu_node_buttons(),
        format!(
            "{} · {} · {}",
            s::keys_start(),
            s::keys_dock(),
            s::keys_spot()
        ),
        fill("{gpio} · A·B·C"),
        if released {
            Some(s::mcu_node_released())
        } else {
            m.count(Source::Keys)
        },
        s::mcu_node_buttons(),
    );
    let mut all = vec![linux, console, buttons];
    // Only a board that is described says that there is a lamp.
    if let Some(lamp) = named("lamp") {
        let title = format!("LED · {lamp}");
        let spoken = s::mcu_node_spoken(&title, &s::mcu_unconfirmed());
        all.push(node(
            Part::Lamp,
            title,
            s::mcu_unconfirmed(),
            "PWM".to_owned(),
            m.lamp.map(|pct| format!("{pct:.1} %")),
            spoken,
        ));
    }
    let imu_title = board.imu_title();
    let imu_spoken = joined([named("imu"), Some(s::mcu_node_data_ready())], ", ");
    all.push(node(
        Part::Imu,
        imu_title.clone(),
        fill("{imu} · DRDY"),
        fill("{imu} · DRDY"),
        both(
            m.count(Source::Imu),
            m.count(Source::ImuDataReady),
            |bytes, edges| format!("{bytes} · {edges}"),
        ),
        s::mcu_node_spoken(&imu_title, &imu_spoken),
    ));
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
    all.push(node(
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
    ));
    let travel = h
        .bumper_trigger
        .map(|metres| s::mcu_node_threshold(&format!("{}", (metres * 1e4).round() / 10.)));
    let bumper = joined([named("gpio"), travel], " · ");
    all.push(node(
        Part::Bumper,
        s::sensor_bumper(),
        bumper.clone(),
        named("gpio").unwrap_or_default(),
        told.then(|| switches(m.live.bumper)),
        s::mcu_node_spoken(&s::sensor_bumper(), &bumper),
    ));
    all
}
