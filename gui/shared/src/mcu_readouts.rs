// SPDX-License-Identifier: Apache-2.0
//! The MCU's registers and the traffic of its buses, as the apps print them.
use crate::{
    channels::{self, data, Row, Source},
    strings as s, text, units, Session, HZ,
};
use sweepersim_engine::host::{MCU_MOVES, MCU_VERSION};

impl Session {
    /// A figure of the MCU alone, once it has told any.
    pub(crate) fn bench_figure(&self, value: u64) -> Option<u64> {
        self.has_registers().then_some(value)
    }
    /// The register named `name`, as the engine names it.
    fn value(&self, name: &str) -> Option<u64> {
        self.registers
            .iter()
            .find(|row| text(&row.name) == name)
            .map(|row| row.value)
    }
    /// The register `name` in hexadecimal.
    pub fn register(&self, name: &str) -> String {
        self.value(name)
            .map(|x| format!("0x{x:08X}"))
            .unwrap_or_else(|| "—".into())
    }
    /// Whether the MCU is emulated from a flash image, with a chip to read.
    fn emulated_mcu(&self) -> bool {
        (self.config.board() || self.config.bench()) && !self.config.flash.as_os_str().is_empty()
    }

    /// The CPU card's title: the core the robot's description gives its MCU.
    pub fn processor_title(&self) -> String {
        // A firmware library runs on this computer; no core is emulated.
        if self.emulated_mcu() {
            s::mcu_emulated_core(&self.core_name())
        } else {
            self.core_name()
        }
    }
    pub(crate) fn core_name(&self) -> String {
        self.mcu_chip.core.clone().unwrap_or_else(s::term_mcu)
    }
    /// The chips as the description names them: the MCU's and the Linux one's.
    pub(crate) fn chip_names(&self) -> (String, String) {
        let chip = |named: &Option<String>, fallback: String| named.clone().unwrap_or(fallback);
        (
            chip(&self.mcu_chip.chip, s::term_mcu()),
            chip(&self.linux_chip, s::term_linux_cpu()),
        )
    }

    /// The rows of the CPU card, in the order of data/channels.json.
    pub fn processor(&self) -> Vec<(String, String)> {
        let none = s::sensor_value_no_signal;
        let emulated = self.emulated_mcu();
        let if_emulated = |value: String| if emulated { value } else { none() };
        let told = self.live.sequence > 0;
        let pulses = |i: usize| {
            if told {
                self.live.pulses[i].to_string()
            } else {
                none()
            }
        };
        let file = [&self.config.flash, &self.config.mcu, &self.config.whole]
            .into_iter()
            .filter(|path| !path.as_os_str().is_empty())
            .find_map(|path| path.file_name())
            .map(|name| name.to_string_lossy().into_owned());
        data()
            .cpu
            .iter()
            .filter(|row| *row != "rays" || self.geometry.lidar.is_some())
            .map(|row| match row.as_str() {
                "engine" => (
                    s::mcu_engine(),
                    if emulated {
                        "Rust · Thumb-2".into()
                    } else {
                        s::settings_native_library()
                    },
                ),
                "clock" => {
                    let told = self.mcu.hclk_hz;
                    let hz = if told > 0 { told.into() } else { HZ as u64 };
                    (
                        s::mcu_clock(),
                        if_emulated(format!("{} MHz", hz / 1_000_000)),
                    )
                }
                "tick" => (s::mcu_tick(), self.ticks().to_string()),
                "flash" => (s::mcu_flash(), if_emulated("256 KiB".into())),
                "ram" => (s::mcu_ram(), if_emulated("64 KiB".into())),
                "firmware" => (s::mcu_firmware(), file.clone().unwrap_or_else(none)),
                "imu_rate" => (
                    s::mcu_report_imu_rate(),
                    match self.live.imu_hz {
                        0 => none(),
                        hz => format!("{hz} Hz"),
                    },
                ),
                "rays" => (
                    s::sensor_lidar(),
                    if told {
                        s::telemetry_rays(self.live.rays)
                    } else {
                        none()
                    },
                ),
                "encoder_left" => (self.board.encoder(true), pulses(0)),
                "encoder_right" => (self.board.encoder(false), pulses(1)),
                other => panic!("data/channels.json names no CPU row: {other}"),
            })
            .collect()
    }

    /// The registers of the CPU card; none where the run tells none.
    pub fn cpu_registers(&self) -> Option<Vec<(String, String)>> {
        self.has_registers().then(|| {
            data()
                .registers
                .iter()
                .map(|name| {
                    let shown = register_label(name);
                    let value = match self.value(name) {
                        Some(x) => format!("0x{x:08X}"),
                        None => s::sensor_value_no_signal(),
                    };
                    (shown, value)
                })
                .collect()
        })
    }

    pub fn has_registers(&self) -> bool {
        !self.registers.is_empty()
    }
    pub fn register_dump(&self) -> String {
        // Every register of the core, for the inspector; the CPU card's few are
        // the "registers" of data/channels.json.
        const ALL: [&str; 23] = [
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp",
            "lr", "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri",
        ];
        let line = |name| format!("{:12}  {}", register_label(name), self.register(name));
        let mut rows = ALL.iter().map(|&name| line(name)).collect::<Vec<_>>();
        if self.value("vtor").is_some() {
            rows.push(line("vtor"));
        }
        for (value, label) in [
            (self.bench_figure(self.mcu.replies), s::mcu_report_replies()),
            (
                self.bench_figure(self.mcu.imu_bytes),
                s::mcu_report_imu_bytes(),
            ),
            (self.bench_figure(self.mcu.imu_edges), "DRDY".to_owned()),
        ] {
            if let Some(v) = value {
                rows.push(format!("{label:12}  {v}"));
            }
        }
        rows.join("\n")
    }
    /// Whether the pin channel `source` can carry anything in this run.
    fn carries(&self, source: Source) -> bool {
        match source {
            linux if linux.of_linux() => self.config.board(),
            // Firmware libraries tell of the keys and bumpers too.
            Source::Keys | Source::Bumper => self.parts.motor_controller,
            _ => self.config.board() || self.config.bench(),
        }
    }
    /// The count of one channel: bytes, or the edges of a line. With
    /// unrecorded spans in the run it is only a lower bound.
    fn count(&self, source: Source) -> Option<String> {
        let n = self.transferred(source);
        let traced = self.running() || self.transfers.counts.iter().any(|&n| n > 0);
        if !traced || !self.carries(source) {
            return None;
        }
        let level = data()
            .channels
            .iter()
            .any(|c| c.source == source && c.level);
        let text = if level {
            s::mcu_node_edges(n)
        } else {
            format!("{n} B")
        };
        Some(if self.transfers.gaps.is_empty() {
            text
        } else {
            format!("≥ {text}")
        })
    }
    /// The counts of the rows of [`Row::all`]; a peripheral's row has none.
    pub fn peripheral_counts(&self) -> Vec<String> {
        Row::all()
            .into_iter()
            .map(|row| match row {
                Row::Peripheral(_) => String::new(),
                Row::Channel(i) => self
                    .count(data().channels[i].source)
                    .unwrap_or_else(s::sensor_value_no_signal),
            })
            .collect()
    }

    /// The name of each row of [`Row::all`]; see [`channels::row_names`].
    pub fn row_names(&self) -> Vec<Option<String>> {
        channels::row_names(&self.board, self.geometry.lidar.is_some())
    }

    /// What the inspector says of the chosen row's peripheral.
    pub fn peripheral_detail(&self, row: Row) -> Vec<(String, String)> {
        let none = s::sensor_value_no_signal;
        let or_none = |value: Option<String>| value.unwrap_or_else(none);
        let bench = self.config.bench();
        let told = |value: u64| self.bench_figure(value).map(|v| v.to_string());
        // The serial and SPI ports' status, which the bench alone reads.
        let status = |name: &str| {
            let value = self.value(name).map(|v| format!("0x{v:08X}"));
            bench.then(|| ("SR".to_owned(), or_none(value)))
        };
        let live = self.live.sequence > 0;
        let duty = |i: usize| live.then(|| format!("{} %", units::percent(self.live.duty[i])));
        let left = s::bus_left;
        let right = s::bus_right;
        let mut rows: Vec<(String, String)> = Vec::new();
        let mut put = |key: String, value: Option<String>| rows.push((key, or_none(value)));
        let mut last = None;
        match row.peripheral() {
            "usart1" => {
                put("TX".into(), self.count(Source::ConsoleTx));
                let line = self.consoles.stm.lines().last().map(|l| l.into_owned());
                put(s::mcu_last_line(), line);
                last = status("usart1.sr");
            }
            "usart2" => {
                let on = |way: &str, channel: &str| match self.board.get(channel) {
                    Some(channel) => format!("{way} · {channel}"),
                    None => way.to_owned(),
                };
                put(on("RX", "link_rx"), self.count(Source::LinkRx));
                put(on("TX", "link_tx"), self.count(Source::LinkTx));
                let version = self.bench_figure(u64::from(self.mcu.flags)).map(|flags| {
                    if flags & u64::from(MCU_VERSION) != 0 {
                        s::mcu_report_received()
                    } else {
                        s::mcu_report_pending()
                    }
                });
                put(s::mcu_report_version(), version);
                put(s::mcu_report_replies(), told(self.mcu.replies));
                if self.board.get("link").is_some() {
                    put("TLV 7".into(), told(self.mcu.reports));
                }
                let request = self
                    .bench_figure(u64::from(self.mcu.flags))
                    .filter(|&flags| flags & u64::from(MCU_MOVES) != 0)
                    .map(|_| {
                        let [forward, turn] = self.mcu.command;
                        format!(
                            "{} mm/s · {} rad/s",
                            units::millimetres_per_second(forward),
                            units::radians_per_second(turn)
                        )
                    });
                put(s::mcu_report_requests(), request);
                put(s::mcu_tick(), Some(self.ticks().to_string()));
                last = status("usart2.sr");
            }
            "spi2" => {
                put(s::mcu_report_transfers(), self.count(Source::Imu));
                put("DRDY".into(), self.count(Source::ImuDataReady));
                let rate = match self.live.imu_hz {
                    0 => None,
                    hz => Some(format!("{hz} Hz")),
                };
                put(s::mcu_report_imu_rate(), rate);
                let bytes = self.bench_figure(self.mcu.imu_bytes);
                put(s::mcu_report_imu_bytes(), bytes.map(|n| format!("{n} B")));
                last = status("spi2.sr");
            }
            "timers" => {
                if let Some(lamp) = self.board.get("lamp") {
                    let value = self.lamp().map(|pct| format!("{pct:.1} %"));
                    put(format!("{lamp} · LED"), value);
                }
                let motor = |key: &str, side: String, part: String| match self.board.get(key) {
                    Some(timer) => format!("{timer} · {side}"),
                    None => part,
                };
                put(
                    motor("left_motor", left(), s::mcu_node_left_motor()),
                    duty(0),
                );
                put(
                    motor("right_motor", right(), s::mcu_node_right_motor()),
                    duty(1),
                );
            }
            "gpio" => {
                put(self.board.encoder(true), self.count(Source::LeftEncoder));
                put(self.board.encoder(false), self.count(Source::RightEncoder));
                let ready = self.board.get("ready");
                let ready = ready.map_or_else(|| "DRDY".into(), |line| format!("{line} · DRDY"));
                put(ready, self.count(Source::ImuDataReady));
                put(s::bus_buttons(), bench.then(s::mcu_node_released));
                put(s::sensor_bumper(), live.then(|| switches(self.live.bumper)));
            }
            _ => {
                for channel in data().channels.iter().filter(|c| c.linux) {
                    let fitted = self.geometry.lidar.is_some();
                    if let Some(name) = channel.listed(&self.board, fitted) {
                        put(name, self.count(channel.source));
                    }
                }
            }
        }
        rows.extend(last);
        rows
    }
    /// The first lamp's brightness, percent, where something drives it.
    pub(crate) fn lamp(&self) -> Option<f64> {
        (self.has_registers() && self.mcu.lamp_pct >= 0.)
            .then_some(self.mcu.lamp_pct)
            .or(self.led)
    }

    /// The latest transfers of the chosen row's channels, newest first.
    pub fn latest_transfers(&self, row: Row) -> String {
        const LINES: usize = 8;
        let sources = row.sources();
        let mut events = Vec::new();
        for &source in &sources {
            let all = self.transfers.retained(source);
            events.extend((all.saturating_sub(LINES)..all).map(|i| self.transfers.of(source, i)));
        }
        events.sort_by_key(|e| std::cmp::Reverse((e.0, e.1)));
        events.truncate(LINES);
        if events.is_empty() {
            return s::mcu_latest_waiting();
        }
        let line = |e: &crate::transfers::Event| {
            let name = if sources.len() > 1 {
                format!("{:10} ", channels::source_name(e.1, &self.board))
            } else {
                String::new()
            };
            format!(
                "{:10.3} ms  {name}{:04X} {:04X}",
                e.0 as f64 / (HZ / 1000.),
                e.2,
                e.3
            )
        };
        events.iter().map(line).collect::<Vec<_>>().join("\n")
    }
}

/// A register's name as the screens write it.
fn register_label(name: &str) -> String {
    match name {
        "xpsr" => "xPSR".to_owned(),
        other => other.to_uppercase(),
    }
}

/// The bumper's switches in words, from its bits.
fn switches(bits: u32) -> String {
    match bits & 3 {
        1 => s::mcu_node_left_closed(),
        2 => s::mcu_node_right_closed(),
        3 => s::mcu_node_both_closed(),
        _ => s::sensor_value_open(),
    }
}
