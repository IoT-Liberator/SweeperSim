// SPDX-License-Identifier: Apache-2.0
//! The MCU's screens in words: its card, registers, peripherals and the
//! traffic of its buses, from the plain figures of a run. The macOS app gets
//! them from [`Mcu`] too.
use crate::{
    board::Board,
    channels::{self, data, Row, Source, SOURCES},
    mcu_diagram::Hardware,
    strings as s, text,
    transfers::Event,
    units, Session, HZ,
};
use sweepersim_engine::{
    host::{LiveRow, McuRow, MCU_MOVES, MCU_VERSION},
    session::VirtualDuration,
};

/// The registers of the core, in the order the views list them.
const CORE_REGISTERS: [&str; 23] = [
    "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp", "lr",
    "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri",
];
/// Those of the serial and SPI ports.
const PORT_REGISTERS: [&str; 13] = [
    "usart1.sr",
    "usart1.brr",
    "usart1.cr1",
    "usart1.cr2",
    "usart1.cr3",
    "usart2.sr",
    "usart2.brr",
    "usart2.cr1",
    "usart2.cr2",
    "usart2.cr3",
    "spi2.sr",
    "spi2.cr1",
    "spi2.cr2",
];
/// The newest transfers a list shows.
pub const LATEST: usize = 8;
/// How long a panel key is held.
pub(crate) const KEY_HOLD: VirtualDuration = VirtualDuration(250_000_000);

/// A row of a card: what it is called and its value, none where none is told.
pub type Line = (String, Option<String>);

/// What the MCU's screens are worded from.
pub struct Mcu<'a> {
    pub board: &'a Board,
    /// The core the description gives the MCU, where the board names none.
    pub core: Option<&'a str>,
    /// The robot has a scanner.
    pub lidar: bool,
    /// The MCU alone is emulated, without Linux.
    pub bench: bool,
    /// The MCU is emulated from a flash image, with a chip to read.
    pub emulated: bool,
    /// The robot has a motor controller of its own.
    pub motor: bool,
    /// The run has an MCU: a board's or the one alone.
    pub mcu_run: bool,
    /// The run has a Linux board.
    pub linux_run: bool,
    /// The name of the firmware's file.
    pub file: Option<String>,
    /// The live row the views draw; sequence 0 until one is told.
    pub live: LiveRow,
    /// The row of the MCU alone, once it has told one.
    pub row: Option<McuRow>,
    /// Its registers by the engine's names; none but on an MCU alone.
    pub registers: Vec<(&'a str, u64)>,
    /// Transfers of each channel since the start, by channel number.
    pub counts: [u64; SOURCES],
    /// Transfers are counted: the run goes on, or has told some.
    pub traced: bool,
    /// Some of the run was not recorded.
    pub gaps: bool,
    /// The newest change of the panel keys: its tick and the keys held from
    /// then on, a bit each.
    pub key_event: Option<(u64, u64)>,
    /// The lamp's brightness, percent.
    pub lamp: Option<f64>,
    /// The last line of the MCU's console.
    pub line: Option<String>,
}

impl Mcu<'_> {
    fn told(&self) -> bool {
        self.live.sequence > 0
    }
    fn value(&self, name: &str) -> Option<u64> {
        let found = self.registers.iter().find(|row| row.0 == name);
        found.map(|row| row.1)
    }
    /// The register `name` in hexadecimal.
    pub fn register(&self, name: &str) -> Option<String> {
        self.value(name).map(|x| format!("0x{x:08X}"))
    }
    /// The row of the MCU alone, once it has told its registers.
    fn state(&self) -> Option<&McuRow> {
        self.row.as_ref().filter(|_| !self.registers.is_empty())
    }
    /// The MCU's tick the run has reached.
    pub fn tick(&self) -> Option<String> {
        self.told().then(|| crate::ticks(self.live.ns).to_string())
    }
    /// The bumper's switches, where something can press them: an MCU alone
    /// without a body has nothing to feel.
    pub(crate) fn bumper(&self) -> Option<String> {
        let felt = self.row.is_none_or(|row| row.flags & MCU_MOVES != 0);
        (self.told() && felt).then(|| switches(self.live.bumper))
    }
    /// The core the MCU has.
    pub fn core_name(&self) -> String {
        let core = self.board.get("mcu_core").or(self.core);
        core.map_or_else(s::term_mcu, str::to_owned)
    }
    /// The CPU card's title.
    pub fn processor_title(&self) -> String {
        // A firmware library runs on this computer; no core is emulated.
        if self.emulated {
            s::mcu_emulated_core(&self.core_name())
        } else {
            self.core_name()
        }
    }
    /// The run is of firmware libraries alone: no MCU, no buses, no pins but
    /// the keys' and bumpers'.
    pub(crate) fn library(&self) -> bool {
        !self.mcu_run
    }
    /// The panel keys in words: released, or which are pressed.
    fn held(&self) -> String {
        let now = crate::ticks(self.live.ns);
        let held = self
            .key_event
            .filter(|&(tick, _)| now < tick + crate::ticks(KEY_HOLD.0));
        let mask = held.map_or(0, |(_, mask)| mask);
        // The letters on the robot's keys, which a wire has room for.
        let pressed: Vec<_> = ["A", "B", "C"]
            .into_iter()
            .enumerate()
            .filter(|(i, _)| mask >> i & 1 != 0)
            .map(|(_, name)| name)
            .collect();
        if pressed.is_empty() {
            s::mcu_node_released()
        } else {
            s::mcu_node_pressed(&pressed.join("+"))
        }
    }
    /// What the buttons' wire says: the edges where some were recorded, else
    /// what is known of the keys.
    pub(crate) fn keys(&self) -> Option<String> {
        // The bench presses no key.
        if self.bench && self.row.is_some() {
            return Some(s::mcu_node_released());
        }
        let n = self.counts[Source::Keys as usize];
        let recorded = !self.library() && (n > 0 || !self.gaps);
        self.count(Source::Keys)
            .filter(|_| recorded)
            .or_else(|| self.told().then(|| self.held()))
    }

    /// The MCU's clock: what it runs at, else what the board says.
    pub fn clock(&self) -> Option<String> {
        let told = self.row.map_or(0, |row| row.hclk_hz);
        let mhz = (told > 0).then(|| (told / 1_000_000).to_string());
        let mhz = mhz.or_else(|| self.board.get("clock").map(str::to_owned));
        mhz.map(|mhz| format!("{mhz} MHz"))
    }

    /// The rows of the CPU card, in the order of data/channels.json, each with
    /// its id there.
    pub fn processor(&self) -> Vec<(&'static str, Line)> {
        let size = |key: &str| self.board.get(key).map(|k| format!("{k} KiB"));
        let pulses = |i: usize| self.told().then(|| self.live.pulses[i].to_string());
        data()
            .cpu
            .iter()
            .filter(|row| *row != "rays" || self.lidar)
            .map(|id| {
                let line = match id.as_str() {
                    "engine" => (
                        s::mcu_engine(),
                        Some(if self.emulated {
                            "Rust · Thumb-2".into()
                        } else {
                            s::settings_native_library()
                        }),
                    ),
                    "clock" => (s::mcu_clock(), self.clock()),
                    "tick" => (s::mcu_tick(), self.tick()),
                    "flash" => (s::mcu_flash(), size("mcu_flash_kib")),
                    "ram" => (s::mcu_ram(), size("mcu_ram_kib")),
                    "firmware" => (s::mcu_firmware(), self.file.clone()),
                    "imu_rate" => {
                        let none = || self.library().then(s::status_not_simulated);
                        (s::mcu_report_imu_rate(), self.imu_rate().or_else(none))
                    }
                    "rays" => (
                        s::sensor_lidar(),
                        self.told().then(|| s::telemetry_rays(self.live.rays)),
                    ),
                    "encoder_left" => (self.board.encoder(true), pulses(0)),
                    "encoder_right" => (self.board.encoder(false), pulses(1)),
                    other => panic!("data/channels.json names no CPU row: {other}"),
                };
                (id.as_str(), line)
            })
            .collect()
    }
    fn imu_rate(&self) -> Option<String> {
        (self.live.imu_hz > 0).then(|| format!("{} Hz", self.live.imu_hz))
    }

    /// The registers of the CPU card; none where the run tells none.
    pub fn cpu_registers(&self) -> Option<Vec<Line>> {
        self.state()?;
        let rows = data().registers.iter();
        Some(
            rows.map(|name| (register_label(name), self.register(name)))
                .collect(),
        )
    }

    fn register_line(&self, name: &str, width: usize) -> String {
        let value = self.register(name).unwrap_or_else(|| "—".into());
        format!("{:width$}  {value}", register_label(name))
    }
    /// Every register of the core and what the MCU alone has counted, for the
    /// details window.
    pub fn register_dump(&self) -> String {
        let mut rows: Vec<_> = CORE_REGISTERS
            .iter()
            .map(|name| self.register_line(name, 12))
            .collect();
        if self.value("vtor").is_some() {
            rows.push(self.register_line("vtor", 12));
        }
        if let Some(row) = self.state() {
            for (label, value) in [
                (s::mcu_report_replies(), row.replies),
                (s::mcu_report_imu_bytes(), row.imu_bytes),
                ("DRDY".to_owned(), row.imu_edges),
            ] {
                rows.push(format!("{label:12}  {value}"));
            }
        }
        rows.join("\n")
    }
    /// What runs on the MCU and at which clock, for the chip of the diagram.
    pub fn chip_line(&self) -> String {
        let runs = if self.mcu_run {
            self.core_name()
        } else {
            s::settings_native_library()
        };
        [Some(runs), self.clock()]
            .into_iter()
            .flatten()
            .collect::<Vec<_>>()
            .join(" · ")
    }
    /// The values written on the chip of the diagram.
    pub fn chip_values(&self) -> Vec<Line> {
        let named = |name: &str| (name.to_uppercase(), self.register(name));
        let mut values = Vec::new();
        if self.bench {
            values.extend([named("pc"), named("sp")]);
        }
        values.push((s::mcu_tick(), self.tick()));
        values
    }
    /// Every register of the core and of the ports.
    pub fn all_registers(&self) -> String {
        let names = CORE_REGISTERS.iter().chain(&PORT_REGISTERS);
        let rows: Vec<_> = names.map(|name| self.register_line(name, 14)).collect();
        rows.join("\n")
    }

    /// Whether the pin channel `source` can carry anything in this run.
    fn carries(&self, source: Source) -> bool {
        match source {
            linux if linux.of_linux() => self.linux_run,
            // Firmware libraries tell of the keys and bumpers too.
            Source::Keys | Source::Bumper => self.motor,
            _ => self.mcu_run,
        }
    }
    /// The count of one channel: bytes, or the edges of a line. With
    /// unrecorded spans in the run it is only a lower bound.
    pub fn count(&self, source: Source) -> Option<String> {
        self.counted(source, true)
    }
    /// [`Mcu::count`], an edge count with its word or without.
    pub(crate) fn counted(&self, source: Source, word: bool) -> Option<String> {
        let n = self.counts[source as usize];
        if !self.traced || !self.carries(source) {
            return None;
        }
        let level = data()
            .channels
            .iter()
            .any(|c| c.source == source && c.level);
        let text = match level {
            true if word => s::mcu_node_edges(n),
            true => n.to_string(),
            false => format!("{n} B"),
        };
        // At least none says nothing.
        Some(if self.gaps && n > 0 {
            format!("≥ {text}")
        } else {
            text
        })
    }

    /// What the list of peripherals writes at `row`: a channel's count. In a
    /// run of firmware libraries a bus that is not simulated says so once, at
    /// its peripheral, and the lines say what they read.
    pub fn listed_value(&self, row: Row) -> Option<String> {
        let bus = |peripheral: &str| !matches!(peripheral, "gpio" | "timers");
        match row {
            Row::Peripheral(i) => Some(match self.library() && bus(&data().peripherals[i].id) {
                true => s::status_not_simulated(),
                false => String::new(),
            }),
            Row::Channel(i) => {
                let channel = &data().channels[i];
                if !self.library() {
                    return self.count(channel.source);
                }
                let pulses = |i: usize| self.told().then(|| self.live.pulses[i].to_string());
                match channel.source {
                    Source::LeftEncoder => pulses(0),
                    Source::RightEncoder => pulses(1),
                    Source::Keys => self.keys(),
                    Source::Bumper => self.bumper(),
                    _ => Some(String::new()),
                }
            }
        }
    }

    /// The rows of a peripheral in a run of firmware libraries that differ from
    /// those of a run with an MCU.
    fn library_detail(&self, peripheral: &str) -> Option<Vec<Line>> {
        let none = |key: String| (key, Some(s::status_not_simulated()));
        let bus = || none(s::mcu_report_transfers());
        let pulses = |i: usize| self.told().then(|| self.live.pulses[i].to_string());
        Some(match peripheral {
            "usart1" => {
                let line = self.line.clone();
                let line = line.map(|line| (s::mcu_last_line(), Some(line)));
                std::iter::once(none("TX".into())).chain(line).collect()
            }
            "usart2" => vec![bus(), (s::mcu_tick(), self.tick())],
            "gpio" => vec![
                (self.board.encoder(true), pulses(0)),
                (self.board.encoder(false), pulses(1)),
                none("DRDY".into()),
                (s::bus_buttons(), self.keys()),
                (s::sensor_bumper(), self.bumper()),
            ],
            "timers" => return None,
            _ => vec![bus()],
        })
    }

    /// What the inspector says of the chosen row's peripheral.
    pub fn peripheral_detail(&self, row: Row) -> Vec<Line> {
        let simulated = self
            .library()
            .then(|| self.library_detail(row.peripheral()));
        if let Some(rows) = simulated.flatten() {
            return rows;
        }
        let state = self.state();
        let told = |value: fn(&McuRow) -> u64| state.map(|row| value(row).to_string());
        // The serial and SPI ports' status, which the bench alone reads.
        let status = |name: &str| self.bench.then(|| ("SR".to_owned(), self.register(name)));
        let duty = |i: usize| {
            self.told()
                .then(|| format!("{} %", units::percent(self.live.duty[i])))
        };
        let mut rows: Vec<Line> = Vec::new();
        let mut put = |key: String, value: Option<String>| rows.push((key, value));
        let mut last = None;
        match row.peripheral() {
            "usart1" => {
                put("TX".into(), self.count(Source::ConsoleTx));
                put(s::mcu_last_line(), self.line.clone());
                last = status("usart1.sr");
            }
            "usart2" => {
                let on = |way: &str, channel: &str| match self.board.get(channel) {
                    Some(channel) => format!("{way} · {channel}"),
                    None => way.to_owned(),
                };
                put(on("RX", "link_rx"), self.count(Source::LinkRx));
                put(on("TX", "link_tx"), self.count(Source::LinkTx));
                let version = state.map(|row| {
                    if row.flags & MCU_VERSION != 0 {
                        s::mcu_report_received()
                    } else {
                        s::mcu_report_pending()
                    }
                });
                put(s::mcu_report_version(), version);
                put(s::mcu_report_replies(), told(|row| row.replies));
                if self.board.get("link").is_some() {
                    put("TLV 7".into(), told(|row| row.reports));
                }
                let request = state.filter(|row| row.flags & MCU_MOVES != 0).map(|row| {
                    let [forward, turn] = row.command;
                    format!(
                        "{} mm/s · {} rad/s",
                        units::millimetres_per_second(forward),
                        units::radians_per_second(turn)
                    )
                });
                put(s::mcu_report_requests(), request);
                put(s::mcu_tick(), self.tick());
                last = status("usart2.sr");
            }
            "spi2" => {
                put(s::mcu_report_transfers(), self.count(Source::Imu));
                put("DRDY".into(), self.count(Source::ImuDataReady));
                put(s::mcu_report_imu_rate(), self.imu_rate());
                let bytes = state.map(|row| format!("{} B", row.imu_bytes));
                put(s::mcu_report_imu_bytes(), bytes);
                last = status("spi2.sr");
            }
            "timers" => {
                if let Some(lamp) = self.board.get("lamp") {
                    let value = self.lamp.map(|pct| format!("{pct:.1} %"));
                    put(format!("{lamp} · LED"), value);
                }
                let motor = |key: &str, side: String, part: String| match self.board.get(key) {
                    Some(timer) => format!("{timer} · {side}"),
                    None => part,
                };
                put(
                    motor("left_motor", s::bus_left(), s::mcu_node_left_motor()),
                    duty(0),
                );
                put(
                    motor("right_motor", s::bus_right(), s::mcu_node_right_motor()),
                    duty(1),
                );
            }
            "gpio" => {
                put(self.board.encoder(true), self.count(Source::LeftEncoder));
                put(self.board.encoder(false), self.count(Source::RightEncoder));
                let ready = self.board.get("ready");
                let ready = ready.map_or_else(|| "DRDY".into(), |line| format!("{line} · DRDY"));
                put(ready, self.count(Source::ImuDataReady));
                put(s::bus_buttons(), state.map(|_| s::mcu_node_released()));
                put(s::sensor_bumper(), self.bumper());
            }
            _ => {
                for channel in data().channels.iter().filter(|c| c.linux) {
                    if let Some(name) = channel.listed(self.board, self.lidar) {
                        put(name, self.count(channel.source));
                    }
                }
            }
        }
        rows.extend(last);
        rows
    }

    /// The `events` of the channels `sources`, newest first; each source's
    /// newest [`LATEST`] are enough.
    pub fn latest(&self, sources: &[Source], mut events: Vec<Event>) -> Vec<String> {
        events.sort_by_key(|e| std::cmp::Reverse((e.0, e.1)));
        events.truncate(LATEST);
        let line = |e: &Event| {
            let name = if sources.len() > 1 {
                format!("{:10} ", channels::source_name(e.1, self.board))
            } else {
                String::new()
            };
            // The scanner's bytes are told a burst at a time: the first one
            // and how many.
            let reply = if e.1 == Source::Scanner {
                format!("{} B", e.3)
            } else {
                format!("{:02X}", e.3)
            };
            format!(
                "{:10.3} ms  {name}{:02X} {reply}",
                e.0 as f64 / (HZ / 1000.),
                e.2
            )
        };
        events.iter().map(line).collect()
    }
}

impl Session {
    /// A figure of the MCU alone, once it has told any.
    pub(crate) fn bench_figure(&self, value: u64) -> Option<u64> {
        self.has_registers().then_some(value)
    }
    /// What the MCU's screens are worded from.
    pub(crate) fn mcu_view(&self) -> Mcu<'_> {
        let file = [&self.config.flash, &self.config.mcu, &self.config.whole]
            .into_iter()
            .filter(|path| !path.as_os_str().is_empty())
            .find_map(|path| path.file_name())
            .map(|name| name.to_string_lossy().into_owned());
        let bench = self.config.bench();
        let mcu_run = self.config.board() || bench;
        Mcu {
            board: &self.board,
            core: self.mcu_chip.core.as_deref(),
            lidar: self.geometry.lidar.is_some(),
            bench,
            emulated: mcu_run && !self.config.flash.as_os_str().is_empty(),
            motor: self.parts.motor_controller,
            mcu_run,
            linux_run: self.config.board(),
            file,
            live: self.live,
            row: bench.then_some(self.mcu),
            registers: self
                .registers
                .iter()
                .map(|row| {
                    (
                        std::str::from_utf8(field(&row.name)).unwrap_or(""),
                        row.value,
                    )
                })
                .collect(),
            counts: self.transfers.counts,
            traced: self.running() || self.transfers.counts.iter().any(|&n| n > 0),
            gaps: !self.transfers.gaps.is_empty(),
            key_event: self
                .transfers
                .retained(Source::Keys)
                .checked_sub(1)
                .map(|i| {
                    let event = self.transfers.of(Source::Keys, i);
                    (event.0, event.2)
                }),
            lamp: self.lamp(),
            line: self.consoles.stm.lines().last().map(|l| l.into_owned()),
        }
    }
    /// The register `name` in hexadecimal.
    pub fn register(&self, name: &str) -> String {
        let value = self.registers.iter().find(|row| text(&row.name) == name);
        value.map_or_else(|| "—".into(), |row| format!("0x{:08X}", row.value))
    }

    /// The CPU card's title: the core the board names.
    pub fn processor_title(&self) -> String {
        self.mcu_view().processor_title()
    }
    /// What the diagram says beyond the board.
    pub(crate) fn hardware(&self) -> Hardware {
        let wheel = &self.geometry.wheels[0];
        Hardware {
            mcu_chip: self.mcu_chip.chip.clone(),
            linux_chip: self.linux_chip.clone(),
            ticks_per_turn: Some(wheel.ticks_per_rev),
            sample_hz: wheel.sample_hz,
            bumper_trigger: Some(self.geometry.bumper_trigger),
        }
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
        said(self.mcu_view().processor().into_iter().map(|row| row.1))
    }

    /// The registers of the CPU card; none where the run tells none.
    pub fn cpu_registers(&self) -> Option<Vec<(String, String)>> {
        self.mcu_view().cpu_registers().map(said)
    }

    pub fn has_registers(&self) -> bool {
        !self.registers.is_empty()
    }
    pub fn register_dump(&self) -> String {
        self.mcu_view().register_dump()
    }
    /// The counts of the rows of [`Row::all`]; a peripheral's row has none.
    pub fn peripheral_counts(&self) -> Vec<String> {
        let view = self.mcu_view();
        Row::all()
            .into_iter()
            .map(|row| {
                view.listed_value(row)
                    .unwrap_or_else(s::sensor_value_no_signal)
            })
            .collect()
    }

    /// The name of each row of [`Row::all`]; see [`channels::row_names`].
    pub fn row_names(&self) -> Vec<Option<String>> {
        channels::row_names(&self.board, self.geometry.lidar.is_some())
    }

    /// What the inspector says of the chosen row's peripheral.
    pub fn peripheral_detail(&self, row: Row) -> Vec<(String, String)> {
        said(self.mcu_view().peripheral_detail(row))
    }
    /// The first lamp's brightness, percent, where something drives it.
    pub(crate) fn lamp(&self) -> Option<f64> {
        (self.has_registers() && self.mcu.lamp_pct >= 0.)
            .then_some(self.mcu.lamp_pct)
            .or(self.led)
    }

    /// The latest transfers of the chosen row's channels, newest first.
    pub fn latest_transfers(&self, row: Row) -> String {
        let sources = row.sources();
        let mut events = Vec::new();
        for &source in &sources {
            let all = self.transfers.retained(source);
            events.extend((all.saturating_sub(LATEST)..all).map(|i| self.transfers.of(source, i)));
        }
        let lines = self.mcu_view().latest(&sources, events);
        if !lines.is_empty() {
            lines.join("\n")
        } else if self.parts.logic_analyzer {
            s::mcu_latest_waiting()
        } else {
            // A firmware library moves no bytes on a bus.
            s::status_not_simulated()
        }
    }
}

/// The bytes of a row's name, which a zero byte ends.
fn field(name: &[u8]) -> &[u8] {
    name.split(|&b| b == 0).next().unwrap_or_default()
}

/// Rows as text, "no signal" where none is told.
fn said(lines: impl IntoIterator<Item = Line>) -> Vec<(String, String)> {
    let none = s::sensor_value_no_signal;
    let lines = lines.into_iter();
    lines
        .map(|(key, value)| (key, value.unwrap_or_else(none)))
        .collect()
}

/// A register's name as the screens write it: `xpsr` as xPSR, `usart1.sr` as
/// USART1 · SR.
pub fn register_label(name: &str) -> String {
    match name {
        "xpsr" => "xPSR".to_owned(),
        other => other.to_uppercase().replace('.', " · "),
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
