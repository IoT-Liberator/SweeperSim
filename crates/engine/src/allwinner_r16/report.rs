// SPDX-License-Identifier: Apache-2.0
//! What the board tells about a run, as values. Each report comes with the AP
//! tick at which the board made it; one that happened at another moment says
//! when itself. Times in seconds or nanoseconds are the board's virtual time.

use super::RaySample;

/// The board's moment of the MCU tick `mcu`, in simulator ticks, given the AP
/// and MCU tick of the instant the link opened; unknown before that. `at` in a
/// report is this moment.
pub(crate) fn moment(epochs: Option<(u64, u64)>, mcu: u64) -> Option<u64> {
    let (ap_epoch, mcu_epoch) = epochs?;
    let ticks = i128::from(super::AP_CLOCK.tick(ap_epoch)) + i128::from(mcu) - i128::from(mcu_epoch);
    Some(ticks.max(0) as u64)
}

/// Whoever listens to a run.
pub(crate) type Listener<'a> = dyn FnMut(u64, Report) -> Result<(), String> + 'a;

pub(crate) enum Report {
    /// How the run was set up: processors, images, the world's magnetic field.
    Setup(String),
    /// A line the guest wrote to UART0.
    Console(String),
    /// A console line that marks progress, shown again by itself.
    Milestone(String),
    /// A status line of the MCU's console.
    McuConsole { text: String, at: Option<u64> },
    McuReset { source: &'static str, ticks: u64, count: u64, at: Option<u64> },
    McuReadyAfterReset { ticks: u64, inactive: u64 },
    /// The share of time each panel lamp's pin is high, at an MCU tick.
    Panel { pct: [Option<f64>; 4], mcu_ticks: u64 },
    Lamp { pct: f64, mcu_ticks: u64, at: Option<u64> },
    /// `[MCU tick, channel, a, b]`, the channels of [`super::Tap`].
    McuEvents { rows: Vec<[u64; 4]>, epochs: Option<(u64, u64)> },
    /// `[MCU tick, channel, a, b]`, the channels of [`super::LinuxTap`].
    LinuxEvents(Vec<[u64; 4]>),
    /// The scanner's turntable as it stands at `at` seconds.
    Scanner { at: f64, change: Scanner },
    /// The newest ray of every bearing since the last one.
    Scan(Vec<RaySample>),
    /// Sensor values that changed, at an MCU tick.
    Sense { mcu_ticks: u64, values: Vec<(std::sync::Arc<str>, f64)>, at: Option<u64> },
    /// Where the robot is, and the rays taken since the last pose.
    Pose { pose: [f64; 3], rays: u64 },
    /// A fault or a hand has changed something.
    Disturbance { record: String, at_ns: u64 },
    /// The scheduled Start/Clean press.
    CleanPressed { at: f64, outcome: Result<Pressed, String> },
    StartUnresolved,
    ServicesUp { at: f64 },
    /// Where the run stands; paced by the wall clock.
    Progress(Box<Progress>),
    Maps(Box<Maps>),
    /// A line of the robot's own map, worded in [`super::RobotMap`].
    RobotMap(String),
    KernelMessage(String),
    /// What a chip says about itself.
    Notice(String),
    ScannerTotals { sent: u64, skipped: u64, rays: u64 },
    ExploreOk,
    ExploreUnresolved(Option<String>),
    CpuTotals { irq: u64, svc: u64, virtual_s: f64, wall_s: f64 },
    LinkTotals(LinkTotals),
    ClockTotals(Clocks),
    Worker(Box<WorkerTotals>),
    Coupling { slices: u64, with_ap_bytes: u64, caught_up: u64, ap_waited_s: f64, mcu_host_s: f64 },

    // The answers to the commands of a run.
    Paused(bool),
    Tracing(bool),
    Key { key: char, acknowledged: bool },
    Uart0Queued { ticket: u64, count: usize },
    Uart0Drained,
    RobotMapEvery(Option<f64>),
    FaultApplied { id: u64, at_ns: u64 },
    /// The run stopped where `pause-at` asked.
    Deadline { ap_ticks: u64 },
    Inspected(Result<crate::processor::Inspected, String>),
    /// A command that cannot be done; `ticket` when it was console input.
    Refused { ticket: Option<u64>, why: String },
}

#[derive(Clone, Copy)]
pub(crate) enum Scanner {
    Data { on: bool, rpm: f64 },
    MotorOn { drive: f64 },
    MotorOff { rpm: f64 },
    Speed { rpm: f64, drive: f64, sent: u64, skipped: u64 },
}

/// The panel keys as the board saw them after a press.
pub(crate) struct Pressed {
    pub acknowledged: bool,
    pub any_pressed: bool,
    pub count: u32,
    pub last: Option<&'static str>,
}

pub(crate) struct Progress {
    pub pc: u32,
    pub ap_ticks: u64,
    pub wall_s: f64,
    pub irq: u64,
    pub svc: u64,
    pub uart2_tx: u64,
    pub mcu_rx: u64,
    pub tlv7: u64,
    pub sync_gap_us: f64,
    pub sync_peak_us: f64,
    pub idle_s: f64,
    pub busy_s: f64,
    pub quanta: u64,
    pub wait_s: f64,
    pub worker_s: f64,
    pub saturated: u64,
}

/// The vendor application's shared maps, as dumped.
pub(crate) struct Maps {
    pub at: f64,
    pub files: Vec<MapFile>,
    pub busy_s: f64,
    pub idle_s: f64,
    pub host_us: u128,
}

pub(crate) struct MapFile {
    pub name: &'static str,
    /// Size, inode and FNV-1a of the file, when it could be read.
    pub found: Option<(usize, u32, u64)>,
    /// Where its pages were found.
    pub source: String,
}

pub(crate) struct LinkTotals {
    pub ap_tx: u64,
    pub mcu_tx: u64,
    pub pending: usize,
    pub ap_pending: usize,
    pub prelink: u64,
    pub version_crc: u64,
    pub tlv7: u64,
    pub resets: u64,
    pub rx_inactive: u64,
}

pub(crate) struct Clocks {
    pub realtime: bool,
    /// AP and MCU tick of the instant the link opened, and the MCU's latest.
    pub epochs: Option<(u64, u64, u64)>,
    pub sync_gap_us: f64,
    pub sync_peak_us: f64,
    pub sleep_gap_peak_us: f64,
}

pub(crate) struct WorkerTotals {
    pub describe: String,
    pub quanta: u64,
    pub wait: std::time::Duration,
    pub worker: std::time::Duration,
    pub saturated: u64,
}
