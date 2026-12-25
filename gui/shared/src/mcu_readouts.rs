// SPDX-License-Identifier: Apache-2.0
//! The MCU's registers and the traffic of its buses, as the apps print them.
use crate::{strings as s, text, timeline::channel_name, Session, HZ};
use sweepersim_engine::host::MCU_VERSION;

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
    pub fn processor(&self) -> Vec<(String, String)> {
        let mut v = vec![
            (s::mcu_engine(), self.mode_name()),
            (s::mcu_clock(), format!("{} MHz", HZ as u64 / 1000000)),
            (s::mcu_tick(), self.ticks().to_string()),
            (s::sensor_imu(), format!("{} Hz", self.live.imu_hz)),
        ];
        if self.config.bench() || self.config.board() {
            v.extend([
                ("PC".into(), self.register("pc")),
                ("SP".into(), self.register("sp")),
                ("LR".into(), self.register("lr")),
            ]);
            if self.has_registers() {
                v.extend([
                    ("xPSR".into(), self.register("xpsr")),
                    ("IPSR".into(), self.register("ipsr")),
                    ("PRIMASK".into(), self.register("primask")),
                ]);
            }
            if self.value("vtor").is_some() {
                v.push(("VTOR".into(), self.register("vtor")));
            }
        } else {
            let r = self.live;
            v.extend([
                (s::sensor_lidar(), s::telemetry_rays(r.rays.into())),
                (
                    format!("{} L", s::telemetry_encoders()),
                    r.pulses[0].to_string(),
                ),
                (
                    format!("{} R", s::telemetry_encoders()),
                    r.pulses[1].to_string(),
                ),
            ]);
        }
        v
    }
    pub fn has_registers(&self) -> bool {
        !self.registers.is_empty()
    }
    pub fn register_dump(&self) -> String {
        const NAMES: [&str; 23] = [
            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11", "r12", "sp",
            "lr", "pc", "xpsr", "primask", "control", "ipsr", "msp", "psp", "basepri",
        ];
        let mut rows = NAMES
            .iter()
            .map(|&name| {
                let shown = if name == "xpsr" {
                    "xPSR".to_owned()
                } else {
                    name.to_uppercase()
                };
                format!("{shown:12}  {}", self.register(name))
            })
            .collect::<Vec<_>>();
        if self.value("vtor").is_some() {
            rows.push(format!("{:12}  {}", "VTOR", self.register("vtor")));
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
    pub fn transfers(&self, bus: usize) -> String {
        let mut rows = vec![format!(
            "{}   ·   {}",
            channel_name(bus),
            s::latest_events(self.transfers.counts[bus] as u64)
        )];
        if bus == 2 || bus == 3 {
            rows.push(format!("RX · CH6    {:>14} B", self.transfers.counts[3]));
            rows.push(format!("TX · CH7    {:>14} B", self.transfers.counts[2]));
            if let Some(n) = self.bench_figure(self.mcu.replies) {
                rows.push(format!("{:<11}{n:>15}", s::mcu_report_replies()))
            }
            if let Some(flags) = self.bench_figure(u64::from(self.mcu.flags)) {
                let state = if flags & u64::from(MCU_VERSION) != 0 {
                    s::mcu_report_received()
                } else {
                    s::mcu_report_pending()
                };
                rows.push(format!("{:<11}{state:>15}", s::mcu_report_version()))
            }
        } else if matches!(bus, 4 | 5) {
            for (name, value) in [
                (s::mcu_report_imu_bytes(), self.mcu.imu_bytes),
                ("DRDY".to_owned(), self.mcu.imu_edges),
            ] {
                if let Some(v) = self.bench_figure(value) {
                    rows.push(format!("{name:<12}{v:>14}"))
                }
            }
        }
        if self.config.bench() {
            let port = match bus {
                1 => Some("usart1.sr"),
                2 | 3 => Some("usart2.sr"),
                4 | 5 => Some("spi2.sr"),
                _ => None,
            };
            if let Some(name) = port {
                if let Some(sr) = self.value(name) {
                    rows.push(format!("SR              0x{sr:08X}"))
                }
            }
        }
        rows.push(format!("{:<11}{:>15}", s::mcu_report_tick(), self.ticks()));
        if self.transfers.counts[bus] == 0 {
            rows.push(s::mcu_latest_waiting())
        } else {
            rows.extend(
                self.recent(bus)
                    .lines()
                    .skip(1)
                    .take(8usize.saturating_sub(rows.len()))
                    .map(str::to_owned),
            )
        }
        rows.join("\n")
    }
}
