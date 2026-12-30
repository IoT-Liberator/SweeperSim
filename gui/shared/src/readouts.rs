// SPDX-License-Identifier: Apache-2.0
//! A run's values as the apps print them. Front ends own widgets, never the wire format.
use crate::strings as s;
use crate::units;
use crate::{
    channels::data,
    channels::Source,
    column::{self, reading, Tile},
    geometry::Drawn,
    Session, HZ,
};
use sweepersim_engine::host::RayRow;

/// The titles of [`Session::tiles`]; the IMU is named with its bus where the
/// board tells it.
pub fn tile_titles(imu_bus: Option<&str>, lidar: bool) -> Vec<String> {
    let mut all = vec![
        s::telemetry_position(),
        s::telemetry_velocity(),
        s::telemetry_wheel_pwm(),
        s::telemetry_encoders(),
        imu_bus.map_or_else(s::sensor_imu, s::telemetry_imu),
    ];
    if lidar {
        all.push(s::telemetry_lidar());
    }
    all
}

/// An IMU's sample rate, nothing where none is told.
pub(crate) fn rate(hz: u32) -> String {
    if hz == 0 {
        String::new()
    } else {
        format!("{hz} Hz")
    }
}

impl Session {
    pub fn phase(&self) -> String {
        if !self.running() {
            s::phase_stopped()
        } else if self.stopping {
            s::phase_stopping()
        } else if self.paused {
            s::phase_paused()
        } else {
            s::phase_running()
        }
    }
    pub fn mode_name(&self) -> String {
        if self.config.board() {
            s::status_mode_board()
        } else if self.config.bench() {
            s::bench_title()
        } else {
            s::settings_native_library()
        }
    }
    /// The title of the MCU's diagram and what runs beside the MCU.
    pub fn diagram_heading(&self) -> (String, String) {
        let beside = if self.config.bench() {
            s::mcu_runs_alone()
        } else {
            s::mcu_runs_with_linux()
        };
        (self.mode_name(), beside)
    }
    pub fn status_line(&self) -> String {
        let t = self.ticks();
        let ms = t / (HZ as u64 / 1000);
        let mut parts = vec![
            self.phase(),
            format!("T+{:02}:{:02}.{:03}", ms / 60000, ms / 1000 % 60, ms % 1000),
        ];
        if self.parts.motor_controller {
            parts.push(format!("{} {t}", s::mcu_tick()));
        }
        parts.push(self.mode_name());
        parts.join("   ·   ")
    }
    /// The status bar's right end: the modelled clock of a motor controller
    /// and the physics, then the scene. The clock only where the board tells
    /// it.
    pub fn clock_line(&self) -> String {
        let scene = self.scene.name.clone().unwrap_or_else(s::menu_scene);
        if !self.parts.motor_controller {
            return scene;
        }
        let physics = format!("{}  ·  {scene}", s::status_sync_rapier());
        match self.board.get("clock") {
            Some(clock) => format!("{}     {physics}", s::status_modelled_time(clock)),
            None => physics,
        }
    }
    /// The robot's column is headed by its name and the run's phase.
    pub fn column_title(&self) -> String {
        format!(
            "{}  ·  {}",
            crate::robot_model::name_of(self.config.robot_value()),
            self.phase()
        )
    }
    /// The line under the MCU console, with its port where the board has one.
    pub fn console_port(&self) -> String {
        let port = self.board.get("console");
        port.map_or_else(s::mcu_node_readonly, s::panel_readonly)
    }
    /// The analyzer's channels as its choice names them, in the order of
    /// data/channels.json.
    pub fn channel_names(&self) -> Vec<String> {
        let channels = data().channels.iter();
        channels
            .map(|c| c.name(&self.board).unwrap_or_default())
            .collect()
    }
    pub fn keys_title(&self) -> String {
        self.parts.keys_title()
    }
    /// A key or a phone command does something only while the run goes on.
    pub fn keys_act(&self) -> bool {
        self.running() && !self.paused
    }
    pub fn tiles(&self) -> Vec<Tile> {
        // A count is only true if the run was recorded throughout.
        let whole = self.transfers.gaps.is_empty();
        column::tiles(
            self.live,
            self.parts.motor_controller && self.board.get("ready").is_some(),
            self.bench_figure(self.mcu.imu_edges).filter(|_| whole),
            if whole {
                self.transferred(Source::ImuDataReady)
            } else {
                0
            },
            self.geometry.lidar.is_some(),
        )
    }
    pub fn sensor_summary(&self) -> String {
        self.geometry
            .callouts()
            .iter()
            .map(|c| format!("{} {}", c.name, reading(self.live, c.part).detail))
            .collect::<Vec<_>>()
            .join(", ")
    }
    /// The console's line count, or that no Linux runs.
    pub fn console_count(&self, linux: bool) -> String {
        if linux && self.config.bench() {
            return s::status_not_simulated();
        }
        let console = if linux {
            &self.consoles.linux
        } else {
            &self.consoles.stm
        };
        s::panel_console_count(console.received())
    }
    pub fn cursor_time(&self, review: u64) -> String {
        format!("{:.3} ms", self.timeline_end(review) * 1000.)
    }
    pub fn timeline_end(&self, review: u64) -> f64 {
        review.min(self.ticks().max(self.transfers.newest())) as f64 / HZ
    }
    /// The CSV of the scan, or of the transfers up to `tick`, as a job for a
    /// thread of its own: the window only hands over a copy.
    pub fn csv(
        &self,
        rays: bool,
        mcu: bool,
        linux: bool,
        tick: u64,
    ) -> Box<dyn FnOnce() -> String + Send> {
        if rays {
            let rays = self.rays.clone();
            return Box::new(move || scan_csv(&rays));
        }
        let events = self.transfers.events.clone();
        let gaps = self.transfers.gaps.clone();
        Box::new(move || {
            crate::transfers::csv(
                events
                    .iter()
                    .filter(|e| e.0 <= tick && if e.1.of_linux() { linux } else { mcu }),
                &gaps,
                tick,
            )
        })
    }
    pub fn active_rays(&self) -> impl Iterator<Item = &RayRow> {
        self.rays.iter().filter(move |ray| {
            self.live
                .ns
                .checked_sub(ray.ns)
                .is_some_and(|age| age <= 500_000_000)
        })
    }
    /// The line under the LiDAR scope's window, or under the map's.
    pub fn map_window_summary(&self, lidar_scope: bool) -> String {
        if lidar_scope {
            return format!(
                "{} rpm   ·   {}",
                units::rpm(self.live.rpm),
                s::inspector_current_rays(self.active_rays().count() as u64)
            );
        }
        let m = &self.map;
        if m.grid.is_empty() {
            return s::map_waiting();
        }
        let fit = if m.fitted() {
            s::map_fit(
                &format!("{:.2}", m.head.rms * 100.),
                &format!("{:.2}", m.head.peak * 100.),
            )
        } else {
            m.unfitted()
        };
        format!(
            "{}   ·   {fit}",
            s::map_size(
                &m.head.width.to_string(),
                &m.head.height.to_string(),
                m.head.pairs.into()
            )
        )
    }
}

/// Where panes turned the light of `ray`, and after that where it really
/// ended: the mirrored part to draw, starting where the straight part stops.
/// Empty for a ray that went straight, which stops at `ray.to`.
pub fn mirrored(ray: &RayRow) -> &[[f64; 3]] {
    match ray.turns {
        0 => &[],
        turns => &ray.path[..ray.path.len().min(turns as usize + 1)],
    }
}

/// The turn of the scanner as a CSV, in the columns the engine defines.
fn scan_csv(rays: &[RayRow]) -> String {
    let preview = rays.first().is_some_and(|r| r.preview == 1);
    let rows = rays.iter().map(|r| {
        let ([ox, oy, _], [x, y, _]) = (r.from, r.to);
        (crate::ticks(r.ns), r.bin, [ox, oy, x, y, r.metres])
    });
    sweepersim_engine::view::scan_csv(rows, preview)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_scan_csv_has_the_columns_of_every_app() {
        let ray = RayRow {
            ns: 1_000_000,
            bin: 3,
            from: [1., 2., 0.1],
            to: [3.5, 2., 0.1],
            metres: 2.5,
            ..RayRow::default()
        };
        assert_eq!(
            scan_csv(&[ray]),
            "source,tick,bin,origin_x_m,origin_y_m,end_x_m,end_y_m,range_m,valid\n\
             scan,72000,3,1.0,2.0,3.5,2.0,2.5,1\n"
        );
    }
}
