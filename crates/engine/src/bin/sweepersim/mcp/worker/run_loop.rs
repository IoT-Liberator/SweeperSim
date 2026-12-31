// SPDX-License-Identifier: Apache-2.0
//! A `run` request: the session advanced until its time, a stop condition, a
//! pause or a failure.

use super::*;

impl Worker {
    fn stop_failure(&self, report: &StopReport) -> Option<Value> {
        match &report.reason {
            StopReason::Failed(e) => Some(failure(e)),
            _ => None,
        }
    }

    pub(super) fn run(&mut self, command: &Value, requests: &mpsc::Receiver<Value>) {
        let ms = command["ms"].as_u64();
        let conditions = command["until"].as_array().cloned().unwrap_or_default();
        let Ok(info) = self.info() else {
            return self.done(json!({"error":{"code":"firmware_error","message":"session lost"}}));
        };
        if info.state != SessionState::Paused {
            return self.done(
                json!({"error":{"code":"invalid_state","message":"a run needs a paused session"}}),
            );
        }
        let start = info.clock.committed.0;
        let target = ms.map(|ms| start.saturating_add(ms.saturating_mul(MS)));
        let mut travel = Travel::from(self.pose);
        let mut still_ms = 0u64;
        if self.board {
            return self.run_board(start, target, &conditions, requests);
        }
        loop {
            let now = self.info().map_or(start, |i| i.clock.committed.0);
            if target.is_some_and(|t| now >= t) {
                return self.done(json!({"stop":"time"}));
            }
            if requests.try_recv().is_ok_and(|r| r["op"] == "pause") {
                return self.done(json!({"stop":"paused"}));
            }
            let remaining = target.map_or(CHUNK_MS, |t| (t - now).div_ceil(MS));
            let count = NonZeroU32::new(remaining.min(CHUNK_MS) as u32).unwrap_or(NonZeroU32::MIN);
            let report = match self.session.step(self.key, StepUnit::NativeTick, count) {
                Ok(report) => report,
                Err(e) => return self.done(json!({"error":failure(&e)})),
            };
            let failed = self.stop_failure(&report);
            let chunk = match self.chunk() {
                Ok(chunk) => chunk,
                Err(error) => return self.done(json!({"error":error})),
            };
            if let Some(error) = failed {
                return self.done(json!({"error":error}));
            }
            travel.to(now as f64 / MS as f64, self.pose[0], self.pose[1], None);
            let step_ms = u64::from(count.get());
            still_ms = if self.wheels.iter().all(|w| w.abs() < 0.002) {
                still_ms + step_ms
            } else {
                0
            };
            let hit = conditions
                .iter()
                .position(|c| match c["type"].as_str().unwrap_or("") {
                    "contact" => chunk.bumper_rose,
                    "cliff" => chunk.cliff_rose,
                    "console" => chunk.console.contains(c["text"].as_str().unwrap_or("\0")),
                    "position" => {
                        let at = |k: &str| c[k].as_f64().unwrap_or(f64::NAN);
                        (self.pose[0] - at("x")).hypot(self.pose[1] - at("y")) <= at("radius_m")
                    }
                    "distance" => {
                        travel.distance_m >= c["meters"].as_f64().unwrap_or(f64::INFINITY)
                    }
                    "stationary" => still_ms >= c["for_ms"].as_u64().unwrap_or(u64::MAX),
                    _ => self.sense_holds(c),
                });
            if hit.is_some() {
                return self.done(json!({"stop":"condition","matched":hit}));
            }
        }
    }

    fn sense_holds(&self, c: &Value) -> bool {
        let on = |name: &str| self.sense.get(name).is_some_and(|v| *v != 0.0);
        match c["type"].as_str().unwrap_or("") {
            "charging" => on("charger.charging"),
            "docked" => on("dock.present"),
            "battery_soc" => self.sense.get("battery.soc").is_some_and(|soc| {
                c["at_least"].as_f64().is_none_or(|v| *soc >= v)
                    && c["at_most"].as_f64().is_none_or(|v| *soc <= v)
            }),
            _ => false,
        }
    }

    /// A board runs to a deadline and pauses itself there. With conditions it
    /// runs in chunks, so that where it stops depends on virtual time only.
    fn run_board(
        &mut self,
        start: u64,
        target: Option<u64>,
        conditions: &[Value],
        requests: &mpsc::Receiver<Value>,
    ) {
        const BOARD_CHUNK_MS: u64 = 100;
        let end = self.end.map(|end| end.0);
        let target = match (target, end) {
            (Some(t), Some(e)) => Some(t.min(e)),
            (t, e) => t.or(e),
        };
        let mut now = start;
        loop {
            let mut deadline = target;
            if !conditions.is_empty() {
                let next = now.saturating_add(BOARD_CHUNK_MS * MS);
                deadline = Some(target.map_or(next, |t| t.min(next)));
            }
            let request = RunUntil {
                deadline: deadline.map(VirtualTime),
                ..RunUntil::default()
            };
            let ticket = match self.session.run_until(self.key, request) {
                Ok(ticket) => ticket,
                Err(e) => return self.done(json!({"error":failure(&e)})),
            };
            let mut console = String::new();
            let report = loop {
                let progress = self.session.poll_run(ticket);
                match self.chunk() {
                    Ok(chunk) => console.push_str(&chunk.console),
                    Err(error) => return self.done(json!({"error":error})),
                }
                match progress {
                    Ok(RunProgress::Complete(report)) => break report,
                    Ok(RunProgress::Running(_)) => {}
                    Err(e) => return self.done(json!({"error":failure(&e)})),
                }
                if requests.try_recv().is_ok_and(|r| r["op"] == "pause") {
                    let _ = self.session.pause(self.key, PauseCause::Requested);
                    let _ = self.chunk();
                    return self.done(json!({"stop":"paused"}));
                }
                std::thread::sleep(Duration::from_millis(5));
            };
            if let Some(error) = self.stop_failure(&report) {
                return self.done(json!({"error":error}));
            }
            let hit = conditions.iter().position(|c| match c["type"].as_str() {
                Some("console") => console.contains(c["text"].as_str().unwrap_or("\0")),
                _ => self.sense_holds(c),
            });
            if hit.is_some() {
                return self.done(json!({"stop":"condition","matched":hit}));
            }
            if !matches!(report.reason, StopReason::Deadline) {
                return self.done(json!({"stop":host_json::stop_reason(&report.reason)}));
            }
            now = deadline.unwrap_or(now);
            if target.is_some_and(|t| now >= t) {
                return self.done(json!({"stop":"time"}));
            }
        }
    }
}
