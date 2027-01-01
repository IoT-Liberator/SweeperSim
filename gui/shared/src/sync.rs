// SPDX-License-Identifier: Apache-2.0
//! The sync indicator, as the Mac's chip says it: what is in step with what,
//! how fast the run goes and by how much the two processors are apart.
use crate::{session::Session, speed, strings as s};
use std::collections::BTreeMap;
use sweepersim_engine::host::{PROGRESS_GAP, PROGRESS_LAGGING};

const OK: &str = "✓";
const LAGGING: &str = "⚠";
const NONE: &str = "–";

/// What the indicator is made from.
#[derive(Clone, Copy, Default)]
pub struct SyncState {
    pub bench: bool,
    pub motor: bool,
    pub running: bool,
    pub paused: bool,
    /// The speed reached, known only while the run moves.
    pub reached: Option<f64>,
    /// The offset of the two processors in ms, and whether it is too large.
    pub gap: Option<(f64, bool)>,
}

/// What the indicator says of one processor.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mark {
    InStep,
    Lagging,
    /// Nothing to say of it.
    Idle,
}

/// The indicator's parts.
pub struct Chip {
    /// The processors, each with its mark; the second of an MCU alone is not
    /// there to be marked, which `note` says.
    pub marks: Vec<(String, Option<Mark>)>,
    pub note: Option<String>,
    pub speed: Option<String>,
    /// How far the two processors are apart.
    pub offset: Option<String>,
    /// The whole in words, for a screen reader; empty where there is no chip.
    pub spoken: String,
}

impl SyncState {
    pub fn chip(&self) -> Chip {
        let speed = self
            .reached
            .filter(|_| self.running)
            .map(|speed| format!("{speed:.2}×"));
        let mut chip = Chip {
            marks: Vec::new(),
            note: None,
            speed: None,
            offset: None,
            spoken: String::new(),
        };
        if self.bench {
            let mcu = if self.running {
                Mark::InStep
            } else {
                Mark::Idle
            };
            chip.marks = vec![(s::term_mcu(), Some(mcu)), (s::term_linux_cpu(), None)];
            chip.note = Some(s::status_not_simulated());
            chip.speed = speed;
            chip.spoken = s::mcu_not_simulated_cpu();
        } else if self.motor {
            let verdict = self
                .gap
                .filter(|_| self.running)
                .map(|(_, lagging)| lagging);
            // A firmware library is both processors in one, with nothing to compare.
            if let Some(lagging) = verdict {
                let mark = if lagging { Mark::Lagging } else { Mark::InStep };
                chip.marks = [s::term_mcu(), s::term_linux_cpu()]
                    .map(|name| (name, Some(mark)))
                    .into();
            }
            // A paused run has no speed, so none is missing.
            if self.running {
                chip.speed = speed.or_else(|| (!self.paused).then(s::sensor_value_no_signal));
                chip.offset = self.gap.map(|(ms, _)| format!("Δ {ms:.3} ms"));
            }
            let state = match verdict {
                _ if !self.running => Some(s::status_sync_not_running()),
                None => (!self.paused).then(s::sensor_value_no_signal),
                Some(false) => Some(s::status_sync_in_sync()),
                Some(true) => Some(s::status_sync_out_of_sync()),
            };
            chip.spoken = state.map_or_else(String::new, |state| s::status_sync_summary(&state));
        } else {
            // One processor: there is nothing to be in step with.
            chip.speed = speed;
        }
        chip
    }
}

fn line(at: SyncState) -> String {
    let chip = at.chip();
    let lagging = chip.marks.iter().any(|m| m.1 == Some(Mark::Lagging));
    let mut parts: Vec<String> = chip
        .marks
        .into_iter()
        .map(|(name, mark)| {
            let mark = match mark {
                Some(Mark::InStep) => OK,
                Some(Mark::Lagging) => LAGGING,
                _ => NONE,
            };
            format!("{mark} {name}")
        })
        .collect();
    parts.extend(chip.note);
    parts.extend(chip.speed);
    parts.extend(chip.offset);
    if lagging {
        parts.push(s::status_sync_out_of_sync());
    }
    parts.join("   ")
}

/// What the drawings say beside a board's counters.
pub fn counted(core: &mut BTreeMap<String, String>, gap: Option<(f64, bool)>, led: Option<f64>) {
    if let Some((ms, lagging)) = gap {
        let state = if lagging {
            s::status_sync_out_of_sync()
        } else {
            s::status_sync_in_sync()
        };
        core.insert("clock_gap".into(), format!("{ms:.3} ms · {state}"));
    }
    if let Some(pct) = led {
        core.insert("led_pwm".into(), format!("{pct:.1} %"));
    }
}

impl Session {
    /// The sync indicator's text, empty where there is nothing to say.
    pub fn sync_line(&self) -> String {
        let flags = self.progress.flags;
        line(SyncState {
            bench: self.config.bench(),
            motor: self.parts.motor_controller,
            running: self.running(),
            paused: self.paused,
            reached: self
                .reached()
                .filter(|_| !self.paused)
                .map(|reached| speed::shown(self.speed, reached)),
            gap: (flags & PROGRESS_GAP != 0)
                .then_some((self.progress.gap_ms, flags & PROGRESS_LAGGING != 0)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn running() -> SyncState {
        SyncState {
            motor: true,
            running: true,
            reached: Some(1.),
            gap: Some((0.5, false)),
            ..SyncState::default()
        }
    }

    #[test]
    fn a_robot_run_marks_the_two_processors() {
        assert_eq!(line(running()), "✓ MCU   ✓ Linux CPU   1.00×   Δ 0.500 ms");
        let lagging = SyncState {
            gap: Some((12., true)),
            ..running()
        };
        assert_eq!(
            line(lagging),
            "⚠ MCU   ⚠ Linux CPU   1.00×   Δ 12.000 ms   out of sync"
        );
    }

    #[test]
    fn what_is_not_known_is_not_marked() {
        let starting = SyncState {
            reached: None,
            gap: None,
            ..running()
        };
        assert_eq!(line(starting), "no signal");
        let over = SyncState {
            running: false,
            ..running()
        };
        assert_eq!(line(over), "");
    }

    #[test]
    fn a_paused_run_has_no_speed_to_miss() {
        let paused = |gap| SyncState {
            paused: true,
            reached: None,
            gap,
            ..running()
        };
        assert_eq!(
            line(paused(Some((0.5, false)))),
            "✓ MCU   ✓ Linux CPU   Δ 0.500 ms"
        );
        // Firmware libraries: nothing to compare, and nothing is missing.
        assert_eq!(line(paused(None)), "");
        assert_eq!(paused(None).chip().spoken, "");
    }

    #[test]
    fn a_bench_and_a_robot_of_one_processor_have_nothing_to_be_in_step_with() {
        let bench = SyncState {
            bench: true,
            gap: None,
            ..running()
        };
        assert_eq!(line(bench), "✓ MCU   – Linux CPU   Not simulated   1.00×");
        let one = SyncState {
            motor: false,
            ..running()
        };
        assert_eq!(line(one), "1.00×");
    }
}
