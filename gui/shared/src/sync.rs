// SPDX-License-Identifier: Apache-2.0
//! The sync indicator, as the Mac's chip says it: what is in step with what,
//! how fast the run goes and by how much the two processors are apart.
use crate::{session::Session, speed, strings as s};
use sweepersim_engine::host::{PROGRESS_GAP, PROGRESS_LAGGING};

/// What the indicator is made from.
#[derive(Clone, Copy, Default)]
struct Standing {
    bench: bool,
    motor: bool,
    running: bool,
    /// The speed reached, known only while the run moves.
    reached: Option<f64>,
    /// The offset of the two processors in ms, and whether it is too large.
    gap: Option<(f64, bool)>,
}

const OK: &str = "✓";
const LAGGING: &str = "⚠";
const NONE: &str = "–";

fn line(at: Standing) -> String {
    let speed = at.reached.map(|speed| format!("{speed:.2}×"));
    let mut parts = Vec::new();
    if at.bench {
        let mcu = if at.running { OK } else { NONE };
        parts.push(format!("{mcu} {}", s::term_mcu()));
        parts.push(format!("{NONE} {}", s::term_linux_cpu()));
        parts.push(s::status_not_simulated());
        parts.extend(speed.filter(|_| at.running));
    } else if at.motor {
        // Only the two processors have a gap, so Rapier has no verdict.
        let mark = match at.gap {
            Some((_, lagging)) if at.running => {
                if lagging {
                    LAGGING
                } else {
                    OK
                }
            }
            _ => NONE,
        };
        parts.push(format!("{NONE} {}", s::status_sync_rapier()));
        parts.push(format!("{mark} {}", s::term_mcu()));
        parts.push(format!("{mark} {}", s::term_linux_cpu()));
        if at.running {
            parts.push(speed.unwrap_or_else(s::sensor_value_no_signal));
            if let Some((ms, lagging)) = at.gap {
                parts.push(format!("Δ {ms:.3} ms"));
                if lagging {
                    parts.push(s::status_sync_out_of_sync());
                }
            }
        }
    } else {
        // One processor: there is nothing to be in step with.
        parts.extend(speed.filter(|_| at.running));
    }
    parts.join("   ")
}

impl Session {
    /// The sync indicator's text, empty where there is nothing to say.
    pub fn sync_line(&self) -> String {
        let flags = self.progress.flags;
        line(Standing {
            bench: self.config.bench(),
            motor: self.parts.motor_controller,
            running: self.running(),
            reached: self
                .reached()
                .filter(|_| !self.paused)
                .map(|reached| speed::shown(self.speed, Some(reached))),
            gap: (flags & PROGRESS_GAP != 0)
                .then_some((self.progress.gap_ms, flags & PROGRESS_LAGGING != 0)),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn running() -> Standing {
        Standing {
            motor: true,
            running: true,
            reached: Some(1.),
            gap: Some((0.5, false)),
            ..Standing::default()
        }
    }

    #[test]
    fn a_robot_run_marks_the_two_processors_and_leaves_rapier_without_a_verdict() {
        assert_eq!(
            line(running()),
            "– Rapier   ✓ MCU   ✓ Linux CPU   1.00×   Δ 0.500 ms"
        );
        let lagging = Standing {
            gap: Some((12., true)),
            ..running()
        };
        assert_eq!(
            line(lagging),
            "– Rapier   ⚠ MCU   ⚠ Linux CPU   1.00×   Δ 12.000 ms   out of sync"
        );
    }

    #[test]
    fn what_is_not_known_is_not_marked() {
        let starting = Standing {
            reached: None,
            gap: None,
            ..running()
        };
        assert_eq!(
            line(starting),
            "– Rapier   – MCU   – Linux CPU   no signal"
        );
        let over = Standing {
            running: false,
            ..running()
        };
        assert_eq!(line(over), "– Rapier   – MCU   – Linux CPU");
    }

    #[test]
    fn a_bench_and_a_robot_of_one_processor_have_nothing_to_be_in_step_with() {
        let bench = Standing {
            bench: true,
            gap: None,
            ..running()
        };
        assert_eq!(
            line(bench),
            "✓ MCU   – Linux CPU   Not simulated   1.00×"
        );
        let one = Standing {
            motor: false,
            ..running()
        };
        assert_eq!(line(one), "1.00×");
    }
}
