// SPDX-License-Identifier: Apache-2.0
//! The analyzer's channels and the physics history: what happened when.
use crate::strings as s;
use crate::{Session, HZ};
use sweepersim_engine::view::PhysicsV1;

pub const CHANNEL_COUNT: usize = 13;
/// The name of an analyzer channel; 0 is none.
pub fn channel_name(channel: usize) -> String {
    match channel {
        1 => "USART1 TX".into(),
        2 => "USART2 TX".into(),
        3 => "USART2 RX".into(),
        4 => "SPI2 MOSI / MISO".into(),
        5 => s::analyzer_channel_drdy(),
        6 => s::analyzer_channel_encoder_left(),
        7 => s::analyzer_channel_encoder_right(),
        8 => s::analyzer_channel_buttons(),
        9 => s::analyzer_channel_bumper(),
        10 => "UART0 TX".into(),
        11 => "UART0 RX".into(),
        12 => s::analyzer_channel_scanner(),
        _ => String::new(),
    }
}
/// How far before the analyzer window a silent channel is still looked up.
const LOOKBACK: usize = 200_000;
pub struct Lane {
    pub name: String,
    pub linux: bool,
    pub markers: Vec<(f64, u64)>,
    pub channel: usize,
    pub value: Option<u64>,
    /// Spans of the window, as fractions of it, that were not recorded.
    pub gaps: Vec<(f64, f64)>,
}

impl Session {
    pub fn byte_rows(&self, review: u64, mcu: bool, linux: bool) -> String {
        // Newest first. An unrecorded span is a line of its own between the
        // transfers on either side of it.
        let mut spans = self
            .transfers
            .gaps
            .iter()
            .rev()
            .filter(|g| g.0 <= review)
            .peekable();
        let ms = |tick: u64| tick as f64 / (HZ / 1000.);
        let words = |g: &(u64, Option<u64>)| match g.1 {
            Some(to) => {
                let (from, to) = (format!("{:.3}", ms(g.0)), format!("{:.3}", ms(to)));
                format!("--- {} ---", s::analyzer_not_recorded_range(&from, &to))
            }
            None => format!(
                "--- {} ---",
                s::analyzer_stopped_at(&format!("{:.3}", ms(g.0)))
            ),
        };
        let mut lines = Vec::new();
        for v in self
            .transfers
            .events
            .iter()
            .rev()
            .filter(|v| v.0 <= review && if v.1 >= 10 { linux } else { mcu })
            .take(200)
        {
            while let Some(gap) = spans.next_if(|g| g.0 >= v.0) {
                lines.push(words(gap));
            }
            lines.push(format!(
                "{:10.3} {:16} {:04X} {:04X}   {}",
                v.0 as f64 / (HZ / 1000.),
                channel_name(v.1),
                v.2,
                v.3,
                if matches!(v.1,1..=4|10..=12) && v.2 <= 255 && (v.2 as u8).is_ascii_graphic() {
                    (v.2 as u8) as char
                } else {
                    '.'
                }
            ));
        }
        if lines.is_empty() {
            lines.extend(spans.map(words));
        }
        lines.join("\n")
    }
    pub fn review_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let end = self
            .ticks()
            .max(self.transfers.events.back().map(|e| e.0).unwrap_or(0));
        let begin = self
            .transfers
            .events
            .front()
            .map(|e| e.0)
            .unwrap_or(0)
            .min(end);
        begin + ((end - begin) as f64 * position.max(0.)) as u64
    }
    pub fn lanes(&self, review: u64, span: f64, mcu: bool, linux: bool) -> Vec<Lane> {
        let end = review.min(
            self.ticks()
                .max(self.transfers.events.back().map(|e| e.0).unwrap_or(0)),
        );
        let range = ((span * HZ) as u64).max(1);
        let start = end.saturating_sub(range);
        // One pass from the newest row serves every lane: its markers inside
        // the window and its last value. A silent channel is looked up only a
        // bounded distance back, so a long history costs nothing per frame.
        let mut markers: [Vec<(f64, u64)>; CHANNEL_COUNT] = Default::default();
        let mut last: [Option<(u64, u64)>; CHANNEL_COUNT] = Default::default();
        let mut older = 0;
        for e in self.transfers.events.iter().rev() {
            if e.0 < start {
                older += 1;
                if older > LOOKBACK {
                    break;
                }
            }
            if e.0 > end || e.1 >= CHANNEL_COUNT {
                continue;
            }
            last[e.1].get_or_insert((e.0, e.2));
            if e.0 >= start {
                markers[e.1].push(((e.0 - start) as f64 / range as f64, e.2));
            }
        }
        let mut lanes = Vec::new();
        for i in 1..CHANNEL_COUNT {
            let name = channel_name(i);
            // The keys and bumpers, which firmware libraries tell too.
            let inputs = i == 8 || i == 9;
            let available = if i >= 10 {
                linux && self.config.board()
            } else {
                mcu && self.parts.motor_controller
                    && (self.config.board() || self.config.bench() || inputs)
            };
            if !available {
                continue;
            }
            lanes.push(Lane {
                channel: i,
                value: last[i]
                    // Not one from before an unrecorded span.
                    .filter(|&(tick, _)| {
                        !self
                            .transfers
                            .gaps
                            .iter()
                            .any(|g| g.0 < end && g.1.is_none_or(|to| to > tick))
                    })
                    .map(|(_, value)| value),
                name,
                linux: i >= 10,
                markers: std::mem::take(&mut markers[i]),
                gaps: self
                    .transfers
                    .gaps
                    .iter()
                    .filter(|g| g.0 < end && g.1.unwrap_or(end) > start)
                    .map(|g| {
                        let at = |tick: u64| (tick.clamp(start, end) - start) as f64 / range as f64;
                        (at(g.0), at(g.1.unwrap_or(end)))
                    })
                    .collect(),
            });
        }
        lanes
    }
}
impl Session {
    pub fn history_tick(&self, position: f64) -> u64 {
        if position >= 1. {
            return u64::MAX;
        }
        let t = self.motion.stats();
        t.first + (t.last.saturating_sub(t.first) as f64 * position.max(0.)) as u64
    }
    pub fn recent(&self, channel: usize) -> String {
        let mut lines = vec![channel_name(channel)];
        lines.extend(
            self.transfers
                .events
                .iter()
                .rev()
                .filter(|v| v.1 == channel)
                .take(7)
                .map(|v| {
                    format!(
                        "{:10.3} ms  {:04X} {:04X}",
                        v.0 as f64 / (HZ / 1000.),
                        v.2,
                        v.3
                    )
                }),
        );
        lines.join("\n")
    }
}
pub struct Plot {
    pub title: String,
    /// What the blue and the gold line are.
    pub keys: [String; 2],
    /// Each line's points: the time, 0 to 1 over the plot, and the value.
    pub lines: [Vec<[f64; 2]>; 2],
    /// The virtual time from the first sample to the last.
    pub seconds: f64,
    pub scale: f64,
}

const PLOTS: usize = 4;
/// What the plots show of a step, left and right.
fn plotted(p: &PhysicsV1) -> [[f64; 2]; PLOTS] {
    [
        p.speed,
        p.suspension.map(|m| m * 1e3),
        p.load,
        [p.roll.to_degrees(), p.pitch.to_degrees()],
    ]
}

/// A line of `samples`, times and values, with the lowest and the highest value
/// of every `column` ticks, in the order they came: a peak shorter than a pixel
/// stays. The columns are fixed in the run's time and not in the window, so a
/// peak keeps its height while the plot moves on.
fn envelope(samples: impl Iterator<Item = (u64, f64)>, column: u64) -> Vec<(u64, f64)> {
    let mut line = Vec::new();
    // The column, and its lowest and highest sample.
    let mut open: Option<(u64, [(u64, f64); 2])> = None;
    let mut close = |[low, high]: [(u64, f64); 2]| {
        line.push(if low.0 <= high.0 { low } else { high });
        if low.0 != high.0 {
            line.push(if low.0 <= high.0 { high } else { low });
        }
    };
    for sample in samples {
        let at = sample.0 / column.max(1);
        match &mut open {
            Some((column, [low, high])) if *column == at => {
                if sample.1 < low.1 {
                    *low = sample;
                }
                if sample.1 > high.1 {
                    *high = sample;
                }
            }
            _ => {
                if let Some((_, extremes)) = open.replace((at, [sample; 2])) {
                    close(extremes);
                }
            }
        }
    }
    if let Some((_, extremes)) = open {
        close(extremes);
    }
    line
}

/// The next round number, so that a plot does not change its scale with every
/// peak that comes or goes.
fn round_scale(peak: f64) -> f64 {
    let peak = peak.max(0.01);
    let decade = 10_f64.powf(peak.log10().floor());
    let steps = [1., 1.5, 2., 3., 4., 5., 6., 8., 10.];
    let step = steps.into_iter().find(|s| s * decade >= peak * (1. - 1e-9));
    step.unwrap_or(10.) * decade
}

impl Session {
    /// The physics history up to `tick`, for a plot of `columns` pixels.
    pub fn plots(&self, tick: u64, span: u64, columns: usize) -> Vec<Plot> {
        let end = tick.min(self.motion.stats().last);
        let steps: Vec<_> = self
            .motion
            .steps(end.saturating_sub(span), end)
            .map(|p| (p.ticks, plotted(p)))
            .collect();
        let (Some(first), Some(last)) = (steps.first(), steps.last()) else {
            return Vec::new();
        };
        if first.0 == last.0 {
            return Vec::new();
        }
        let (from, length) = (first.0, (last.0 - first.0) as f64);
        let column = span / columns.max(1) as u64;
        let titles = [
            s::physics_lane_wheel_speed(),
            s::physics_lane_suspension(),
            s::physics_lane_wheel_load(),
            s::physics_lane_attitude(),
        ];
        titles
            .into_iter()
            .enumerate()
            .map(|(i, title)| {
                let lines = [0, 1].map(|side| {
                    envelope(steps.iter().map(|(t, v)| (*t, v[i][side])), column)
                        .into_iter()
                        .map(|(t, v)| [(t - from) as f64 / length, v])
                        .collect::<Vec<_>>()
                });
                let peak = lines.iter().flatten().map(|v| v[1].abs());
                Plot {
                    title,
                    keys: if i == 3 {
                        [s::physics_lane_roll(), s::physics_lane_pitch()]
                    } else {
                        ["L".into(), "R".into()]
                    },
                    scale: round_scale(peak.fold(0., f64::max)),
                    lines,
                    seconds: length / HZ,
                }
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_short_peak_stays_while_the_plot_moves_on() {
        // 120 s of steps at 400 Hz with one step out of the line, on 900 pixels.
        let step = HZ as u64 / 400;
        let (span, peak) = (120 * HZ as u64, 30_001 * step);
        let value = |t: u64| if t == peak { 2.9 } else { 0.1 };
        for end in 48_000..48_200_u64 {
            let samples = (end - 47_999..=end).map(|i| (i * step, value(i * step)));
            let line = envelope(samples, span / 900);
            assert!(
                line.contains(&(peak, 2.9)),
                "gone with the plot at step {end}"
            );
            assert!(line.len() <= 2 * 902, "{} points", line.len());
            assert!(line.windows(2).all(|p| p[0].0 < p[1].0), "out of order");
        }
    }

    #[test]
    fn few_samples_are_drawn_as_they_are() {
        let samples = [(10, 1.), (20, -1.), (30, 0.5)];
        assert_eq!(envelope(samples.into_iter(), 5), samples);
    }

    #[test]
    fn the_scale_is_round_and_calm() {
        for (peak, scale) in [
            (0., 0.01),
            (2.36, 3.),
            (2.89, 3.),
            (3., 3.),
            (17.4, 20.),
            (9.02, 10.),
        ] {
            assert!(
                (round_scale(peak) - scale).abs() < 1e-9,
                "{peak}: {}",
                round_scale(peak)
            );
        }
    }
}
