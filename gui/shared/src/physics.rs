// SPDX-License-Identifier: Apache-2.0
//! What the Physics screen plots. The lanes, their order, units, factors and
//! time spans are data/physics.json, which the macOS app reads too.
use crate::{strings as s, Session, HZ};
use serde::Deserialize;
use std::sync::OnceLock;
use sweepersim_engine::view::PhysicsV1;

/// The time from one physics step to the next, in MCU ticks.
const STEP: u64 = HZ as u64 / 400;

#[derive(Deserialize)]
struct Layout {
    spans_ms: Vec<u64>,
    default_span_ms: u64,
    lanes: Vec<LaneSpec>,
}

#[derive(Deserialize)]
struct LaneSpec {
    title: Option<String>,
    unit: String,
    #[serde(default)]
    digital: bool,
    lines: Vec<LineSpec>,
}

#[derive(Deserialize)]
struct LineSpec {
    value: Value,
    name: Option<String>,
    #[serde(default = "one")]
    scale: f64,
    /// A direction: the value is the angle within half a turn either way,
    /// in degrees, and no line joins it across the back.
    #[serde(default)]
    direction: bool,
    /// The flag of a part without which there is nothing to read.
    requires: Option<u32>,
}

fn one() -> f64 {
    1.
}

#[derive(Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum Value {
    Roll,
    Pitch,
    AccelX,
    AccelY,
    AccelZ,
    YawRate,
    SuspensionL,
    SuspensionR,
    SpeedL,
    SpeedR,
    RimL,
    RimR,
    LoadL,
    LoadR,
    SlipL,
    SlipR,
    Swivel,
    Bumper,
}

impl LineSpec {
    fn read(&self, p: &PhysicsV1) -> Option<f64> {
        if self.requires.is_some_and(|flag| p.flags & flag == 0) {
            return None;
        }
        let slip = |bit| f64::from(u8::from(p.flags & bit != 0));
        let raw = match self.value {
            Value::Roll => p.roll,
            Value::Pitch => p.pitch,
            Value::AccelX => p.accel[0],
            Value::AccelY => p.accel[1],
            Value::AccelZ => p.accel[2],
            Value::YawRate => p.yaw_rate,
            Value::SuspensionL => p.suspension[0],
            Value::SuspensionR => p.suspension[1],
            Value::SpeedL => p.speed[0],
            Value::SpeedR => p.speed[1],
            Value::RimL => p.rim[0],
            Value::RimR => p.rim[1],
            Value::LoadL => p.load[0],
            Value::LoadR => p.load[1],
            Value::SlipL => slip(4),
            Value::SlipR => slip(8),
            Value::Swivel => p.swivel,
            Value::Bumper => p.bumper,
        };
        let value = raw * self.scale;
        Some(if self.direction {
            crate::units::half_turn(value)
        } else {
            value
        })
    }

    /// Whether a line goes from `a` to `b`, the values of two steps in turn.
    fn joins(&self, a: f64, b: f64) -> bool {
        !self.direction || (b - a).abs() <= 180.
    }
}

fn layout() -> &'static Layout {
    static LAYOUT: OnceLock<Layout> = OnceLock::new();
    LAYOUT.get_or_init(|| {
        serde_json::from_str(include_str!("../data/physics.json")).expect("data/physics.json")
    })
}

/// A lane's title or a line's name, from the string table.
fn word(key: &str) -> String {
    match key {
        "accel" => s::physics_quantity_accel(),
        "yaw_rate" => s::physics_quantity_yaw_rate(),
        "suspension" => s::physics_quantity_suspension(),
        "wheel" => s::physics_quantity_wheel(),
        "rim" => s::physics_quantity_rim(),
        "load" => s::physics_quantity_load(),
        "slip" => s::physics_quantity_slip(),
        "castor" => s::physics_quantity_castor(),
        "bumper" => s::physics_quantity_bumper(),
        "roll" => s::physics_line_roll(),
        "pitch" => s::physics_line_pitch(),
        "x" => s::physics_line_x(),
        "y" => s::physics_line_y(),
        "z" => s::physics_line_z(),
        "left" => s::physics_line_left(),
        "right" => s::physics_line_right(),
        _ => panic!("data/physics.json names no string: {key}"),
    }
}

/// The time spans the screen offers, in MCU ticks, their names, and the one it
/// starts with.
pub fn span_ticks(index: usize) -> u64 {
    let spans = &layout().spans_ms;
    spans[index.min(spans.len() - 1)] * (HZ as u64 / 1000)
}
pub fn span_labels() -> Vec<String> {
    let label = |&ms: &u64| match ms {
        1000.. => format!("{} s", ms / 1000),
        _ => format!("{ms} ms"),
    };
    layout().spans_ms.iter().map(label).collect()
}
pub fn default_span() -> usize {
    let layout = layout();
    let found = layout
        .spans_ms
        .iter()
        .position(|&ms| ms == layout.default_span_ms);
    found.expect("the default span is one of the spans")
}
pub fn lane_count() -> usize {
    layout().lanes.len()
}

/// One line of a lane.
pub struct Trace {
    /// Runs of points, the time from 0 to 1 over the span. Nothing joins two
    /// runs: between them samples were lost, or the world began anew.
    pub segments: Vec<Vec<[f64; 2]>>,
    /// The value at the cursor.
    pub reading: Option<f64>,
}

pub struct Lane {
    pub title: Option<String>,
    /// What each line is, where the title does not say it.
    pub names: Vec<Option<String>>,
    pub unit: &'static str,
    pub digital: bool,
    /// The lines share it, from minus to plus.
    pub scale: f64,
    pub traces: Vec<Trace>,
}

pub struct Physics {
    pub lanes: Vec<Lane>,
    /// The width of the window in ticks.
    pub span: u64,
    /// Why there is nothing to plot.
    pub message: Option<String>,
    /// Samples and other rows that were lost, in words.
    pub losses: Vec<String>,
}

/// The lowest and the highest value of every `column` ticks, in the order they
/// came: a peak shorter than a pixel stays. The columns are fixed in the run's
/// time and not in the window, so a peak keeps its height while the plot moves.
fn envelope(samples: &[(u64, f64)], column: u64) -> Vec<(u64, f64)> {
    let mut line = Vec::new();
    for same in samples.chunk_by(|a, b| a.0 / column.max(1) == b.0 / column.max(1)) {
        let mut low = same[0];
        let mut high = same[0];
        for &sample in &same[1..] {
            if sample.1 < low.1 {
                low = sample;
            }
            if sample.1 > high.1 {
                high = sample;
            }
        }
        line.push(if low.0 <= high.0 { low } else { high });
        if low.0 != high.0 {
            line.push(if low.0 <= high.0 { high } else { low });
        }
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

/// Whether `b` is the step right after `a` in the same world.
fn adjacent(a: &PhysicsV1, b: &PhysicsV1) -> bool {
    (a.run, a.epoch) == (b.run, b.epoch)
        && b.sequence == a.sequence + 1
        && b.ticks == a.ticks + STEP
}

/// The lanes of the window of `span` ticks that ends at `end`, for a plot of
/// `columns` pixels. `steps` are those that reach into the window, in order.
fn lanes(steps: &[&PhysicsV1], end: u64, span: u64, columns: usize) -> Vec<Lane> {
    let start = end.saturating_sub(span);
    let column = span / columns.max(1) as u64;
    // Fewer than one step in a pixel: each holds until the next is due.
    let hold = column <= STEP;
    let current = steps
        .last()
        .filter(|p| p.ticks <= end && end - p.ticks < STEP);
    let at = |t: u64| t.saturating_sub(start) as f64 / span.max(1) as f64;
    let trace = |line: &LineSpec| {
        let mut runs: Vec<Vec<(u64, f64)>> = Vec::new();
        let mut last: Option<&PhysicsV1> = None;
        for &step in steps {
            let Some(value) = line.read(step) else {
                last = None;
                continue;
            };
            match runs.last_mut() {
                Some(run)
                    if last.is_some_and(|last| adjacent(last, step))
                        && run.last().is_some_and(|held| line.joins(held.1, value)) =>
                {
                    run.push((step.ticks, value))
                }
                _ => runs.push(vec![(step.ticks, value)]),
            }
            last = Some(step);
        }
        let held = |&(t, v): &(u64, f64)| [[at(t), v], [at(end.min(t + STEP)), v]];
        let segments = runs
            .iter()
            .map(|run| {
                if hold {
                    return run.iter().flat_map(held).collect();
                }
                let kept = envelope(run, column);
                match kept[..] {
                    [one] => held(&one).to_vec(),
                    _ => kept.iter().map(|&(t, v)| [at(t), v]).collect(),
                }
            })
            .collect();
        Trace {
            segments,
            reading: current.and_then(|p| line.read(p)),
        }
    };
    layout()
        .lanes
        .iter()
        .map(|spec| {
            let traces: Vec<_> = spec.lines.iter().map(trace).collect();
            let points = traces.iter().flat_map(|t| t.segments.iter().flatten());
            let peak = points.map(|p| p[1].abs()).fold(0., f64::max);
            Lane {
                title: spec.title.as_deref().map(word),
                names: spec
                    .lines
                    .iter()
                    .map(|l| l.name.as_deref().map(word))
                    .collect(),
                unit: &spec.unit,
                digital: spec.digital,
                scale: if spec.digital { 1. } else { round_scale(peak) },
                traces,
            }
        })
        .collect()
}

impl Session {
    /// The physics history up to `tick`, for a plot of `columns` pixels.
    pub fn physics(&self, tick: u64, span: u64, columns: usize) -> Physics {
        let stats = self.motion.stats();
        let end = tick.min(stats.last);
        let first = end.saturating_sub(span).saturating_sub(STEP - 1);
        let steps: Vec<_> = self.motion.steps(first, end).collect();
        let message = if stats.count == 0 {
            Some(s::physics_empty())
        } else if steps.is_empty() {
            Some(s::physics_empty_window())
        } else {
            None
        };
        let mut losses = Vec::new();
        let lost = self.samples_lost.saturating_add(stats.dropped);
        if lost > 0 {
            losses.push(s::physics_samples_lost(lost));
        }
        if self.events_lost > 0 {
            losses.push(s::inspector_events_lost(self.events_lost));
        }
        Physics {
            lanes: lanes(&steps, end, span, columns),
            span,
            message,
            losses,
        }
    }
}

#[cfg(test)]
mod tests;
