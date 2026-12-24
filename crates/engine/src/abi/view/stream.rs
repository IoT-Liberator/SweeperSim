// SPDX-License-Identifier: Apache-2.0
//! Live presentation decoder for the independent MCU and AP producers.
//! Each handle owns its line storage, gauges, trail and current LiDAR turn.
//! It has no reference to a view, recorder or engine. Forward an explicitly
//! flagged clock, map or trace event once, in source order. See view-stream.h.
mod trail;

use crate::robot_classes::roborock_s50::linux::event_rows;
use std::{mem, ptr, slice, str};
use trail::{Point, Trail};

const DISPLAY: u32 = 1;
const CLOCK: u32 = 2;
const MAP: u32 = 4;
const SWEEP: u32 = 8;
const TRAIL: u32 = 16;
const TURNING: u32 = 32;
const STOPPED: u32 = 64;
const LED: u32 = 128;
const SPEED: u32 = 256;
const SYNC: u32 = 512;
const LAGGING: u32 = 1024;
const GRID: u32 = 2048;
const MAP_POSE: u32 = 4096;
const STATUS: u32 = 8192;
const HAS_PATH_COUNT: u32 = 16384;

#[derive(Clone, Copy, Default)]
#[repr(C)]
struct Text {
    ptr: *const u8,
    len: u32,
    reserved: u32,
}
impl Text {
    fn new(s: &str) -> Self {
        Self {
            ptr: s.as_ptr(),
            len: s.len() as u32,
            reserved: 0,
        }
    }
}
#[repr(C)]
struct Field {
    key: Text,
    value: Text,
}
#[derive(Clone, Copy)]
#[repr(C)]
pub(super) struct Ray {
    pub(super) tick: u64,
    pub(super) bin: u32,
    pub(super) reserved: u32,
    pub(super) points: [f64; 5],
}
impl Ray {
    /// One authoritative sample at each bearing for every presentation.
    pub(super) fn merge(self, beams: &mut Vec<Ray>) -> bool {
        match beams.binary_search_by_key(&self.bin, |v| v.bin) {
            Ok(i) if beams[i].tick >= self.tick => return false,
            Ok(i) => beams[i] = self,
            Err(i) => beams.insert(i, self),
        }
        true
    }
}
#[repr(C)]
#[derive(Default)]
pub struct Line {
    abi: u32,
    size: u32,
    kind: u32,
    flags: u32,
    field_count: u32,
    event_count: u32,
    beam_count: u32,
    point_count: u32,
    brush: u32,
    paused: u32,
    rays: u64,
    step: u64,
    x: f64,
    y: f64,
    yaw: f64,
    seconds: f64,
    rpm: f64,
    led_pct: f64,
    speed: f64,
    sync_gap_ms: f64,
    text: Text,
    fields: *const Field,
    events: *const [u64; 4],
    beams: *const Ray,
    points: *const Point,
}

#[derive(Default)]
struct Gauges {
    paused: bool,
    anchor: Option<(f64, f64)>,
    speed: Option<f64>,
    lagging: bool,
    streak: u32,
}
impl Gauges {
    fn observe(&mut self, body: &str, out: &mut Line) {
        if let Some(gap) = number(body, "sync_gap_us") {
            out.flags |= SYNC;
            out.sync_gap_ms = gap / 1000.;
            // 3 ms is six 0.5 ms coupling quanta. Require three consecutive
            // reports on the opposite side to enter or leave the warning.
            let above = out.sync_gap_ms.abs() > 3.;
            if above == self.lagging {
                self.streak = 0
            } else {
                self.streak += 1;
                if self.streak == 3 {
                    self.lagging = above;
                    self.streak = 0;
                }
            }
            if self.lagging {
                out.flags |= LAGGING;
            }
        } else {
            self.lagging = false;
            self.streak = 0;
        }
        if !self.paused {
            if let (Some(t), Some(w)) = (number(body, "virtual"), number(body, "wall")) {
                match self.anchor {
                    Some((before, wall)) if w >= wall && t >= before => {
                        if w - wall >= 1. {
                            self.speed = Some((t - before) / (w - wall));
                            self.anchor = Some((t, w));
                        }
                    }
                    _ => {
                        self.anchor = Some((t, w));
                        self.speed = None;
                    }
                }
            }
        }
        if let Some(v) = self.speed {
            out.flags |= SPEED;
            out.speed = v;
        }
    }
}

fn pairs(body: &str) -> impl DoubleEndedIterator<Item = (&str, &str)> {
    body.split_ascii_whitespace()
        .filter_map(|s| s.split_once('='))
}
fn value<'a>(body: &'a str, key: &str) -> Option<&'a str> {
    pairs(body).rfind(|(k, _)| *k == key).map(|(_, v)| v)
}
fn number(body: &str, key: &str) -> Option<f64> {
    value(body, key)?
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
}

#[derive(Default)]
pub struct Stream {
    bins: u32,
    line: String,
    gauges: Gauges,
    fields: Vec<Field>,
    events: Vec<[u64; 4]>,
    beams: Vec<Ray>,
    recent: Vec<Ray>,
    trail: Trail,
}

// The observer writes [tick, bin, ox, oy, x, y, distance]. Parse a complete
// sweep before mutating the displayed one, preserving exact 64-bit ticks.
fn parse_scan(input: &str, rows: &mut Vec<Ray>) -> Option<()> {
    let mut list = input.trim().strip_prefix('[')?.strip_suffix(']')?.trim();
    rows.clear();
    if list.is_empty() {
        return Some(());
    }
    loop {
        let (item, tail) = list.strip_prefix('[')?.split_once(']')?;
        let mut f = item.split(',').map(str::trim);
        let tick = f.next()?.parse().ok()?;
        let bin = f.next()?.parse().ok()?;
        let mut points = [0.0; 5];
        for v in &mut points {
            *v = f.next()?.parse::<f64>().ok().filter(|v| v.is_finite())?;
        }
        if f.next().is_some() {
            return None;
        }
        rows.push(Ray {
            tick,
            bin,
            reserved: 0,
            points,
        });
        if tail.trim().is_empty() {
            return Some(());
        }
        list = tail.trim_start().strip_prefix(',')?.trim_start();
    }
}

impl Stream {
    fn scan(&mut self, body: &str, out: &mut Line) {
        if parse_scan(body, &mut self.recent).is_none() {
            return;
        }
        for r in self.recent.drain(..) {
            if self.bins != 0 && r.bin >= self.bins {
                continue;
            }
            if r.merge(&mut self.beams) {
                out.flags |= SWEEP;
            }
        }
    }

    fn decode(&mut self, line: &str) -> Line {
        let (kind, body) = line.split_once(' ').unwrap_or((line, ""));
        self.fields.clear();
        self.events.clear();
        let mut out = Line {
            abi: 1,
            size: mem::size_of::<Line>() as u32,
            text: Text::new(body),
            ..Line::default()
        };
        match kind {
            "UART0" => {
                out.kind = 1;
                out.flags = DISPLAY;
            }
            "STM32" => out.kind = 2,
            "CORE" => {
                out.kind = 3;
                out.flags = CLOCK;
                self.fields.extend(pairs(body).map(|(key, value)| Field {
                    key: Text::new(key),
                    value: Text::new(value),
                }));
                self.gauges.observe(body, &mut out);
            }
            "POSE" => {
                out.flags = CLOCK;
                let (pose, rays) = body
                    .split_once(" SCAN_RAYS ")
                    .map_or((body, None), |(p, b)| (p, Some(b)));
                if let (Some(x), Some(y), Some(yaw), Some(total)) = (
                    number(pose, "x"),
                    number(pose, "y"),
                    number(pose, "yaw"),
                    value(pose, "rays").and_then(|v| v.parse().ok()),
                ) {
                    out.kind = 4;
                    out.x = x;
                    out.y = y;
                    out.yaw = yaw;
                    out.rays = total;
                    if self.trail.push([x, y]) {
                        out.flags |= TRAIL;
                    }
                    if let Some(scan) = rays {
                        self.scan(scan, &mut out);
                    }
                } else {
                    out.flags |= DISPLAY;
                }
            }
            "MAP" => {
                out.kind = 5;
                out.flags = CLOCK | DISPLAY;
            }
            k if k.starts_with("ROBOT_MAP_") => {
                out.kind = 6;
                if let Some(t) = number(body, "t") {
                    out.flags = MAP | CLOCK;
                    out.seconds = t;
                    match k {
                        "ROBOT_MAP_GRID" => out.flags |= GRID,
                        "ROBOT_MAP_POSE" => {
                            out.flags |= MAP_POSE;
                            if let Some(n) = value(body, "path").and_then(|v| v.parse().ok()) {
                                out.flags |= HAS_PATH_COUNT;
                                out.step = n;
                            }
                        }
                        "ROBOT_MAP_STATUS" => {
                            out.flags |= STATUS;
                            if let Some(v) = value(body, "reason") {
                                self.fields.push(Field {
                                    key: Text::new("reason"),
                                    value: Text::new(v),
                                });
                            }
                        }
                        _ => (),
                    }
                }
            }
            "MCU_EVENTS" | "LINUX_EVENTS" => {
                out.kind = if kind == "MCU_EVENTS" { 7 } else { 8 };
                if let Some(events) = event_rows(body) {
                    self.events = events;
                }
            }
            "SCAN_RAYS" => {
                out.kind = 9;
                self.scan(body, &mut out);
            }
            "LDS_DATA" | "LDS_SPEED" => {
                let change = kind == "LDS_DATA";
                out.kind = if change { 10 } else { 11 };
                if change {
                    out.flags = DISPLAY;
                }
                if change && body.split_ascii_whitespace().next() == Some("off") {
                    out.flags |= STOPPED | SWEEP;
                    self.beams.clear();
                } else if let Some(rpm) = number(body, "rpm") {
                    out.flags |= TURNING;
                    out.rpm = rpm;
                } else {
                    out.flags |= DISPLAY;
                }
            }
            "LED_PWM" => {
                out.kind = 12;
                if let Some(pct) = number(body, "tim2_ch3_pct") {
                    out.flags = LED;
                    out.led_pct = pct;
                }
            }
            "CONTROL_KEY" | "EXPLORE_BUTTON" => {
                out.kind = 13;
                out.flags = DISPLAY;
                out.brush = match kind {
                    "CONTROL_KEY" if value(body, "ack") == Some("true") => match value(body, "key")
                    {
                        Some("A") => 1,
                        Some("B") => 2,
                        Some("C") => 3,
                        _ => 0,
                    },
                    "EXPLORE_BUTTON" if value(body, "acked") == Some("True") => 4,
                    _ => 0,
                };
            }
            "CONTROL_PAUSE" => {
                out.kind = 14;
                out.flags = DISPLAY;
                let paused = body == "on";
                if self.gauges.paused != paused {
                    self.gauges.paused = paused;
                    self.gauges.anchor = None;
                    self.gauges.speed = None;
                }
            }
            "CONTROL_STEP" => {
                out.kind = 15;
                out.flags = DISPLAY;
                out.step = body
                    .rsplit('=')
                    .next()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or_default();
            }
            k if k == "ERROR" || k.ends_with("_ERROR") => {
                out.kind = 16;
                out.flags = DISPLAY;
            }
            _ => out.flags = DISPLAY,
        }
        out.paused = self.gauges.paused as u32;
        out.field_count = self.fields.len() as u32;
        out.event_count = self.events.len() as u32;
        out.beam_count = self.beams.len() as u32;
        out.point_count = self.trail.points.len() as u32;
        out.fields = self.fields.as_ptr();
        out.events = self.events.as_ptr();
        out.beams = self.beams.as_ptr();
        out.points = self.trail.points.as_ptr();
        out
    }
}

#[no_mangle]
pub extern "C" fn sweepersim_native_view_stream_create_v1(bins: u32) -> *mut Stream {
    Box::into_raw(Box::new(Stream {
        bins,
        ..Stream::default()
    }))
}
#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_stream_free_v1(stream: *mut Stream) {
    if !stream.is_null() {
        drop(Box::from_raw(stream));
    }
}

#[no_mangle]
pub unsafe extern "C" fn sweepersim_native_view_stream_line_v1(
    stream: *mut Stream,
    line: *const u8,
    bytes: u32,
    out: *mut Line,
) -> i32 {
    let Some(s) = stream.as_mut() else {
        return -1;
    };
    if out.is_null()
        || (*out).size < mem::size_of::<Line>() as u32
        || (bytes != 0 && line.is_null())
    {
        return -1;
    }
    let input = if bytes == 0 {
        ""
    } else {
        let Ok(line) = str::from_utf8(slice::from_raw_parts(line, bytes as usize)) else {
            return -1;
        };
        line
    };
    // Reuse a single allocation. Moving String leaves its bytes in place,
    // keeping text and key/value slices independent of the caller's memory.
    let mut owned = mem::take(&mut s.line);
    owned.clear();
    owned.push_str(input);
    let result = s.decode(&owned);
    s.line = owned;
    ptr::write(out, result);
    0
}
