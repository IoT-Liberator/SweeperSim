// SPDX-License-Identifier: Apache-2.0
//! JSON rendering of the typed contract values, for newline-delimited
//! outputs of the headless runner. Hand-written,
//! like the rest of the engine's JSON; numbers that JSON cannot carry
//! (NaN, infinities) become `null`.

use crate::session::*;
use std::fmt::Write as _;

/// A JSON object under construction. Keys keep insertion order.
pub struct Object {
    out: String,
    first: bool,
}

impl Default for Object {
    fn default() -> Self {
        Self::new()
    }
}

pub fn string(out: &mut String, text: &str) {
    out.push('"');
    for c in text.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

pub fn quoted(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + 2);
    string(&mut out, text);
    out
}

pub fn number(value: f64) -> String {
    if value.is_finite() {
        // Shortest text that reads back as the same double.
        format!("{value}")
    } else {
        "null".into()
    }
}

pub fn array(items: impl IntoIterator<Item = String>) -> String {
    let mut out = String::from("[");
    for (i, item) in items.into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&item);
    }
    out.push(']');
    out
}

impl Object {
    pub fn new() -> Self {
        Self {
            out: String::from("{"),
            first: true,
        }
    }

    fn key(&mut self, key: &str) {
        if !self.first {
            self.out.push(',');
        }
        self.first = false;
        string(&mut self.out, key);
        self.out.push(':');
    }

    pub fn str(mut self, key: &str, value: &str) -> Self {
        self.key(key);
        string(&mut self.out, value);
        self
    }

    pub fn num(mut self, key: &str, value: f64) -> Self {
        self.key(key);
        self.out.push_str(&number(value));
        self
    }

    pub fn int(mut self, key: &str, value: impl Into<i128>) -> Self {
        self.key(key);
        let _ = write!(self.out, "{}", value.into());
        self
    }

    pub fn bool(mut self, key: &str, value: bool) -> Self {
        self.key(key);
        self.out.push_str(if value { "true" } else { "false" });
        self
    }

    /// Insert already rendered JSON.
    pub fn raw(mut self, key: &str, json: &str) -> Self {
        self.key(key);
        self.out.push_str(json);
        self
    }

    pub fn opt(self, key: &str, json: Option<String>) -> Self {
        let value = json.unwrap_or_else(|| "null".into());
        self.raw(key, &value)
    }

    pub fn finish(mut self) -> String {
        self.out.push('}');
        self.out
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

pub fn domain(domain: &Domain) -> String {
    match domain {
        Domain::Slot(slot) => slot.0.clone(),
        Domain::World => "world".into(),
        Domain::Engine => "engine".into(),
    }
}

pub fn state(state: SessionState) -> &'static str {
    match state {
        SessionState::Created => "created",
        SessionState::Running => "running",
        SessionState::Paused => "paused",
        SessionState::Stopped => "stopped",
        SessionState::Failed => "failed",
    }
}

pub fn mode(mode: RunMode) -> &'static str {
    match mode {
        RunMode::VendorImages => "vendor-emulated",
        RunMode::OwnImages => "custom-emulated",
        RunMode::FirmwareLibraries => "native",
        RunMode::RegisterLibraries => "processor-set",
    }
}

pub fn pace(pace: Pace) -> String {
    match pace {
        Pace::RealTime => quoted("realtime"),
        Pace::Maximum => quoted("max"),
        Pace::Factor(thousandths) => number(thousandths.get() as f64 / 1000.0),
    }
}

fn timing(timing: StampTiming) -> &'static str {
    match timing {
        StampTiming::Exact => "exact",
        StampTiming::NotBefore => "not_before",
    }
}

pub fn pose(pose: &Pose) -> String {
    let [x, y, z] = pose.position_m;
    let [roll, pitch, yaw] = pose.rpy_rad;
    Object::new()
        .num("x", x)
        .num("y", y)
        .num("z", z)
        .num("roll", roll)
        .num("pitch", pitch)
        .num("yaw", yaw)
        .finish()
}

fn vector(v: Option<[f64; 3]>) -> Option<String> {
    v.map(|v| array(v.map(number)))
}

fn fault_kind(kind: FaultKind) -> &'static str {
    match kind {
        FaultKind::Cpu => "cpu_fault",
        FaultKind::KernelPanic => "kernel_panic",
        FaultKind::WatchdogReset => "watchdog_reset",
        FaultKind::ProcessorReset => "processor_reset",
    }
}

fn sensor_value(value: &SensorValue) -> String {
    match value {
        SensorValue::LidarFrame { frame, rays } => Object::new()
            .str("kind", "lidar")
            .str("frame", frame)
            .raw(
                "rays",
                &array(rays.iter().map(|ray| {
                    array([
                        ray.at.0.to_string(),
                        number(ray.angle_rad),
                        ray.range_m.map_or("null".into(), number),
                    ])
                })),
            )
            .finish(),
        SensorValue::Imu {
            frame,
            accel_m_s2,
            gyro_rad_s,
        } => Object::new()
            .str("kind", "imu")
            .str("frame", frame)
            .raw("accel_m_s2", &array(accel_m_s2.map(number)))
            .raw("gyro_rad_s", &array(gyro_rad_s.map(number)))
            .finish(),
        SensorValue::EncoderCount {
            pulses,
            rim_speed_m_s,
        } => Object::new()
            .str("kind", "encoder")
            .int("pulses", *pulses)
            .num("rim_speed_m_s", *rim_speed_m_s)
            .finish(),
        SensorValue::Bumper(active) => Object::new()
            .str("kind", "bumper")
            .bool("active", *active)
            .finish(),
        SensorValue::Cliff(active) => Object::new()
            .str("kind", "cliff")
            .bool("active", *active)
            .finish(),
    }
}

pub fn sensor(observation: &SensorObservation) -> String {
    Object::new()
        .str("sensor", &observation.sensor.0)
        .int("delivered_ns", observation.delivered.time.0)
        .str("status", "available")
        .raw("value", &sensor_value(&observation.value))
        .finish()
}

pub fn truth(truth: &GroundTruth) -> String {
    Object::new()
        .int("at_ns", truth.at.0)
        .raw("pose", &pose(&truth.pose))
        .opt("linear_velocity_m_s", vector(truth.linear_velocity_m_s))
        .opt(
            "angular_velocity_rad_s",
            vector(truth.angular_velocity_rad_s),
        )
        .raw(
            "wheels",
            &array(truth.wheels.iter().map(|w| {
                Object::new()
                    .str("wheel", &w.wheel)
                    .num("angle_rad", w.angle_rad)
                    .num("speed_rad_s", w.speed_rad_s)
                    .finish()
            })),
        )
        .raw("contacts", &array(truth.contacts.iter().map(contact)))
        .finish()
}

fn contact(contact: &Contact) -> String {
    Object::new()
        .raw(
            "colliders",
            &array(contact.colliders.iter().map(|c| quoted(c))),
        )
        .raw("point_m", &array(contact.point_m.map(number)))
        .bool("active", contact.active)
        .finish()
}

pub fn estimate(estimate: &FirmwareEstimate) -> String {
    Object::new()
        .int("sampled_ns", estimate.sampled_at.0)
        .str("frame", &estimate.frame)
        .opt("pose", estimate.pose.as_ref().map(pose))
        .raw(
            "raw",
            &array(estimate.raw.iter().map(|raw| {
                Object::new()
                    .str("name", &raw.name)
                    .int("bytes", raw.bytes)
                    .str("digest", &raw.digest)
                    .opt(
                        "file",
                        raw.file.as_ref().map(|f| quoted(&f.to_string_lossy())),
                    )
                    .finish()
            })),
        )
        .finish()
}

/// One retained event as a record of the newline-delimited output, which
/// numbers it `seq`.
pub fn event(entry: &EventEntry, seq: u64) -> String {
    let mut object = Object::new()
        .str("record", "event")
        .int("seq", seq)
        .int("t_ns", entry.stamp.time.0)
        .str("timing", timing(entry.timing));
    if let Some(local) = &entry.local {
        let ticks = Object::new()
            .str("domain", &domain(&local.domain))
            .int("ticks", local.ticks)
            .int("hz", local.ticks_per_second)
            .finish();
        object = object.raw("local", &ticks);
    }
    match &entry.event {
        Event::Channel { id, value } => {
            object = object.str("type", "channel").str("channel", &id.0);
            match value {
                ChannelValue::Bytes(bytes) => object.str("bytes", &hex(bytes)),
                ChannelValue::SpiWords { bits, mosi, miso } => object
                    .int("bits", *bits)
                    .int("mosi", *mosi)
                    .int("miso", *miso),
                ChannelValue::Digital(level) => object.bool("level", *level),
                ChannelValue::Pwm { duty, frequency_hz } => {
                    object.num("duty", *duty).num("frequency_hz", *frequency_hz)
                }
                ChannelValue::Analog { volts } => object.num("volts", *volts),
                ChannelValue::Encoder { high } => object.bool("level", *high),
            }
        }
        Event::ConsoleLine { channel, bytes } => object
            .str("type", "console")
            .str("channel", &channel.0)
            .str("text", &String::from_utf8_lossy(bytes)),
        Event::Signal { id, value } => object
            .str("type", "signal")
            .str("signal", &id.0)
            .num("value", *value),
        Event::Contact(c) => object.str("type", "contact").raw("contact", &contact(c)),
        Event::Truth(t) => object.str("type", "truth").raw("truth", &truth(t)),
        Event::Sensor(s) => object.str("type", "sensor").raw("sensor", &sensor(s)),
        Event::Estimate(e) => object.str("type", "estimate").raw("estimate", &estimate(e)),
        Event::Fault { slot, kind, detail } => object
            .str("type", "fault")
            .opt("slot", slot.as_ref().map(|s| quoted(&s.0)))
            .str("kind", fault_kind(*kind))
            .str("detail", detail),
        Event::Log(text) => object.str("type", "log").str("text", text),
        Event::Host(text) => object.str("type", "host").str("text", text),
        Event::Tracing(on) => object.str("type", "tracing").bool("on", *on),
        Event::Key {
            button,
            acknowledged,
        } => object
            .str("type", "key")
            .str("button", button)
            .bool("acknowledged", *acknowledged),
        Event::InjectionApplied(id) => object
            .str("type", "input_applied")
            .int("injection", id.0.get()),
        Event::State(s) => object.str("type", "state").str("state", state(*s)),
        Event::Loss {
            source,
            channel,
            count,
        } => object
            .str("type", "loss")
            .str("source", &format!("{source:?}").to_lowercase())
            .opt("channel", channel.as_ref().map(|c| quoted(&c.0)))
            .int("count", *count),
    }
    .finish()
}

pub fn clock(clock: &Clock) -> String {
    let frontier = match &clock.frontier {
        Frontier::Coherent => "coherent".to_string(),
        Frontier::Unpublished => "unpublished".into(),
    };
    let mut slots = Object::new();
    for (slot, c) in &clock.slots {
        slots = slots.raw(
            &slot.0,
            &Object::new()
                .int("ticks", c.ticks)
                .int("hz", c.ticks_per_second.get())
                .finish(),
        );
    }
    Object::new()
        .int("committed_ns", clock.committed.0)
        .str("frontier", &frontier)
        .raw("slots", &slots.finish())
        .finish()
}

pub fn stop_reason(reason: &StopReason) -> String {
    match reason {
        StopReason::Deadline => "deadline".into(),
        StopReason::End => "end".into(),
        StopReason::Paused(cause) => format!("paused:{}", format!("{cause:?}").to_lowercase()),
        StopReason::Reached => "reached".into(),
        StopReason::Halted => "halted".into(),
        StopReason::Stopped => "stopped".into(),
        StopReason::StepCompleted => "step_completed".into(),
        StopReason::Failed(_) => "failed".into(),
    }
}

pub fn stop(report: &StopReport) -> String {
    let mut object = Object::new()
        .str("reason", &stop_reason(&report.reason))
        .raw("clock", &clock(&report.clock))
        .int("completed_steps", report.completed_steps)
        .bool("perturbed", report.perturbed);
    if let StopReason::Failed(error) = &report.reason {
        object = object.str("error", &error.to_string());
    }
    object.finish()
}

pub fn metrics(m: &MetricsInterval) -> String {
    let mut counters = Object::new();
    for (name, value) in &m.counters {
        counters = counters.int(name, *value);
    }
    Object::new()
        .int("from_ns", m.from.0)
        .int("to_ns", m.to.0)
        .int("wall_ns", m.wall_ns)
        .int("pace_wait_ns", m.pace_wait_ns)
        .opt("real_time_ratio", m.real_time_ratio.map(number))
        .int("events", m.event_count)
        .raw(
            "losses",
            &Object::new()
                .int("producer", m.drops.producer)
                .int("recorder", m.drops.recorder)
                .int("subscriber", m.drops.subscriber)
                .finish(),
        )
        .raw("counters", &counters.finish())
        .finish()
}

fn channel_kind(kind: ChannelKind) -> &'static str {
    match kind {
        ChannelKind::ByteStream(Direction::Tx) => "bytes_tx",
        ChannelKind::ByteStream(Direction::Rx) => "bytes_rx",
        ChannelKind::SpiExchange => "spi",
        ChannelKind::DigitalLine => "digital",
        ChannelKind::Pwm => "pwm",
        ChannelKind::Analog => "analog",
        ChannelKind::Encoder => "encoder",
    }
}

fn layer(layer: SignalLayer) -> &'static str {
    match layer {
        SignalLayer::GroundTruth => "ground_truth",
        SignalLayer::Sensor => "sensor",
        SignalLayer::Estimate => "estimate",
        SignalLayer::Actuator => "actuator",
    }
}

fn duration(ns: u64) -> String {
    format!("\"{}ms\"", ns as f64 / 1e6)
}

pub fn capabilities(caps: &Capabilities) -> String {
    let operations = array(
        caps.operations
            .iter()
            .map(|op| quoted(&format!("{op:?}").to_lowercase())),
    );
    let deadlines = match &caps.deadlines {
        DeadlineSupport::None => quoted("none"),
        DeadlineSupport::ConfiguredEnd => quoted("configured_end"),
        DeadlineSupport::Any { resolution } => {
            Object::new().raw("any", &duration(resolution.0)).finish()
        }
    };
    let landing = match &caps.input_landing {
        LandingSupport::None => quoted("none"),
        LandingSupport::NextBoundary { preloaded } => Object::new()
            .bool("next_boundary", true)
            .raw(
                "preloaded_ns",
                &array(preloaded.iter().map(|t| t.0.to_string())),
            )
            .finish(),
        LandingSupport::Any { resolution } => {
            Object::new().raw("any", &duration(resolution.0)).finish()
        }
    };
    let steps = array(
        [
            ("sync_boundary", caps.sync_step),
            ("native_tick", caps.native_tick),
        ]
        .into_iter()
        .filter(|(_, on)| *on)
        .map(|(name, _)| quoted(name)),
    );
    let mut slots = Object::new();
    for (slot, s) in &caps.slots {
        let operations = array(
            s.operations
                .iter()
                .map(|op| quoted(&format!("{op:?}").to_lowercase())),
        );
        let execution = match s.execution {
            Execution::Emulated => "emulated",
            Execution::Native => "native",
        };
        slots = slots.raw(
            &slot.0,
            &Object::new()
                .str("execution", execution)
                .raw("operations", &operations)
                .finish(),
        );
    }
    Object::new()
        .raw("operations", &operations)
        .raw("deadlines", &deadlines)
        .raw("input_landing", &landing)
        .bool("pace_while_running", caps.pace_while_running)
        .bool("pace_factors", caps.pace_factors)
        .str("event_timing", timing(caps.event_timing))
        .raw("steps", &steps)
        .raw("slots", &slots.finish())
        .opt("focus_mcu", caps.focus_mcu.as_ref().map(|s| quoted(&s.0)))
        .raw("buttons", &array(caps.buttons.iter().map(|b| quoted(b))))
        .raw(
            "commands",
            &array(caps.commands.iter().map(|c| quoted(c.id))),
        )
        .opt(
            "mcu_console",
            caps.mcu_console.as_ref().map(|c| quoted(&c.0)),
        )
        .raw(
            "channels",
            &array(caps.channels.iter().map(|c| {
                Object::new()
                    .str("id", &c.id.0)
                    .str("domain", &domain(&c.domain))
                    .str("kind", channel_kind(c.kind))
                    .bool("can_inject", c.can_inject)
                    .finish()
            })),
        )
        .raw(
            "signals",
            &array(caps.signals.iter().map(|s| {
                Object::new()
                    .str("id", &s.id.0)
                    .str("layer", layer(s.layer))
                    .str("unit", &s.unit)
                    .finish()
            })),
        )
        // Every recording starts with these two: no session replays or snapshots.
        .bool("replay", false)
        .raw("snapshots", "[]")
        .finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strings_and_numbers_are_valid_json() {
        assert_eq!(quoted("a\"b\\c\n\u{1}"), "\"a\\\"b\\\\c\\n\\u0001\"");
        assert_eq!(number(0.1), "0.1");
        assert_eq!(number(2.0), "2");
        assert_eq!(number(f64::NAN), "null");
        let object = Object::new()
            .str("a", "x")
            .int("b", -3i64)
            .bool("c", true)
            .opt("d", None)
            .finish();
        assert_eq!(object, r#"{"a":"x","b":-3,"c":true,"d":null}"#);
    }
}
