// SPDX-License-Identifier: Apache-2.0
//! The matcher: each turn of the scanner matched against the map built from
//! the turns before it.

use sweepersim_error::Error;
use super::*;

#[derive(Clone, Copy, Debug)]
pub struct Config {
    pub latency_ticks: u64,
    pub reject_degenerate: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            // Board delivery calibration: median AP delivery minus simulator
            // last-bin sample tick on the default 900 s S50 recording.
            latency_ticks: 7317,
            reject_degenerate: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    Waiting,
    Seeding,
    Tracking,
    Predicted,
    Lost,
    NoLds,
    Unavailable,
    Unsupported,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            Self::Waiting => "waiting",
            Self::Seeding => "seeding",
            Self::Tracking => "tracking",
            Self::Predicted => "predicted",
            Self::Lost => "lost",
            Self::NoLds => "no_lds",
            Self::Unavailable => "unavailable",
            Self::Unsupported => "unsupported",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Ray {
    pub bin: u16,
    pub delivery_tick: u64,
    pub local_hit: [f64; 2],
    pub origin: [f64; 2],
    pub hit: [f64; 2],
}

#[derive(Clone, Debug)]
pub struct Turn {
    pub tick: u64,
    pub odometry: Pose,
    pub rays: Vec<Ray>,
    pub slip: bool,
    pub slots: usize,
}

#[derive(Clone, Copy, Debug)]
pub struct Estimate {
    pub tick: Option<u64>,
    pub pose: Pose,
    pub valid: bool,
    pub state: State,
    pub reason: &'static str,
    pub last_match: Option<u64>,
    pub quality: Quality,
}

#[derive(Clone, Copy, Debug)]
pub struct PathPoint {
    pub tick: u64,
    pub pose: Pose,
}

#[derive(Clone, Copy, Debug)]
pub struct TurnReport {
    pub reference: u64,
    pub available: u64,
    pub pose: Option<Pose>,
    pub outcome: &'static str,
    pub estimate: Estimate,
    pub slots: usize,
    pub slip: bool,
    pub correction: [f64; 3],
}

pub(super) struct Tracking {
    pub(super) grid: Grid,
    pub(super) field: Field,
    pub(super) map_from_odom: Pose,
    pub(super) state: State,
    pub(super) reason: &'static str,
    pub(super) seeded: Option<u64>,
    pub(super) last_match: Option<u64>,
    pub(super) last_insert: Option<PathPoint>,
    pub(super) last_distance: MotionExtent,
    pub(super) failed: u64,
    pub(super) quality: Quality,
    pub(super) path: Vec<PathPoint>,
}

impl Tracking {
    pub(super) fn new(state: State) -> Self {
        Self {
            grid: Grid::default(),
            field: Field::new(),
            map_from_odom: Pose::default(),
            state,
            reason: "initial",
            seeded: None,
            last_match: None,
            last_insert: None,
            last_distance: MotionExtent::default(),
            failed: 0,
            quality: Quality::default(),
            path: Vec::new(),
        }
    }

    pub(super) fn fail(&mut self, tick: u64, reason: &'static str) {
        self.failed += 1;
        self.state = match self.last_match.or(self.seeded) {
            Some(m) if tick.saturating_sub(m) >= AP_HZ => State::Lost,
            Some(_) => State::Predicted,
            None => State::Waiting,
        };
        self.reason = reason;
    }

    pub(super) fn window(&self, distance: MotionExtent, slip: bool) -> Window {
        let base_xy = if slip { 200 } else { 120 };
        let base_yaw = if slip { 32 } else { 16 };
        let unknown = std::array::from_fn::<_, 2, _>(|i| {
            (distance.unknown[i] - self.last_distance.unknown[i]).max(0.0)
        });
        let driven = std::array::from_fn::<_, 2, _>(|i| {
            if self.failed > 0 {
                (distance.driven[i] - self.last_distance.driven[i]).max(0.0)
            } else {
                0.0
            }
        });
        let xy = base_xy
            + ((unknown[0] + 0.20 * driven[0]) / 0.04)
                .ceil()
                .min(f64::from((600 - base_xy) / 40)) as i32
                * 40;
        let yaw = base_yaw
            + ((unknown[1] + 0.25 * driven[1]).to_degrees())
                .ceil()
                .min(f64::from((80 - base_yaw) / 4)) as i32
                * 4;
        Window {
            xy,
            yaw,
            wide: slip || xy > 120 || yaw > 16,
        }
    }
}

fn separated(a: Pose, b: Pose) -> bool {
    (a.x - b.x).hypot(a.y - b.y) >= 0.10 || wrap(a.yaw - b.yaw).abs() >= 5.0_f64.to_radians()
}

/// Recoverable inputs skipped since matcher construction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DroppedInputs {
    pub wire: u64,
    pub fields: u64,
    pub speed: u64,
    pub phase: u64,
    pub motion: u64,
}

pub struct Matcher {
    pub(super) geometry: Geometry,
    pub(super) config: Config,
    pub(super) odom: Odometry,
    pub(super) assembler: Assembler,
    pub(super) latest_input: Option<u64>,
    pub(super) completed: Option<u64>,
    pub(super) capability: State,
    pub(super) diagnostics: bool,
    pub(super) turns: VecDeque<Turn>,
    pub(super) reports: VecDeque<TurnReport>,
    pub(super) tracking: Tracking,
    pub(super) last_lds: Option<u64>,
    pub(super) revolution: u64,
    pub(super) nominal_revolution: u64,
    pub(super) dropped: DroppedInputs,
    pub(super) stationary_scan: Option<(u64, [u16; 360])>,
}

impl Matcher {
    pub fn new(geometry: Geometry, config: Config) -> Result<Self, Error> {
        let s = geometry.sensor;
        let numeric = [
            s.forward,
            s.range,
            s.range_min,
            s.hz,
            s.lens[0],
            s.lens[1],
            s.sector_time,
            geometry.scanner_y,
            geometry.track,
            geometry.metres_per_count[0],
            geometry.metres_per_count[1],
            geometry.max_wheel_m_s[0],
            geometry.max_wheel_m_s[1],
        ];
        if numeric.iter().any(|x| !x.is_finite())
            || geometry.track <= 0.0
            || geometry
                .metres_per_count
                .iter()
                .any(|v| v.abs() <= 0.0 || v.abs() > 0.05)
            || geometry
                .max_wheel_m_s
                .iter()
                .any(|v| !(0.0..=10.0).contains(v) || *v == 0.0)
            || [s.forward, geometry.scanner_y, s.lens[0]]
                .into_iter()
                .any(|v| v.abs() > CELL * SIZE as f64 / 2.0)
            || s.sector_time.abs() > 1.0
            || (s.enabled
                && (!(0.1..=30.0).contains(&s.hz)
                    || s.range_min < 0.0
                    || s.range < s.range_min
                    || s.range > 16.384
                    || s.lens[0] < 0.0))
            || config.latency_ticks > AP_HZ / 2
        {
            return Err(Error::fault("invalid matcher geometry or timing configuration"));
        }
        let capability = if !s.enabled {
            State::Unavailable
        } else if s.bins != 360 {
            State::Unsupported
        } else {
            State::Waiting
        };
        let nominal_revolution = if s.enabled {
            (AP_HZ as f64 / s.hz).round_ties_even() as u64
        } else {
            0
        };
        Ok(Self {
            geometry,
            config,
            odom: Odometry::default(),
            assembler: Assembler::default(),
            latest_input: None,
            completed: None,
            capability,
            diagnostics: false,
            turns: VecDeque::new(),
            reports: VecDeque::new(),
            tracking: Tracking::new(capability),
            last_lds: None,
            stationary_scan: None,
            nominal_revolution,
            revolution: nominal_revolution,
            dropped: DroppedInputs::default(),
        })
    }

    pub(super) fn open_tick(&mut self, tick: u64) -> Result<(), Error> {
        if self.completed.is_some_and(|t| tick <= t) || self.latest_input.is_some_and(|t| tick < t)
        {
            return Err(Error::fault(format!(
                "tick {tick}: event delivered outside the open tick"
            )));
        }
        self.latest_input = Some(tick);
        Ok(())
    }

    pub fn push(&mut self, tick: u64, event: Input<'_>) -> Result<(), Error> {
        self.open_tick(tick)?;
        match event {
            Input::Motion(m) if m.gyro_z.is_finite() => self.odom.push(tick, m, self.geometry),
            Input::Motion(_) => self.dropped.motion += 1,
            Input::Lds(packet) => self.push_packet(tick, packet),
            Input::Bumper(pressed) => self.odom.bumper(tick, pressed),
            _ => {}
        }
        Ok(())
    }

    pub fn push_lds_bytes(&mut self, tick: u64, raw: &[u8; 22]) -> Result<(), Error> {
        self.open_tick(tick)?;
        match Packet::decode(raw) {
            Ok(packet) => self.push_packet(tick, packet),
            Err(_) => self.dropped.wire += 1,
        }
        Ok(())
    }

    pub(super) fn push_packet(&mut self, tick: u64, packet: Packet) {
        if self.capability != State::Waiting {
            return;
        }
        if packet.slot >= LDS_SLOTS
            || packet
                .samples
                .iter()
                .any(|s| s.flags > 3 || s.distance_mm > 0x3fff)
        {
            self.dropped.fields += 1;
            return;
        }
        let table = self.geometry.timing == Timing::Table;
        // A table packet's oldest bin must fit inside the maximum turn
        // duration. Slower but usable packets can arrive during spin-up.
        let min_speed = if table { 2 * 3 * 3840 / 360 } else { 1 };
        if packet.speed_q6 < min_speed {
            self.dropped.speed += 1;
            return;
        }
        let period = if table {
            (AP_HZ as f64 * 3840.0 / f64::from(packet.speed_q6)).round_ties_even() as u64
        } else {
            self.nominal_revolution
        };
        // One speed word cannot push the silence and gap deadlines far
        // from the board's nominal period. Keep measured intra-packet timing.
        let nominal = self.nominal_revolution;
        self.revolution = period.clamp(nominal * 7 / 10, nominal * 13 / 10);
        if !self
            .assembler
            .push(TimedPacket { tick, packet }, period, self.revolution)
        {
            self.dropped.phase += 1;
        }
        self.last_lds = Some(tick);
    }

    pub fn dropped_inputs(&self) -> DroppedInputs {
        self.dropped
    }

    pub fn advance_to(&mut self, tick: u64) {
        if self.completed.is_some_and(|t| tick <= t) || self.latest_input.is_some_and(|t| tick < t)
        {
            return;
        }
        self.completed = Some(tick);
        while let Some(packets) = self.assembler.pending.front() {
            let Some(reference) = packets.last().map(|p| p.tick) else {
                break;
            };
            if self
                .odom
                .latest_tick()
                .is_none_or(|latest| latest < reference)
                && tick < reference.saturating_add(60 * MS)
            {
                break;
            }
            let Some(packets) = self.assembler.pending.pop_front() else {
                break;
            };
            let result = self.deskew(&packets, reference);
            self.process(reference, tick, result, &packets);
        }
        if self.last_lds.is_some_and(|t| tick - t >= self.silence()) {
            self.assembler.packets.clear();
            self.assembler.last = None;
            self.stationary_scan = None;
            self.tracking.state = State::NoLds;
            self.tracking.reason = "packet_silence";
        } else if self.last_lds.is_some()
            && matches!(
                self.tracking.state,
                State::Predicted | State::Tracking | State::Seeding
            )
            && self
                .tracking
                .last_match
                .or(self.tracking.seeded)
                .is_some_and(|t| tick - t >= AP_HZ)
        {
            self.tracking.state = State::Lost;
            self.tracking.reason = "match_timeout";
        }
    }

    /// Next status/timing transition when no more events arrive. An adapter
    /// can call advance_to at this boundary even during an otherwise idle span.
    pub fn next_deadline(&self) -> Option<u64> {
        let now = self.completed?;
        let turn = self
            .assembler
            .pending
            .front()
            .and_then(|p| p.last())
            .map(|p| p.tick.saturating_add(60 * MS));
        let silence = self.last_lds.map(|t| t.saturating_add(self.silence()));
        let lost = self
            .tracking
            .last_match
            .or(self.tracking.seeded)
            .filter(|_| {
                matches!(
                    self.tracking.state,
                    State::Predicted | State::Tracking | State::Seeding
                )
            })
            .map(|t| t.saturating_add(AP_HZ));
        let stale = self
            .odom
            .latest_tick()
            .filter(|_| self.tracking.seeded.is_some())
            .map(|t| t.saturating_add(60 * MS + 1));
        [turn, silence, lost, stale]
            .into_iter()
            .flatten()
            .filter(|&t| t > now)
            .min()
    }

    pub(super) fn silence(&self) -> u64 {
        (AP_HZ / 2).max(self.revolution * 3 / 2)
    }

    /// Replay can request turn geometry and outcomes for offline scoring.
    /// The live consumer can leave this disabled and read the current estimate.
    pub fn enable_diagnostics(&mut self) {
        self.diagnostics = true;
    }
    pub fn next_turn(&mut self) -> Option<Turn> {
        self.turns.pop_front()
    }
    pub fn next_report(&mut self) -> Option<TurnReport> {
        self.reports.pop_front()
    }

    pub fn estimate(&self) -> Estimate {
        let m = self.odom.latest();
        let now = self.completed.unwrap_or(0);
        Estimate {
            tick: m.map(|v| v.0),
            pose: m.map_or(Pose::default(), |v| {
                self.tracking.map_from_odom.compose(v.1)
            }),
            valid: self.tracking.seeded.is_some()
                && m.is_some_and(|v| now.saturating_sub(v.0) <= 60 * MS),
            state: self.tracking.state,
            reason: self.tracking.reason,
            last_match: self.tracking.last_match,
            quality: self.tracking.quality,
        }
    }

    pub fn grid(&self) -> GridView<'_> {
        self.tracking.grid.view()
    }
    pub fn path(&self) -> &[PathPoint] {
        &self.tracking.path
    }

    pub(super) fn process(
        &mut self,
        reference: u64,
        now: u64,
        result: Result<Turn, &'static str>,
        packets: &[TimedPacket],
    ) {
        let distance = self
            .odom
            .distance(reference)
            .unwrap_or(self.tracking.last_distance);
        let tracking = &mut self.tracking;
        tracking.quality = Quality::default();
        let mut outcome = "rejected";
        let mut inserted = false;
        let mut correction = [0.0; 3];
        let (pose, slots, slip) = match &result {
            Ok(turn) => {
                let mut pose = tracking.map_from_odom.compose(turn.odometry);
                if tracking.seeded.is_none() {
                    if turn.slip {
                        tracking.fail(reference, "seed_slip");
                    } else {
                        tracking.seeded = Some(reference);
                        tracking.last_distance = distance;
                        tracking.state = State::Seeding;
                        tracking.reason = "seed";
                        tracking.failed = 0;
                        inserted = true;
                        outcome = "predicted";
                    }
                } else {
                    let window = tracking.window(distance, turn.slip);
                    let reach = turn
                        .rays
                        .iter()
                        .map(|r| r.hit[0].hypot(r.hit[1]))
                        .fold(0.0_f64, f64::max)
                        .max(self.geometry.sensor.range)
                        + f64::from(window.xy) / 1000.0
                        + 0.05;
                    tracking.field.prepare(&tracking.grid, pose, reach);
                    let matched = search::find(
                        &tracking.field,
                        pose,
                        &turn.rays,
                        window,
                        self.config.reject_degenerate,
                    );
                    tracking.quality = matched.quality;
                    if let Some([dx, dy, da]) = matched.delta {
                        correction = [dx, dy, da];
                        pose = Pose {
                            x: pose.x + dx,
                            y: pose.y + dy,
                            yaw: wrap(pose.yaw + da),
                        };
                        tracking.map_from_odom = pose.compose(turn.odometry.inverse());
                        tracking.state = State::Tracking;
                        tracking.reason = matched.reason;
                        tracking.last_match = Some(reference);
                        tracking.last_distance = distance;
                        tracking.failed = 0;
                        outcome = "matched";
                        if tracking.path.last().is_none_or(|p| separated(pose, p.pose)) {
                            tracking.path.push(PathPoint {
                                tick: reference,
                                pose,
                            });
                        }
                        inserted = !turn.slip
                            && tracking.last_insert.is_some_and(|p| {
                                reference.saturating_sub(p.tick) >= 400 * MS
                                    && separated(pose, p.pose)
                            });
                    } else {
                        tracking.fail(reference, matched.reason);
                    }
                }
                // Once seeded, only an accepted scan with continuous motion
                // can come through the insertion gate, including after a reset.
                if inserted {
                    tracking.grid.insert(pose, &turn.rays);
                    tracking.last_insert = Some(PathPoint {
                        tick: reference,
                        pose,
                    });
                }
                (Some(pose), turn.slots, turn.slip)
            }
            Err(why) => {
                tracking.fail(reference, why);
                (
                    self.odom
                        .at(reference)
                        .map(|p| tracking.map_from_odom.compose(p.0)),
                    0,
                    false,
                )
            }
        };
        if outcome == "matched" && tracking.quality.yaw_observable && !slip {
            let mut ranges = [0; 360];
            for packet in packets {
                for (i, sample) in packet.packet.samples.iter().enumerate() {
                    if sample.flags == 0
                        && f64::from(sample.distance_mm) / 1000.0 >= self.geometry.sensor.range_min
                        && f64::from(sample.distance_mm) / 1000.0 <= self.geometry.sensor.range
                    {
                        ranges[usize::from(packet.packet.slot) * 4 + i] = sample.distance_mm;
                    }
                }
            }
            if let Some((since, previous)) = self
                .stationary_scan
                .as_ref()
                .filter(|(since, _)| reference - since <= self.silence())
            {
                // Raw ranges are independent of the gyro prediction and can
                // detect rotation well below the search's yaw lattice step.
                let mut shared = 0;
                let mut quadrants = 0u8;
                let unchanged = previous
                    .iter()
                    .zip(&ranges)
                    .enumerate()
                    .all(|(bin, (&a, &b))| {
                        if a == 0 || b == 0 {
                            return true;
                        }
                        shared += 1;
                        quadrants |= 1 << (bin / 90);
                        a == b
                    });
                if unchanged && shared >= 48 && quadrants.count_ones() >= 3 {
                    self.odom.confirm_stationary(*since, reference);
                }
            }
            self.stationary_scan = Some((reference, ranges));
        } else {
            self.stationary_scan = None;
        }
        if self.diagnostics {
            self.reports.push_back(TurnReport {
                reference,
                available: now,
                pose,
                outcome,
                estimate: self.estimate(),
                slots,
                slip,
                correction,
            });
            if let Ok(turn) = result {
                self.turns.push_back(turn);
            }
        }
    }

    pub fn odometry(&self) -> Option<(u64, Pose, f64, bool)> {
        self.odom.latest()
    }
    pub fn capability(&self) -> State {
        self.capability
    }

    pub(super) fn deskew(&self, packets: &[TimedPacket], tick: u64) -> Result<Turn, &'static str> {
        if packets.len() < 60 {
            return Err("slot_coverage");
        }
        let (odometry, segment) = self.odom.at(tick).ok_or("motion_unbracketed")?;
        if self
            .odom
            .bracket_end(tick)
            .is_none_or(|end| end > tick.saturating_add(60 * MS))
        {
            return Err("motion_deadline");
        }
        let inv = odometry.inverse();
        let sensor = self.geometry.sensor;
        let mut quadrants = 0u8;
        let mut rays = Vec::with_capacity(packets.len() * 4);
        let mut first = None;
        let mut prev_anchor = None;
        for TimedPacket {
            tick: delivery,
            packet,
        } in packets
        {
            let measured_hz = f64::from(packet.speed_q6) / 3840.0;
            let hz = if self.geometry.timing == Timing::Table {
                measured_hz
            } else {
                sensor.hz
            };
            // The nominal ray source turns at its model rate even when
            // the reported spindle speed thins the packet delivery.
            let spin = hz * TAU;
            let last = delivery
                .checked_sub(self.config.latency_ticks)
                .ok_or("packet_timing")?;
            if prev_anchor.is_some_and(|p| last <= p) {
                return Err("packet_timing");
            }
            prev_anchor = Some(last);
            for (i, sample) in packet.samples.iter().enumerate() {
                let elapsed = ((3 - i) as f64 * AP_HZ as f64 / (hz * sensor.bins as f64))
                    .round_ties_even() as u64;
                let sample_tick = last.checked_sub(elapsed).ok_or("packet_timing")?;
                let start = *first.get_or_insert(sample_tick);
                if tick - start > AP_HZ / 2 {
                    return Err("turn_duration");
                }
                let (sample_pose, sample_segment) =
                    self.odom.at(sample_tick).ok_or("motion_unbracketed")?;
                if segment != sample_segment {
                    return Err("motion_discontinuity");
                }
                let range = f64::from(sample.distance_mm) / 1000.0;
                if sample.flags != 0
                    || range == 0.0
                    || range < sensor.range_min
                    || range > sensor.range
                {
                    continue;
                }
                let bin = u16::from(packet.slot) * 4 + i as u16;
                quadrants |= 1 << (bin / 90);
                let angle = sensor.beam_angle(u64::from(bin), spin);
                let [lx, ly] = sensor.lens_offset(angle);
                let origin = [sensor.forward + lx, self.geometry.scanner_y + ly];
                let (sin, cos) = angle.sin_cos();
                let delta = inv.compose(sample_pose);
                let local_hit = [origin[0] + range * cos, origin[1] + range * sin];
                rays.push(Ray {
                    bin,
                    delivery_tick: *delivery,
                    local_hit,
                    origin: delta.point(origin),
                    hit: delta.point(local_hit),
                });
            }
        }
        if rays.len() < 48 || quadrants.count_ones() < 3 {
            return Err("return_coverage");
        }
        let slip = self.odom.slip_between(first.unwrap_or(tick), tick);
        Ok(Turn {
            tick,
            odometry,
            rays,
            slip,
            slots: packets.len(),
        })
    }
}
