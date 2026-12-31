// SPDX-License-Identifier: Apache-2.0
//! Navigation half: the state machine and its 1 ms step. It sees the lidar and
//! what the motor controller reports over the link, nothing else. The work is
//! split: [`motion`], [`cleaning`], [`docking`], [`safety`], [`recover`].
use crate::geom::*;
use crate::io::*;
use crate::map::*;
use crate::plan::*;
use crate::proto::{self, flag, Command, Decoder, Message, Status};
use crate::robot::{Body, Pack};
use crate::slam::*;
use core::f32::consts::{FRAC_PI_2, PI};

mod cleaning;
mod docking;
mod motion;
mod recover;
mod safety;
#[cfg(test)]
mod tests;

pub use safety::Failure;

// Behaviour choices, not measurements.
const V_MAX: f32 = 0.22;
const W_MAX: f32 = 1.4;
const EVENTS: usize = 32;
const CRUMBS: usize = 256;
/// Without a status for this long the link is taken to be down.
const STATUS_TIMEOUT_US: u64 = 200_000;
/// Commands the motor controller may leave unacknowledged.
const UNACKED_MAX: u16 = 30;
/// So much known floor that no way leads to is more than the odd corner behind
/// furniture: the robot is shut off from it, m².
const CUT_OFF_M2: f32 = 1.0;
/// Times no way home is found before the robot gives up.
const HOME_TRIES: u32 = 3;
/// Times in one job the robot's own marks are dropped to open a way.
const FORGETS: u32 = 3;
/// So long a time of cleaning must bring this many cells of new floor, a
/// quarter of a square metre, or the clean is over.
const GAIN_MS: u32 = 600_000;
const GAIN_CELLS: u32 = 100;
/// Routes that fail one after the other with the robot not having moved before
/// it backs out.
const STALLS: u32 = 4;
/// Escapes from one place before the robot gives it up.
const ESCAPE_TRIES: u32 = 2;
/// Escapes this near each other are from the same place, m.
const SAME_PLACE_M: f32 = 0.6;

/// What the robot reports: a phase it enters, or something that happened.
#[derive(Clone, Copy, Debug)]
pub struct Event {
    pub what: &'static str,
    pub value: f32,
    pub phase: bool,
}

/// What an empty place of the event ring holds.
const NO_EVENT: Event = Event { what: "", value: 0.0, phase: false };

#[derive(Clone, Copy, PartialEq, Debug)]
#[repr(u8)]
pub enum State {
    Idle = 0,
    Survey,
    Undock,
    Select,
    ToWall,
    Wall,
    ToLane,
    Lanes,
    ToFrontier,
    Home,
    HomeSearch,
    Face,
    Approach,
    Docked,
    Lifted,
    Relocalize,
    /// Safe stop: see [`Failure`].
    Fault,
    Done,
    Paused,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Idle => "idle",
            State::Survey => "survey",
            State::Undock => "undock",
            State::Select => "select",
            State::ToWall | State::Wall => "wall_follow",
            State::ToLane | State::Lanes => "coverage",
            State::ToFrontier => "explore",
            State::Home | State::HomeSearch => "return",
            State::Face | State::Approach => "dock",
            State::Docked => "charge",
            State::Lifted => "lifted",
            State::Relocalize => "relocalize",
            State::Fault => "fault",
            State::Done => "done",
            State::Paused => "paused",
        }
    }
    fn cleaning(self) -> bool {
        matches!(self, State::ToWall | State::Wall | State::ToLane | State::Lanes | State::ToFrontier)
    }
    fn driving(self) -> bool {
        self.cleaning() || matches!(self, State::Home | State::HomeSearch | State::Select)
    }
}

#[derive(Clone, Copy, PartialEq)]
#[repr(u8)]
enum Step {
    None = 0,
    Back,
    Ahead,
    Turn,
    Wait,
    Retrace,
}

#[derive(Clone, Copy)]
struct Manoeuvre {
    step: Step,
    amount: f32,
}

#[derive(PartialEq)]
enum Follow {
    Running,
    Arrived,
    Blocked,
}

pub struct Ap {
    pub state: State,
    resume: State,
    pub body: Body,
    pack: Pack,
    /// Set for a robot that stands backed onto its station and leaves it
    /// forwards: how far in front of the seat, m, the strip that both inner
    /// beams light is about as wide as the front receivers are apart.
    pub leaves_forward: Option<f32>,
    /// Docking, it has turned its rear to the station; and coming up to it,
    /// it has heard the station's inner beams.
    backing: bool,
    beamed: bool,
    /// How often it has come up to the station again to get onto its axis.
    passes: u8,
    /// Cleaning lanes are this many cells apart.
    lane: usize,
    pub slam: Slam,
    pub map: Map,
    plan: Planner,
    // the link
    decoder: Decoder,
    /// The latest report of the motor controller.
    st: Status,
    st_seq: u16,
    st_at: u64,
    odo_at: u64,
    fresh: bool,
    peer_ack: u16,
    seq: u16,
    pub link_up: bool,
    ever_linked: bool,
    queue: [Manoeuvre; 4],
    queue_len: usize,
    m_start: Pose,
    m_t: u64,
    now: u64,
    state_t: u64,
    keys: [u8; 3],
    cmd_v: f32,
    cmd_w: f32,
    // start of the run in map frame: the origin of what is reported
    pub start: Pose,
    pub home: Pose,
    pub home_known: bool,
    path_k: usize,
    goal: usize,
    goal_deadline: u64,
    /// The latest targets no route reached; 0 is none, a cell of the border.
    failed: [usize; 8],
    failed_n: usize,
    pub room: u8,
    wall_start: Pose,
    wall_dist0: f32,
    wall_out_ms: u32,
    wall_touched: bool,
    wall_tries: u32,
    dock_tries: u32,
    /// Times no way home was found since it was asked for.
    home_fails: u32,
    reloc_tries: u32,
    reloc_from: State,
    drop_ms: u32,
    down_ms: u32,
    // health
    pub failure: Failure,
    faults_seen: u8,
    clear: u8,
    motor_retries: u32,
    motor_retry_t: u64,
    scan_since: u64,
    echo_at: u64,
    echo_since: u64,
    release_ms: u32,
    trap_pose: Pose,
    trap_t: u64,
    trap_cmd_ms: u32,
    area_pose: Pose,
    area_t: u64,
    crumbs: [(f32, f32); CRUMBS],
    crumb_n: usize,
    /// Where routes last failed, and how often in a row from there.
    stall_pose: Pose,
    stalls: u32,
    /// Where the escapes not yet left behind began, and how many.
    escape_pose: Pose,
    escapes: u32,
    forgets: u32,
    /// Time cleaned since the covered floor was last counted, and that count.
    gain_ms: u32,
    covered: u32,
    bump_ms: [u32; 2],
    bump_prev: u8,
    cliff_prev: u8,
    bumps_here: u32,
    bump_pose: Pose,
    pub volts: f32,
    low_ms: u32,
    low_battery: bool,
    resume_clean: bool,
    resumed: bool,
    finished: bool,
    events: [Event; EVENTS],
    ev_head: usize,
    ev_tail: usize,
}

impl Ap {
    /// A new `Ap` on the heap: it is too large to build on the stack.
    #[cfg(any(test, feature = "alloc"))]
    pub fn boxed(body: Body, pack: Pack) -> alloc::boxed::Box<Self> {
        let layout = core::alloc::Layout::new::<Self>();
        // SAFETY: the memory has Ap's layout. Zero is a valid value of every
        // field but `events`, whose names are references, and
        // `leaves_forward`, whose None need not be zero: both are written
        // before the box takes the memory as an Ap.
        let mut ap = unsafe {
            let memory = alloc::alloc::alloc_zeroed(layout).cast::<Self>();
            assert!(!memory.is_null());
            core::ptr::addr_of_mut!((*memory).events).write([NO_EVENT; EVENTS]);
            core::ptr::addr_of_mut!((*memory).leaves_forward).write(None);
            alloc::boxed::Box::from_raw(memory)
        };
        ap.init(body, pack);
        ap
    }

    /// Set up in place. The structure is about 4 MB; allocate it zeroed once.
    pub fn init(&mut self, body: Body, pack: Pack) {
        self.body = body;
        self.pack = pack;
        // 0.57 of the body's width: the brushes of neighbouring lanes meet
        self.lane = (body.radius * 1.14 / RES + 0.5) as usize;
        self.state = State::Idle;
        self.resume = State::Select;
        self.failure = Failure::Motor;
        self.decoder = Decoder::new();
        self.slam.init();
        self.map.clr_body = clearance_for(body.reach());
        self.map.clear();
        self.plan.init();
        self.queue = [Manoeuvre { step: Step::None, amount: 0.0 }; 4];
        self.queue_len = 0;
        self.events = [NO_EVENT; EVENTS];
        self.goal = usize::MAX;
        self.failed = [0; 8];
    }

    /// The floor under the body is floor the lidar need not see.
    fn stamp_body(&mut self) {
        let p = self.slam.pose;
        let (x, y) = p.apply(self.body.x, 0.0);
        self.map.stamp_free(x, y, self.body.radius);
    }

    /// The floor around the body that counts as cleaned once it was there.
    fn clean_radius(&self) -> f32 {
        self.lane as f32 * RES / 2.0 + 0.01
    }

    fn say(&mut self, what: &'static str, value: f32) {
        self.put(Event { what, value, phase: false });
    }

    fn put(&mut self, event: Event) {
        self.events[self.ev_head % EVENTS] = event;
        self.ev_head += 1;
        if self.ev_head - self.ev_tail > EVENTS {
            self.ev_tail = self.ev_head - EVENTS;
        }
    }

    pub fn poll_event(&mut self) -> Option<Event> {
        if self.ev_tail == self.ev_head {
            return None;
        }
        let e = self.events[self.ev_tail % EVENTS];
        self.ev_tail += 1;
        Some(e)
    }

    /// Pose in the reporting frame: origin and heading of the start.
    pub fn report_pose(&self) -> Pose {
        let (x, y) = self.start.inverse(self.slam.pose.x, self.slam.pose.y);
        Pose { x, y, th: self.slam.pose.th - self.start.th }
    }

    fn go(&mut self, s: State) {
        if self.state != s {
            if self.state.name() != s.name() {
                // Selecting is a moment between two phases, not one of them.
                let phase = s != State::Select;
                self.put(Event { what: s.name(), value: self.slam.travelled, phase });
            }
            self.state = s;
        }
        self.state_t = self.now;
        self.goal = usize::MAX;
        self.plan.path_len = 0;
        (self.backing, self.beamed, self.passes) = (false, false, 0);
    }

    /// Change state keeping the freshly planned path.
    fn go_keep(&mut self, s: State) {
        let (g, n) = (self.goal, self.plan.path_len);
        self.go(s);
        self.goal = g;
        self.plan.path_len = n;
    }

    fn flag(&self, bit: u8) -> bool {
        self.st.flags & bit != 0
    }

    /// Bytes from the motor controller.
    pub fn receive(&mut self, t_us: u64, bytes: &[u8]) {
        for &b in bytes {
            let Some(Message { seq, ack, body: proto::Body::Status(st) }) = self.decoder.push(b) else {
                continue;
            };
            let stale = t_us.saturating_sub(self.st_at) > STATUS_TIMEOUT_US;
            if self.ever_linked && !stale && !proto::newer(seq, self.st_seq) {
                continue;
            }
            if !self.ever_linked {
                self.ever_linked = true;
                self.volts = st.battery_mv as f32 * 1e-3;
            }
            (self.st, self.st_seq, self.st_at, self.peer_ack, self.fresh) = (st, seq, t_us, ack, true);
        }
    }

    pub fn step(&mut self, t_us: u64, rays: &[Ray]) -> ApOutput {
        self.now = t_us.max(1);
        let ms = self.now / 1000;
        let up = self.ever_linked
            && self.now - self.st_at <= STATUS_TIMEOUT_US
            && self.seq.wrapping_sub(self.peer_ack) <= UNACKED_MAX;
        if up != self.link_up {
            self.link_up = up;
            self.say(if up { "link_restored" } else { "link_lost" }, 0.0);
            // time without a link is not time without progress
            (self.trap_t, self.area_t, self.scan_since) = (self.now, self.now, 0);
        }
        let fresh = core::mem::take(&mut self.fresh);
        if fresh {
            self.odometry();
        }
        if rays.iter().any(|r| r.metres > 0.0) {
            if self.now - self.echo_at > 500_000 {
                self.echo_since = self.now;
            }
            self.echo_at = self.now;
        }
        if self.slam.rays(self.now, rays) {
            self.revolution();
        }
        if up {
            self.keys();
            self.pickup();
            self.arrival();
            self.motor_faults();
        }

        let mut out = ApOutput::default();
        if ms % 10 == 0 {
            self.cmd_v = 0.0;
            self.cmd_w = 0.0;
            if up {
                self.control();
                self.battery();
                self.progress();
            }
            self.seq = self.seq.wrapping_add(1);
            let command = Command {
                linear_mm_s: (self.cmd_v * 1000.0) as i16,
                angular_mrad_s: (self.cmd_w * 1000.0) as i16,
                clean: up && self.state.cleaning(),
                clear: self.clear,
            };
            let body = proto::Body::Command(command);
            out.tx = Some(proto::encode(&Message { seq: self.seq, ack: self.st_seq, body }));
        }
        if up {
            self.contacts();
        }
        if matches!(self.state, State::Docked | State::Done | State::Idle) {
            self.scan_since = 0;
        } else {
            out.scanner = 0.7;
            if self.scan_since == 0 {
                self.scan_since = self.now;
            }
        }
        out
    }

    fn odometry(&mut self) {
        let dt = (self.st_at - self.odo_at) as f32 * 1e-6;
        self.odo_at = self.st_at;
        // Idle: keep the gyro bias fresh while waiting
        let still = self.state == State::Idle || (self.cmd_v == 0.0 && self.cmd_w == 0.0);
        self.slam.odometry(&self.body, &self.st, dt, still);
    }

    /// A lidar revolution is complete.
    fn revolution(&mut self) {
        if !self.link_up {
            self.slam.scan_len = 0;
            return;
        }
        match self.state {
            State::Survey if self.now - self.state_t > 1_300_000 => self.slam.seed(&mut self.map),
            State::Idle | State::Survey | State::Lifted | State::Relocalize => self.slam.scan_len = 0,
            State::Done | State::Paused | State::Docked | State::Fault => self.slam.scan_len = 0,
            _ => {
                self.slam.update(&mut self.map, self.st.gyro_mrad as f32 * 1e-3);
            }
        }
    }

    fn keys(&mut self) {
        let pressed = [0, 1].map(|i| self.st.keys[i] != self.keys[i]);
        self.keys = self.st.keys;
        if pressed[0] {
            match self.state {
                State::Idle | State::Done => self.begin(),
                State::Paused => {
                    let r = self.resume;
                    self.go(r);
                }
                State::Fault => {
                    // try again: the motor controller forgets its faults
                    self.clear = self.clear.wrapping_add(1);
                    self.motor_retries = 0;
                    self.scan_since = 0;
                    self.bump_ms = [0; 2];
                    let r = self.resume;
                    self.go(r);
                }
                State::Docked => {
                    self.resume_clean = false;
                    self.finished = false;
                    self.undock();
                }
                _ => {
                    self.resume = self.state;
                    self.go(State::Paused);
                    self.flush();
                }
            }
        }
        if pressed[1] && !matches!(self.state, State::Idle | State::Docked | State::Fault) {
            self.finished = true;
            self.start_home();
        }
    }

    /// Picked up and put down.
    fn pickup(&mut self) {
        let drops = self.st.flags & (flag::DROP_LEFT | flag::DROP_RIGHT);
        if drops == flag::DROP_LEFT | flag::DROP_RIGHT {
            self.drop_ms += 1;
            self.down_ms = 0;
        } else if drops == 0 {
            self.down_ms += 1;
            self.drop_ms = 0;
        }
        if self.drop_ms == 100 && !matches!(self.state, State::Idle | State::Lifted | State::Fault) {
            self.say("lifted_up", 0.0);
            self.flush();
            if self.state != State::Relocalize {
                self.reloc_from = self.state;
            }
            self.go(State::Lifted);
        }
    }

    /// On the station.
    fn arrival(&mut self) {
        let homing = matches!(self.state, State::Approach | State::HomeSearch | State::Home | State::Face);
        if homing && self.flag(flag::DOCK_PRESENT) {
            self.flush();
            self.home = self.slam.pose;
            self.home_known = true;
            self.say("docked", self.slam.travelled);
            self.go(State::Docked);
        }
    }

    fn battery(&mut self) {
        if self.st.battery_mv == 0 {
            return; // not measured
        }
        self.volts += (self.st.battery_mv as f32 * 1e-3 - self.volts) * 0.005;
        if self.state.cleaning() || self.state == State::Select {
            self.low_ms = if self.volts < self.pack.low_v { self.low_ms + 10 } else { 0 };
            if self.low_ms > 3000 && !self.low_battery {
                self.low_battery = true;
                self.resume_clean = !self.resumed;
                self.say("low_battery", self.volts);
                self.start_home();
            }
        }
    }

    fn begin(&mut self) {
        self.map.clear();
        self.slam.init();
        self.odometry();
        self.start = Pose::default();
        self.home = Pose::default();
        self.home_known = self.flag(flag::DOCK_PRESENT);
        self.finished = false;
        self.resumed = false;
        self.low_battery = false;
        self.wall_tries = 0;
        (self.stalls, self.escapes, self.forgets) = (0, 0, 0);
        (self.gain_ms, self.covered) = (0, 0);
        self.failed = [0; 8];
        self.go(State::Survey);
    }

    fn undock(&mut self) {
        self.go(State::Undock);
        if self.leaves_forward.is_some() {
            self.push(Step::Ahead, 0.3);
        } else {
            self.push(Step::Back, 0.3);
            self.push(Step::Turn, PI);
        }
    }

    fn control(&mut self) {
        if self.queue_len > 0 && !matches!(self.state, State::Idle | State::Lifted | State::Paused | State::Docked) {
            self.manoeuvre();
            self.health();
            if self.state.cleaning() {
                let p = self.slam.pose;
                self.map.mark_disc(p.x, p.y, self.clean_radius(), COVERED);
            }
            return;
        }
        let in_state = self.now - self.state_t;
        match self.state {
            State::Idle | State::Paused | State::Done => {}
            State::Survey => {
                if in_state > 1_200_000 && in_state <= 1_210_000 {
                    let a = self.wall_angle();
                    self.slam.pose = Pose { x: 0.0, y: 0.0, th: -a };
                    self.start = self.slam.pose;
                    self.home = self.slam.pose;
                    self.slam.live = [(0.0, 0.0, 0); 360];
                    self.slam.scan_len = 0;
                    self.map.clear();
                    self.say("wall_angle", a.to_degrees());
                }
                if in_state > 2_600_000 {
                    if self.flag(flag::DOCK_PRESENT) {
                        self.undock();
                    } else {
                        self.go(State::Select);
                    }
                }
            }
            State::Undock => {
                // manoeuvres done
                let (x, y) = (self.home.x, self.home.y);
                self.map.mark_disc(x, y, 0.05, SKIP);
                self.go(State::Select);
            }
            State::Select => self.select(),
            State::ToWall => match self.follow() {
                Follow::Running => {}
                Follow::Arrived => {
                    self.wall_start = self.slam.pose;
                    self.wall_dist0 = self.slam.travelled;
                    self.wall_out_ms = 0;
                    self.wall_touched = false;
                    self.go(State::Wall);
                    self.push(Step::Turn, 0.0);
                }
                Follow::Blocked => {
                    self.blocked();
                    self.go(State::ToLane);
                }
            },
            State::Wall => self.wall(),
            State::ToLane | State::Lanes => self.lanes(),
            State::ToFrontier => {
                if self.goal == usize::MAX {
                    self.go(State::Select);
                    return;
                }
                match self.follow() {
                    Follow::Running => {}
                    Follow::Arrived => {
                        let (x, y) = centre(self.goal);
                        self.map.mark_disc(x, y, 0.3, SKIP);
                        self.go(State::Select);
                    }
                    Follow::Blocked => {
                        self.blocked();
                        self.go(State::Select);
                    }
                }
            }
            State::Home => self.drive_home(),
            State::HomeSearch => self.search_home(),
            State::Face => {
                let p = self.slam.pose;
                let want = if self.home_known {
                    let (x, y) = p.inverse(self.home.x, self.home.y);
                    atan2f(y, x)
                } else {
                    0.0
                };
                self.cmd_w = (want * 3.0).clamp(-1.0, 1.0);
                if fabsf(want) < 0.05 || in_state > 8_000_000 {
                    self.cmd_w = 0.0;
                    self.go(State::Approach);
                }
            }
            State::Approach => self.approach(),
            State::Docked => {
                if !self.flag(flag::DOCK_PRESENT) && in_state > 2_000_000 {
                    // slipped off the pads
                    self.go(State::Home);
                } else if self.resume_clean
                    && !self.finished
                    && self.volts > self.pack.charged_v
                    && in_state > 60_000_000
                {
                    (self.resume_clean, self.resumed, self.low_battery) = (false, true, false);
                    self.say("resume", self.volts);
                    self.undock();
                }
            }
            State::Lifted => self.lifted(),
            State::Relocalize => self.relocalising(in_state),
            State::Fault => self.safe_stop(),
        }
        // the map no longer explains what the lidar sees: moved without notice
        if self.state.driving() && self.slam.bad_scans > 14 && self.queue_len == 0 {
            self.say("pose_suspect", self.slam.quality);
            self.slam.bad_scans = 0;
            self.reloc_from = self.state;
            self.reloc_tries = 0;
            self.cmd_v = 0.0;
            self.cmd_w = 0.0;
            self.go(State::Relocalize);
        }
        if self.state.cleaning() {
            let p = self.slam.pose;
            self.map.mark_disc(p.x, p.y, self.clean_radius(), COVERED);
        }
        if self.cmd_v != 0.0 || self.cmd_w != 0.0 || self.state.driving() {
            if !matches!(self.state, State::Lifted | State::Relocalize) && (self.now / 1000) % 200 < 10 {
                self.stamp_body();
            }
        }
        self.health();
    }
}
