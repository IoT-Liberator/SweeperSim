// SPDX-License-Identifier: Apache-2.0
//! The simulated wire between the two libraries of a session in link mode:
//! serial transmission time, latency, seeded jitter and injected faults, all
//! in simulator ticks. Nothing here reads a clock or draws an unseeded
//! value.
use sweepersim_sil::v2::{Frame, Input, IN_FLIGHT_MAX};
use std::collections::VecDeque;
use crate::tick;

/// Start, 8 data and stop bit, the 8N1 serial character.
const BITS_PER_BYTE: u64 = 10;
/// A delay or reorder fault without `delay_ms` holds a frame this long.
pub const DEFAULT_DELAY_MS: f64 = 10.0;
/// Direction names, indexed by direction: 0 AP to MCU, 1 MCU to AP.
pub const DIRECTIONS: [&str; 2] = ["ap_to_mcu", "mcu_to_ap"];
/// Fault names, indexed by [`LinkFaultKind`].
pub const FAULTS: [&str; 6] = ["drop", "duplicate", "reorder", "corrupt", "delay", "silence"];
pub const STATS: [&str; 12] = [
    "sent", "payload_bytes", "delivered", "dropped", "silenced", "corrupted", "duplicated", "reordered", "delayed",
    "overflow", "latency_max_us", "missed",
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LinkFaultKind {
    Drop,
    Duplicate,
    Reorder,
    Corrupt,
    Delay,
    Silence,
}

impl LinkFaultKind {
    pub const ALL: [Self; 6] = [Self::Drop, Self::Duplicate, Self::Reorder, Self::Corrupt, Self::Delay, Self::Silence];
    pub fn parse(name: &str) -> Option<Self> {
        FAULTS.iter().position(|f| *f == name).map(|i| Self::ALL[i])
    }
}

/// A fault declared with the link: it applies to frames sent in
/// `[from_ms, to_ms)`, each with `probability`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LinkFaultRule {
    pub kind: LinkFaultKind,
    /// 0 AP to MCU, 1 MCU to AP, none both.
    pub direction: Option<usize>,
    pub probability: f64,
    pub from_ms: u64,
    pub to_ms: Option<u64>,
    /// Hold time of `delay` and `reorder`.
    pub delay_ms: f64,
}

impl LinkFaultRule {
    pub fn new(kind: LinkFaultKind) -> Self {
        Self { kind, direction: None, probability: 1.0, from_ms: 0, to_ms: None, delay_ms: DEFAULT_DELAY_MS }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct LinkConfig {
    pub baud: u32,
    /// Added after the last byte leaves the sender.
    pub latency_us: u64,
    /// Extra latency drawn uniformly from 0..=jitter_us per frame.
    pub jitter_us: u64,
    pub seed: u64,
    pub faults: Vec<LinkFaultRule>,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self { baud: 115_200, latency_us: 0, jitter_us: 0, seed: 0, faults: Vec::new() }
    }
}

impl LinkConfig {
    pub fn check(&self) -> Result<(), String> {
        if !(1_200..=10_000_000).contains(&self.baud) {
            return Err("link baud must be 1200..10000000".into());
        }
        if self.latency_us > 1_000_000 || self.jitter_us > 1_000_000 {
            return Err("link latency and jitter are at most 1 s".into());
        }
        if self.faults.len() > 64 {
            return Err("a link takes at most 64 fault rules".into());
        }
        for f in &self.faults {
            if !(0.0..=1.0).contains(&f.probability) || !(0.0..=60_000.0).contains(&f.delay_ms) {
                return Err("a link fault needs probability 0..1 and delay_ms 0..60000".into());
            }
        }
        Ok(())
    }
}

struct Queued {
    arrival: u64,
    order: u64,
    frame: Frame,
}

#[derive(Default)]
struct Lane {
    queue: VecDeque<Queued>,
    busy_until: u64,
    /// Latest arrival of a frame that kept its place.
    floor: u64,
    seq: u32,
    random: u64,
    order: u64,
    stats: [u64; STATS.len()],
}

pub struct Link {
    config: LinkConfig,
    lanes: [Lane; 2],
    /// Faults switched on while the session runs: probability and hold.
    live: [[Option<(f64, f64)>; 6]; 2],
    /// One JSON line per frame sent, taken by the session.
    log: Vec<String>,
}

fn splitmix(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9e37_79b9_7f4a_7c15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    z ^ (z >> 31)
}

fn chance(draw: u64, probability: f64) -> bool {
    ((draw >> 11) as f64) < probability * (1u64 << 53) as f64
}

fn ns(tick: u64) -> u64 {
    tick::ns(tick)
}

impl Link {
    pub fn new(config: LinkConfig) -> Self {
        let lane = |i: u64| {
            let mut state = config.seed ^ (i + 1).wrapping_mul(0xd1b5_4a32_d192_ed03);
            splitmix(&mut state);
            Lane { random: state, ..Lane::default() }
        };
        let lanes = [lane(0), lane(1)];
        Self { config, lanes, live: Default::default(), log: Vec::new() }
    }

    /// Switch a fault of one direction on or off from now on.
    pub fn disturb(&mut self, direction: usize, kind: LinkFaultKind, on: Option<(f64, f64)>) {
        self.live[direction][kind as usize] = on;
    }

    /// Probability and hold time of a fault for a frame sent at `tick`.
    fn fault(&self, direction: usize, kind: LinkFaultKind, tick: u64) -> (f64, f64) {
        let mut found = self.live[direction][kind as usize].unwrap_or((0.0, 0.0));
        let ms = tick / (tick::PER_SECOND / 1000);
        for rule in &self.config.faults {
            if rule.kind == kind
                && rule.direction.is_none_or(|d| d == direction)
                && ms >= rule.from_ms
                && rule.to_ms.is_none_or(|to| ms < to)
            {
                found = (found.0.max(rule.probability), found.1.max(rule.delay_ms));
            }
        }
        found
    }

    /// What the receiver of `direction` is given at `tick`, with the number
    /// of frames the receiver's own direction can still take.
    pub fn receive(&mut self, direction: usize, tick: u64, into: &mut Input) {
        let back = 1 - direction;
        into.tx_free = IN_FLIGHT_MAX.saturating_sub(self.lanes[back].queue.len()) as u32;
        let lane = &mut self.lanes[direction];
        while (into.rx_count as usize) < into.rx.len() && lane.queue.front().is_some_and(|q| q.arrival <= tick) {
            let q = lane.queue.pop_front().expect("peeked");
            into.rx[into.rx_count as usize] = q.frame;
            into.rx_count += 1;
            lane.stats[2] += 1;
            let latency = ns(q.arrival - q.frame.sent_tick) / 1000;
            lane.stats[10] = lane.stats[10].max(latency);
        }
        into.rx_waiting = lane.queue.iter().take_while(|q| q.arrival <= tick).count() as u32;
    }

    /// Nobody is there to take what has arrived: it is lost.
    pub fn miss(&mut self, direction: usize, tick: u64) {
        let lane = &mut self.lanes[direction];
        while lane.queue.front().is_some_and(|q| q.arrival <= tick) {
            lane.queue.pop_front();
            lane.stats[11] += 1;
        }
    }

    /// Put the frames a sender handed over at `tick` on the wire.
    pub fn send(&mut self, direction: usize, tick: u64, frames: &[Frame]) {
        for frame in frames {
            self.one(direction, tick, frame.seq, &frame.data[..usize::from(frame.len)]);
        }
    }

    fn one(&mut self, direction: usize, tick: u64, sender_seq: u32, payload: &[u8]) {
        use LinkFaultKind::*;
        let faults = LinkFaultKind::ALL.map(|kind| self.fault(direction, kind, tick));
        let latency = self.config.latency_us * (tick::PER_SECOND / 1_000_000);
        let jitter = self.config.jitter_us * (tick::PER_SECOND / 1_000_000);
        let wire = (payload.len().max(1) as u64 * BITS_PER_BYTE * tick::PER_SECOND).div_ceil(u64::from(self.config.baud));
        let lane = &mut self.lanes[direction];
        lane.seq = lane.seq.wrapping_add(1);
        lane.stats[0] += 1;
        lane.stats[1] += payload.len() as u64;
        // A fixed number of draws per frame, so that switching one fault on
        // does not change what happens to the others.
        let draws: [u64; 8] = std::array::from_fn(|_| splitmix(&mut lane.random));
        let fires = |kind: LinkFaultKind| chance(draws[1 + kind as usize], faults[kind as usize].0);
        let hold = |kind: LinkFaultKind| (faults[kind as usize].1 * (tick::PER_SECOND / 1000) as f64).round() as u64;
        let mut frame = Frame { seq: sender_seq, len: payload.len() as u16, sent_tick: tick, ..Frame::default() };
        frame.data[..payload.len()].copy_from_slice(payload);
        let (mut outcome, mut arrival) = ("queued", None);
        let (mut corrupted, mut duplicated, mut reordered, mut delayed) = (false, false, false, false);
        if lane.queue.len() >= IN_FLIGHT_MAX {
            outcome = "overflow";
            lane.stats[9] += 1;
        } else {
            let start = lane.busy_until.max(tick);
            lane.busy_until = start + wire;
            let mut at = lane.busy_until + latency + if jitter == 0 { 0 } else { draws[0] % (jitter + 1) };
            if fires(Silence) {
                outcome = "silenced";
                lane.stats[4] += 1;
            } else if fires(Drop) {
                outcome = "dropped";
                lane.stats[3] += 1;
            } else {
                if fires(Delay) {
                    at += hold(Delay);
                    delayed = true;
                    lane.stats[8] += 1;
                }
                if fires(Reorder) {
                    // Held back without holding the frames behind it.
                    at = at.max(lane.floor) + hold(Reorder);
                    reordered = true;
                    lane.stats[7] += 1;
                } else {
                    // A serial line never reorders by itself.
                    at = at.max(lane.floor);
                    lane.floor = at;
                }
                if fires(Corrupt) && !payload.is_empty() {
                    let bit = draws[7] % (payload.len() as u64 * 8);
                    frame.data[(bit / 8) as usize] ^= 1 << (bit % 8);
                    corrupted = true;
                    lane.stats[5] += 1;
                }
                arrival = Some(at);
                let copies = if fires(Duplicate) && lane.queue.len() + 2 <= IN_FLIGHT_MAX {
                    duplicated = true;
                    lane.stats[6] += 1;
                    2
                } else {
                    1
                };
                for copy in 0..copies {
                    let at = at + copy * wire;
                    lane.order += 1;
                    let queued = Queued { arrival: at, order: lane.order, frame };
                    let index = lane.queue.partition_point(|q| (q.arrival, q.order) <= (at, lane.order));
                    lane.queue.insert(index, queued);
                }
            }
        }
        use std::fmt::Write as _;
        let shown: String = payload.iter().take(32).fold(String::new(), |mut s, b| {
            let _ = write!(s, "{b:02x}");
            s
        });
        self.log.push(format!(
            "{{\"dir\":\"{}\",\"seq\":{sender_seq},\"n\":{},\"len\":{},\"sent_ns\":{},\"arrive_ns\":{},\"outcome\":\"{outcome}\",\"corrupted\":{corrupted},\"duplicated\":{duplicated},\"reordered\":{reordered},\"delayed\":{delayed},\"payload_hex\":\"{shown}\"}}",
            DIRECTIONS[direction],
            lane.seq,
            payload.len(),
            ns(tick),
            arrival.map_or_else(|| "null".into(), |a| ns(a).to_string()),
        ));
    }

    pub fn take_log(&mut self) -> Vec<String> {
        std::mem::take(&mut self.log)
    }

    /// Every counter as `link.<direction>.<name>`.
    pub fn stats(&self) -> impl Iterator<Item = (String, u64)> + '_ {
        self.lanes.iter().enumerate().flat_map(|(d, lane)| {
            STATS.iter().zip(lane.stats).map(move |(name, value)| (format!("link.{}.{name}", DIRECTIONS[d]), value))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn send(link: &mut Link, tick: u64, bytes: &[u8]) {
        let mut frame = Frame { seq: 7, len: bytes.len() as u16, ..Frame::default() };
        frame.data[..bytes.len()].copy_from_slice(bytes);
        link.send(0, tick, &[frame]);
    }

    /// (step tick, the frame's first byte) of everything received.
    fn arrivals(link: &mut Link, to_tick: u64) -> Vec<(u64, u8)> {
        let mut got = Vec::new();
        for tick in (0..=to_tick).step_by(72_000) {
            let mut input = Input::default();
            link.receive(0, tick, &mut input);
            got.extend(input.rx[..input.rx_count as usize].iter().map(|f| (tick, f.data[0])));
        }
        got
    }

    #[test]
    fn wire_time_latency_and_queueing_are_exact_in_board_ticks() {
        let mut link = Link::new(LinkConfig { baud: 115_200, latency_us: 2_000, ..LinkConfig::default() });
        // 16 bytes are 160 bits: 100000 ticks at 115200 baud; latency 144000.
        // Arrivals at 244000 and 344000: handed over at the next step.
        send(&mut link, 0, &[1; 16]);
        send(&mut link, 0, &[2; 16]);
        assert_eq!(arrivals(&mut link, 720_000), [(288_000, 1), (360_000, 2)]);
        let stats: std::collections::BTreeMap<_, _> = link.stats().collect();
        assert_eq!(stats["link.ap_to_mcu.latency_max_us"], 4_777);
    }

    #[test]
    fn jitter_keeps_order_and_reorder_breaks_it() {
        let config = LinkConfig { baud: 1_000_000, jitter_us: 20_000, seed: 9, ..LinkConfig::default() };
        let mut link = Link::new(config.clone());
        for i in 0..40 {
            send(&mut link, i * 72_000, &[i as u8]);
        }
        let order: Vec<u8> = arrivals(&mut link, 72_000 * 200).iter().map(|a| a.1).collect();
        assert_eq!(order, (0..40).collect::<Vec<_>>());
        let mut rule = LinkFaultRule::new(LinkFaultKind::Reorder);
        rule.to_ms = Some(1);
        let mut link = Link::new(LinkConfig { faults: vec![rule], jitter_us: 0, ..config });
        for i in 0..5 {
            send(&mut link, i * 72_000, &[i as u8]);
        }
        let order: Vec<u8> = arrivals(&mut link, 72_000 * 40).iter().map(|a| a.1).collect();
        assert_eq!(order, [1, 2, 3, 4, 0]);
    }

    #[test]
    fn a_full_wire_refuses_frames_and_a_silent_receiver_loses_them() {
        let mut link = Link::new(LinkConfig { baud: 1_200, ..LinkConfig::default() });
        for _ in 0..70 {
            send(&mut link, 0, &[0; 240]);
        }
        let stats: std::collections::BTreeMap<_, _> = link.stats().collect();
        assert_eq!((stats["link.ap_to_mcu.sent"], stats["link.ap_to_mcu.overflow"]), (70, 6));
        let mut input = Input::default();
        // The sender's own side reports the room of its direction.
        link.receive(1, 72_000, &mut input);
        assert_eq!(input.tx_free, 0);
        link.miss(0, u64::MAX);
        let stats: std::collections::BTreeMap<_, _> = link.stats().collect();
        assert_eq!(stats["link.ap_to_mcu.missed"], 64);
    }
}
