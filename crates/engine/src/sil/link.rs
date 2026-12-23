// SPDX-License-Identifier: Apache-2.0
//! The simulated wire between the two libraries of a session: what one of them
//! sends at once travels as one burst, with
//! serial transmission time, latency, seeded jitter and injected faults, all
//! in 72 MHz board ticks. Nothing here reads a clock or draws an unseeded
//! value.
use sweepersim_sil::v2::{Frame, Input, IN_FLIGHT_MAX};
use std::collections::VecDeque;

const HZ: u64 = 72_000_000;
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
    /// When the first byte of a burst leaves towards the receiver; ports only.
    start: u64,
    /// When the last byte has arrived.
    arrival: u64,
    order: u64,
    /// The sender's number of a frame.
    seq: u32,
    sent: u64,
    data: Vec<u8>,
    /// Bytes the receiver already has.
    taken: usize,
    /// Some of it arrived while nobody was there.
    lost: bool,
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

/// The time `bytes` take on the wire.
fn wire_ticks(bytes: usize, baud: u64) -> u64 {
    (bytes.max(1) as u64 * BITS_PER_BYTE * HZ).div_ceil(baud)
}

impl Lane {
    /// Takes the first transmission, which has arrived.
    fn arrived(&mut self) -> Queued {
        let q = self.queue.pop_front().expect("the caller looked");
        self.stats[if q.lost { 11 } else { 2 }] += 1;
        self.stats[10] = self.stats[10].max(ns(q.arrival - q.sent) / 1000);
        q
    }

    /// Queues a burst on a serial line: it takes the line after what began
    /// before it, and what has not begun waits for it. So bursts never mix and
    /// bytes never come faster than the line carries them.
    fn serialise(&mut self, mut burst: Queued) {
        let wire = burst.arrival - burst.start;
        let index = self.queue.partition_point(|q| q.start <= burst.start);
        if let Some(before) = index.checked_sub(1).map(|i| &self.queue[i]) {
            burst.start = burst.start.max(before.arrival);
        }
        burst.arrival = burst.start + wire;
        let mut free = burst.arrival;
        self.queue.insert(index, burst);
        for later in self.queue.iter_mut().skip(index + 1) {
            if later.start >= free {
                break;
            }
            later.arrival += free - later.start;
            later.start = free;
            free = later.arrival;
        }
    }
}

/// Nanoseconds of a 72 MHz board tick.
pub(crate) fn ns(tick: u64) -> u64 {
    (u128::from(tick) * 125 / 9) as u64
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
        let ms = tick / (HZ / 1000);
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
            let q = lane.arrived();
            let frame = &mut into.rx[into.rx_count as usize];
            *frame = Frame { seq: q.seq, len: q.data.len() as u16, sent_tick: q.sent, ..Frame::default() };
            frame.data[..q.data.len()].copy_from_slice(&q.data);
            into.rx_count += 1;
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

    /// The bytes of `direction` that have arrived by `tick`, one burst after
    /// the other, each byte at its own instant.
    pub fn receive_bytes(&mut self, direction: usize, tick: u64) -> Vec<u8> {
        self.take(direction, tick, false)
    }

    fn take(&mut self, direction: usize, tick: u64, lost: bool) -> Vec<u8> {
        let baud = u64::from(self.config.baud);
        let lane = &mut self.lanes[direction];
        let mut bytes = Vec::new();
        while let Some(q) = lane.queue.front_mut() {
            let here = (u128::from(tick.saturating_sub(q.start)) * u128::from(baud) / u128::from(BITS_PER_BYTE * HZ)) as usize;
            let here = if q.arrival <= tick { q.data.len() } else { here.min(q.data.len() - 1) };
            bytes.extend_from_slice(&q.data[q.taken..here.max(q.taken)]);
            q.lost |= lost && here > q.taken;
            q.taken = here.max(q.taken);
            if here < q.data.len() {
                break;
            }
            lane.arrived();
        }
        bytes
    }

    /// Nobody is there to take the bytes that have arrived: they are lost.
    pub fn miss_bytes(&mut self, direction: usize, tick: u64) {
        self.take(direction, tick, true);
    }

    /// Bytes of `direction` that have been sent and not yet taken.
    pub fn on_the_way(&self, direction: usize) -> usize {
        self.lanes[direction].queue.iter().map(|q| q.data.len() - q.taken).sum()
    }

    /// Put the frames a sender handed over at `tick` on the wire.
    pub fn send(&mut self, direction: usize, tick: u64, frames: &[Frame]) {
        for frame in frames {
            self.one(direction, tick, frame.seq, &frame.data[..usize::from(frame.len)], IN_FLIGHT_MAX);
        }
    }

    /// Put one burst on the wire. The sender keeps to the room there is.
    pub fn send_bytes(&mut self, direction: usize, tick: u64, bytes: &[u8]) {
        if !bytes.is_empty() {
            let number = self.lanes[direction].seq.wrapping_add(1);
            self.one(direction, tick, number, bytes, usize::MAX);
        }
    }

    /// `most` is the number of transmissions the wire holds.
    fn one(&mut self, direction: usize, tick: u64, sender_seq: u32, payload: &[u8], most: usize) {
        use LinkFaultKind::*;
        let faults = LinkFaultKind::ALL.map(|kind| self.fault(direction, kind, tick));
        let latency = self.config.latency_us * (HZ / 1_000_000);
        let jitter = self.config.jitter_us * (HZ / 1_000_000);
        let wire = wire_ticks(payload.len(), u64::from(self.config.baud));
        let lane = &mut self.lanes[direction];
        lane.seq = lane.seq.wrapping_add(1);
        lane.stats[0] += 1;
        lane.stats[1] += payload.len() as u64;
        // A fixed number of draws per frame, so that switching one fault on
        // does not change what happens to the others.
        let draws: [u64; 8] = std::array::from_fn(|_| splitmix(&mut lane.random));
        let fires = |kind: LinkFaultKind| chance(draws[1 + kind as usize], faults[kind as usize].0);
        let hold = |kind: LinkFaultKind| (faults[kind as usize].1 * (HZ / 1000) as f64).round() as u64;
        let mut data = payload.to_vec();
        let (mut outcome, mut arrival) = ("queued", None);
        let (mut corrupted, mut duplicated, mut reordered, mut delayed) = (false, false, false, false);
        if lane.queue.len() >= most {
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
                    data[(bit / 8) as usize] ^= 1 << (bit % 8);
                    corrupted = true;
                    lane.stats[5] += 1;
                }
                arrival = Some(at);
                let copies = if fires(Duplicate) && lane.queue.len().saturating_add(2) <= most {
                    duplicated = true;
                    lane.stats[6] += 1;
                    2
                } else {
                    1
                };
                for copy in 0..copies {
                    let at = at + copy * wire;
                    lane.order += 1;
                    let queued = Queued {
                        start: at - wire,
                        arrival: at,
                        order: lane.order,
                        seq: sender_seq,
                        sent: tick,
                        data: data.clone(),
                        taken: 0,
                        lost: false,
                    };
                    if most == usize::MAX {
                        lane.serialise(queued);
                    } else {
                        // Frames arrive whole, so only their order counts.
                        let index = lane.queue.partition_point(|q| (q.arrival, q.order) <= (at, lane.order));
                        lane.queue.insert(index, queued);
                    }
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
#[cfg(test)]
mod port_tests {
    use super::*;

    const STEP: u64 = HZ / 1000;

    fn link(baud: u32, faults: Vec<LinkFaultRule>) -> Link {
        Link::new(LinkConfig { baud, faults, ..LinkConfig::default() })
    }

    /// (step, bytes) of every step that brought something.
    fn arrivals(link: &mut Link, steps: u64) -> Vec<(u64, Vec<u8>)> {
        (0..steps)
            .filter_map(|step| Some((step, link.receive_bytes(0, step * STEP))).filter(|a| !a.1.is_empty()))
            .collect()
    }

    fn all(link: &mut Link, steps: u64) -> Vec<u8> {
        arrivals(link, steps).into_iter().flat_map(|a| a.1).collect()
    }

    #[test]
    fn bytes_arrive_as_on_a_serial_line() {
        let mut link = link(115_200, Vec::new());
        let burst: Vec<u8> = (0..300).map(|i| i as u8).collect();
        link.send_bytes(0, 0, &burst);
        assert_eq!(link.on_the_way(0), 300);
        let got = arrivals(&mut link, 40);
        // 11 or 12 bytes a step, the last in the 27th.
        assert_eq!((got.len(), got[0].0, got.last().unwrap().0), (27, 1, 27));
        assert!(got.iter().all(|(_, bytes)| bytes.len() <= 12));
        assert_eq!(got.into_iter().flat_map(|a| a.1).collect::<Vec<_>>(), burst);
        assert_eq!(link.on_the_way(0), 0);
    }

    #[test]
    fn a_fault_takes_a_whole_burst_and_bursts_never_mix() {
        use LinkFaultKind::*;
        let through = |kind| {
            let mut rule = LinkFaultRule::new(kind);
            rule.to_ms = Some(1);
            rule.delay_ms = 20.0;
            let mut link = link(115_200, vec![rule]);
            link.send_bytes(0, 0, &[1; 30]);
            link.send_bytes(0, STEP, &[2; 30]);
            all(&mut link, 100)
        };
        let (one, two) = (vec![1; 30], vec![2; 30]);
        let both = [one.clone(), two.clone()].concat();
        assert_eq!(through(Drop), two);
        assert_eq!(through(Silence), two);
        assert_eq!(through(Duplicate), [one.clone(), both.clone()].concat());
        assert_eq!(through(Delay), both);
        assert_eq!(through(Reorder), [two, one].concat());
        let corrupt = through(Corrupt);
        assert_eq!(corrupt.iter().zip(&both).map(|(a, b)| (a ^ b).count_ones()).sum::<u32>(), 1);
    }

    #[test]
    fn a_receiver_that_is_not_there_loses_what_arrived() {
        let mut link = link(115_200, Vec::new());
        link.send_bytes(0, 0, &[1; 30]);
        // Two steps of bytes are gone; the rest is still coming.
        link.miss_bytes(0, 2 * STEP);
        assert_eq!(all(&mut link, 10).len(), 30 - 23);
    }
}

#[cfg(test)]
mod serial_tests {
    use super::*;

    /// A second burst at any instant, held, copied or neither: the receiver
    /// gets whole bursts, never faster than the line carries them.
    #[test]
    fn bursts_never_mix_and_never_outrun_the_line() {
        use LinkFaultKind::*;
        for kind in [Reorder, Duplicate, Delay] {
            for second in 1..=60 {
                let mut rule = LinkFaultRule::new(kind);
                rule.to_ms = Some(1);
                rule.delay_ms = 20.0;
                let mut link = Link::new(LinkConfig { faults: vec![rule], ..LinkConfig::default() });
                let mut got = Vec::new();
                for step in 0..200 {
                    if step == 0 {
                        link.send_bytes(0, 0, &[1; 300]);
                    } else if step == second {
                        link.send_bytes(0, step * (HZ / 1000), &[2; 20]);
                    }
                    let bytes = link.receive_bytes(0, step * (HZ / 1000));
                    assert!(bytes.len() <= 12, "{kind:?}, second at {second}: {} bytes at {step}", bytes.len());
                    got.extend(bytes);
                }
                for run in got.chunk_by(|a, b| a == b) {
                    let whole = if run[0] == 1 { 300 } else { 20 };
                    assert_eq!(run.len() % whole, 0, "{kind:?}, second at {second}");
                }
                let copies = if kind == Duplicate { 2 } else { 1 };
                assert_eq!(got.len(), 300 * copies + 20, "{kind:?}, second at {second}");
            }
        }
    }

    #[test]
    fn a_burst_nobody_takes_is_missed_once_and_not_delivered() {
        let mut link = Link::new(LinkConfig::default());
        link.send_bytes(0, 0, &[1; 30]);
        for step in 1..5 {
            link.miss_bytes(0, step * (HZ / 1000));
        }
        let stats: std::collections::BTreeMap<_, _> = link.stats().collect();
        assert_eq!((stats["link.ap_to_mcu.delivered"], stats["link.ap_to_mcu.missed"]), (0, 1));
    }
}
