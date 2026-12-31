// SPDX-License-Identifier: Apache-2.0
//! Writes a recording while the run goes.

use super::*;
use crate::processor::allwinner_r16::AP_CLOCK;
use crate::slam::packet::SYNC;
use std::collections::VecDeque;
use std::io::Write;
use sweepersim_error::{Context, Error};
use sweepersim_s50_serial_link::{Decoder, Tlv7};

/// MCU ticks per AP tick (72 MHz against 24 MHz).
const RATIO: i128 = AP_CLOCK.tick(1) as i128;
/// Pose samples kept for interpolation.
const HISTORY: usize = 512;

// ── Recorder ────────────────────────────────────────────────────────

/// The two clocks of the board loop: AP tick and MCU tick of the same
/// instant (the first AP link), as the run's `CLOCK` line gives them.
#[derive(Clone, Copy, Debug)]
pub struct Epochs {
    pub ap: u64,
    pub mcu: u64,
}

impl Epochs {
    fn mcu_of(self, ap_tick: u64) -> i128 {
        i128::from(self.mcu) + RATIO * (i128::from(ap_tick) - i128::from(self.ap))
    }
    fn ap_of(self, mcu_tick: u64) -> i64 {
        let d = i128::from(mcu_tick) - i128::from(self.mcu);
        (i128::from(self.ap) + (d + d.signum() * RATIO / 2) / RATIO) as i64
    }
}

/// Counts of what was written, for the footer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    pub lds: u64,
    pub motion: u64,
    pub other: u64,
    pub truth: u64,
    /// Packets delivered after the newest pose seen (the pose is then the
    /// newest one, not an interpolation).
    pub pose_late: u64,
    /// Packets with no pose at all (no `T` line).
    pub pose_missing: u64,
}

pub struct Recorder<W: Write> {
    pub(super) out: W,
    packet: Vec<u8>,
    mcu: Decoder,
    /// MCU tick and axle pose `[x, y, yaw]` as the engine observed them.
    poses: VecDeque<(u64, [f64; 3])>,
    sample_ticks: VecDeque<[u64; 4]>,
    error: Option<std::io::Error>,
    pub counts: Counts,
}

impl<W: Write> Recorder<W> {
    pub fn new(mut out: W, header: &[Vec<(String, String)>]) -> Result<Self, Error> {
        out.write_all(format_header(header).as_bytes())
            .context("slam record")?;
        Ok(Self {
            out,
            packet: Vec::with_capacity(PACKET),
            mcu: Decoder::default(),
            poses: VecDeque::new(),
            sample_ticks: VecDeque::new(),
            error: None,
            counts: Counts::default(),
        })
    }

    fn line(&mut self, text: &str) {
        if self.error.is_none() {
            if let Err(e) = writeln!(self.out, "{text}") {
                self.error = Some(e);
            }
        }
    }

    /// The true axle pose the engine observed at MCU tick `mcu_tick`.
    pub fn pose(&mut self, mcu_tick: u64, pose: [f64; 3]) {
        if self.poses.len() == HISTORY {
            self.poses.pop_front();
        }
        self.poses.push_back((mcu_tick, pose));
    }

    /// MCU ticks of the four samples of a packet the board has just
    /// encoded, in the order the packets will be delivered.
    pub fn sample_ticks(&mut self, ticks: [u64; 4]) {
        self.sample_ticks.push_back(ticks);
    }

    /// The pose at `mcu_tick`: interpolated between the two observations
    /// around it, or the nearest one outside them. True when it was later
    /// than every observation.
    fn pose_at(&self, mcu_tick: i128) -> Option<([f64; 3], bool)> {
        let (&(t0, p0), &(t1, p1)) = (self.poses.front()?, self.poses.back()?);
        if mcu_tick <= i128::from(t0) {
            return Some((p0, false));
        }
        if mcu_tick >= i128::from(t1) {
            return Some((p1, mcu_tick > i128::from(t1)));
        }
        let at = self
            .poses
            .partition_point(|&(t, _)| i128::from(t) <= mcu_tick);
        let (ta, pa) = self.poses[at - 1];
        let (tb, pb) = self.poses[at];
        let f = (mcu_tick - i128::from(ta)) as f64 / (i128::from(tb) - i128::from(ta)) as f64;
        let turn = crate::derived::wrap(pb[2] - pa[2]);
        Some((
            [
                pa[0] + f * (pb[0] - pa[0]),
                pa[1] + f * (pb[1] - pa[1]),
                pa[2] + f * turn,
            ],
            false,
        ))
    }

    /// One byte went into the AP's LiDAR UART receive FIFO at AP `tick`.
    pub fn lds_byte(&mut self, tick: u64, byte: u8, clock: Epochs) {
        if self.packet.is_empty() && byte != SYNC {
            return;
        }
        self.packet.push(byte);
        if self.packet.len() < PACKET {
            return;
        }
        let raw: [u8; PACKET] = self.packet[..].try_into().expect("22 bytes");
        self.packet.clear();
        let sim = self
            .sample_ticks
            .pop_front()
            .map_or([0; 4], |t| t.map(|m| clock.ap_of(m)));
        let Ok(packet) = decode_packet(&raw, tick, sim) else {
            return;
        };
        self.line(&format_lds(&packet));
        self.counts.lds += 1;
        match self.pose_at(clock.mcu_of(tick)) {
            Some(([x_m, y_m, yaw_rad], late)) => {
                self.counts.pose_late += u64::from(late);
                self.line(&format_truth(&Truth {
                    tick,
                    x_m,
                    y_m,
                    yaw_rad,
                }));
                self.counts.truth += 1;
            }
            None => self.counts.pose_missing += 1,
        }
    }

    /// One byte went into the AP's MCU UART receive FIFO at AP `tick`.
    pub fn mcu_byte(&mut self, tick: u64, byte: u8) {
        let Some(frame) = self.mcu.push(byte) else {
            return;
        };
        if frame.is_special() {
            return;
        }
        for tlv in frame.tlvs() {
            match (tlv.kind, Tlv7::decode(tlv.value)) {
                (7, Some(r)) => {
                    let m = MotionReport {
                        tick,
                        accel: r.accel_xyz,
                        gyro: r.gyro_xyz,
                        quat_xyzw: r.quaternion_xyzw,
                        wheels: r.wheels,
                        filtered_mean_counts: r.filtered_mean_counts,
                        mcu_ms: r.mcu_ms,
                        unknown_52: r.unknown_52,
                    };
                    self.line(&format_motion(&m));
                    self.counts.motion += 1;
                }
                (kind, _) => {
                    let t = OtherTlv {
                        tick,
                        kind,
                        payload: tlv.value.to_vec(),
                    };
                    self.line(&format_tlv(&t));
                    self.counts.other += 1;
                }
            }
        }
    }

    /// Write the footer and flush. Reports the first write error, if any.
    pub fn finish(&mut self) -> Result<(), Error> {
        let c = self.counts;
        let footer = format!(
            "# end L={} M={} E={} T={} pose_late={} pose_missing={}",
            c.lds, c.motion, c.other, c.truth, c.pose_late, c.pose_missing
        );
        self.line(&footer);
        if let Some(e) = self.error.take() {
            return Err(e).context("slam record");
        }
        self.out.flush().context("slam record")
    }
}
