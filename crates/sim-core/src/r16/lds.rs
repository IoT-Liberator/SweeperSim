// SPDX-License-Identifier: Apache-2.0
//! The laser scanner as the board sees it: turntable and packet encoding.

use super::*;

/// Turntable speed the ray source in `lidar` sweeps at.
pub(super) const LDS_NOMINAL_RPM: f64 = 300.0;

// The motor constants are estimates, not measurements of the S50 part. They
// are chosen so that the kernel's regulator, which may hold PH0 high for 40 %
// to 99 % of the period, finds 300 rpm inside that range.
/// Share of the period PH0 must be high before the table turns at all.
pub(super) const LDS_STALL_DRIVE: f64 = 0.25;

/// Steady speed per unit of drive above the stall share: 300 rpm at 70 %.
pub(super) const LDS_RPM_PER_DRIVE: f64 = LDS_NOMINAL_RPM / (0.70 - LDS_STALL_DRIVE);

/// Time constant of the table and its belt, in seconds.
pub(super) const LDS_SPIN_SECONDS: f64 = 0.8;

/// Below this speed the scanner sends nothing.
pub(super) const LDS_DATA_RPM: f64 = 60.0;

/// Within this share of the nominal speed every slot of the sweep is sent.
pub(super) const LDS_LOCK: f64 = 0.02;

/// One LDS frame: four bearings of the slot the first ray falls in, stamped
/// with the turntable speed in 1/64 rpm.
pub(super) fn encode_lds(four: &[RaySample], rpm: f64) -> [u8; 22] {
    let slot = (four[0].bin / 4 % 90) as usize;
    let mut frame = [0u8; 22];
    frame[0] = 250;
    frame[1] = 160 + slot as u8;
    let speed = (rpm * 64.0).round().clamp(0.0, 65535.0) as u16;
    frame[2..4].copy_from_slice(&speed.to_le_bytes());
    for i in 0..4 {
        let bearing = (slot * 4 + i) as u64;
        let sample = four.iter().rev().find(|ray| ray.bin == bearing);
        let mm = sample.map_or(0.0, |ray| (ray.distance * 1000.0).round_ties_even());
        let (distance, strength) = if sample.is_some_and(|ray| ray.blocked) {
            // S50 cover: nominal invalid code 32, no warning and no strength.
            // The low bits never enter the world or SIL as a 32 mm target.
            (0x8000 | 32, 0)
        } else if mm > 0.0 && mm < 16384.0 {
            (mm as u16, 120u16)
        } else {
            (0x8000, 0)
        };
        let at = 4 + i * 4;
        frame[at..at + 2].copy_from_slice(&distance.to_le_bytes());
        frame[at + 2..at + 4].copy_from_slice(&strength.to_le_bytes());
    }
    let sum = frame[..20].chunks_exact(2).fold(0u32, |sum, word| {
        2 * sum + u32::from(u16::from_le_bytes([word[0], word[1]]))
    });
    let check = (((sum & 32767) + (sum >> 15)) & 32767) as u16;
    frame[20..].copy_from_slice(&check.to_le_bytes());
    frame
}

/// The scanner's turntable. Linux drives its motor through PWM0 on PH0 and
/// regulates it from the speed stamped into every frame, so the stamp has to
/// follow the drive or the regulator never settles.
pub(crate) struct Spindle {
    pub(crate) rpm: f64,
    /// PH0 carried the PWM signal at the last update.
    pub(crate) driven: bool,
    pub(super) drive: f64,
    /// Frame slots (4 degrees) turned since the last frame went out.
    pub(super) turned: f64,
    pub(super) at: u64,
}

impl Spindle {
    pub(crate) fn new() -> Self {
        Self { rpm: 0.0, driven: false, drive: 0.0, turned: 0.0, at: 0 }
    }

    /// Moves the table to `now`. The drive seen at the last update held until
    /// now; `drive`, the share of the period PH0 is high, holds from here on.
    pub(crate) fn advance(&mut self, now: u64, drive: Option<f64>) {
        let elapsed = now.saturating_sub(self.at) as f64 / HZ as f64;
        let goal = (self.drive - LDS_STALL_DRIVE).max(0.0) * LDS_RPM_PER_DRIVE;
        self.rpm = goal + (self.rpm - goal) * (-elapsed / LDS_SPIN_SECONDS).exp();
        if goal == 0.0 && self.rpm < 1.0 {
            self.rpm = 0.0;
        }
        self.at = now;
        self.driven = drive.is_some();
        self.drive = drive.unwrap_or(0.0);
    }

    pub(super) fn scanning(&self) -> bool {
        self.rpm >= LDS_DATA_RPM
    }

    /// One slot of the reference sweep went by. True when the table reached
    /// its next frame in that time; a slower table sends fewer frames. Only
    /// for a ray source that always sweeps at the nominal rate, that is, one
    /// that was never given the table (see `Scene::tabled`).
    pub(super) fn frame_due(&mut self) -> bool {
        let share = self.rpm / LDS_NOMINAL_RPM;
        if (share - 1.0).abs() <= LDS_LOCK {
            self.turned = 0.0;
            return true;
        }
        self.turned += share;
        if self.turned < 1.0 {
            return false;
        }
        // The ray source cannot supply more than its own sweep.
        self.turned = (self.turned - 1.0).min(1.0);
        true
    }
}

/// The scanner as the AP and the observer see it.
pub(super) struct Scene {
    pub(super) spindle: Spindle,
    /// The sweep reached a slot boundary since the table came up to speed.
    pub(super) aligned: bool,
    /// The ray source was given the table (`table`): its rays already arrive
    /// at the table's speed, so every complete slot is a frame and
    /// `Spindle::frame_due` must not thin them a second time.
    pub(super) tabled: bool,
    /// The log has the scanner's state; the first line says that it stands.
    pub(super) told: bool,
    pub(super) next_speed: u64,
    /// Rays not yet grouped into a frame.
    pub(super) rays: Vec<RaySample>,
    /// Encoded frames waiting for room in the UART1 receive FIFO.
    pub(super) frames: VecDeque<u8>,
    /// Newest ray per bearing since the last observer update.
    pub(super) scan: BTreeMap<u64, RaySample>,
    pub(super) next_scan: u64,
    pub(super) next_pose: u64,
    pub(super) pose_rays: u64,
    pub(super) sent: u64,
    pub(super) skipped: u64,
    /// Keep the MCU ticks of the rays of every frame sent (slam recording).
    pub(super) keep_ticks: bool,
    pub(super) sent_ticks: Vec<[u64; 4]>,
}

impl Scene {
    pub(super) fn new() -> Self {
        Self {
            spindle: Spindle::new(),
            aligned: false,
            tabled: false,
            told: false,
            next_speed: 0,
            rays: Vec::new(),
            frames: VecDeque::new(),
            scan: BTreeMap::new(),
            next_scan: SCAN_PERIOD,
            next_pose: POSE_PERIOD,
            pose_rays: 0,
            sent: 0,
            skipped: 0,
            keep_ticks: false,
            sent_ticks: Vec::new(),
        }
    }

    /// The turntable as of the last `spin`, as handed to the ray source.
    pub(super) fn table(&mut self) -> Table {
        self.tabled = true;
        Table { driven: self.spindle.driven, rpm: self.spindle.rpm }
    }

    /// Moves the turntable to `now` and words what changed, for the log.
    pub(super) fn spin(&mut self, now: u64, drive: Option<f64>) -> Vec<String> {
        let (driven, scanning) = (self.spindle.driven, self.spindle.scanning());
        self.spindle.advance(now, drive);
        let at = now as f64 / HZ as f64;
        let rpm = self.spindle.rpm;
        let mut lines = Vec::new();
        if !self.told {
            self.told = true;
            if !self.spindle.scanning() {
                lines.push(format!("LDS_DATA off t={at:.3} rpm={rpm:.1}"));
            }
        }
        if self.spindle.driven != driven {
            lines.push(if driven {
                format!("LDS_MOTOR off t={at:.3} rpm={rpm:.1}")
            } else {
                format!("LDS_MOTOR on t={at:.3} drive={:.3}", self.spindle.drive)
            });
        }
        if self.spindle.scanning() != scanning {
            let state = if scanning { "off" } else { "on" };
            lines.push(format!("LDS_DATA {state} t={at:.3} rpm={rpm:.1}"));
            self.next_speed = now;
        }
        if self.spindle.scanning() && now >= self.next_speed {
            self.next_speed = (now / HZ + 1) * HZ;
            lines.push(format!(
                "LDS_SPEED t={at:.3} rpm={rpm:.2} drive={:.4} sent={} skipped={}",
                self.spindle.drive, self.sent, self.skipped
            ));
        }
        lines
    }

    pub(super) fn ingest(&mut self, rays: &[RaySample], receiving: bool) {
        if !self.spindle.scanning() {
            // The laser sweeps nothing: no frames, and no rays for the observer.
            self.rays.clear();
            self.aligned = false;
            return;
        }
        for &ray in rays {
            self.pose_rays += 1;
            // A sweep that comes up mid-slot starts its frames at the next slot.
            self.aligned |= ray.bin % 4 == 0;
            if self.aligned {
                self.rays.push(ray);
            }
            if ray.bin < 360 {
                let newest = self.scan.entry(ray.bin).or_insert(ray);
                if ray.tick >= newest.tick {
                    *newest = ray;
                }
            }
        }
        let rpm = self.spindle.rpm;
        let mut groups = self.rays.chunks_exact(4);
        for four in &mut groups {
            if (self.tabled || self.spindle.frame_due()) && receiving {
                self.frames.extend(encode_lds(four, rpm));
                if self.keep_ticks {
                    self.sent_ticks.push(std::array::from_fn(|i| four[i].tick));
                }
                self.sent += 1;
            } else {
                self.skipped += 1;
            }
        }
        let rest = groups.remainder().to_vec();
        self.rays = rest;
    }

    /// Observer rays in acquisition order, including across the wrap.
    pub(super) fn take_scan(&mut self) -> String {
        let mut rays: Vec<&RaySample> = self.scan.values().collect();
        rays.sort_by_key(|ray| ray.tick);
        let mut text = String::from("SCAN_RAYS [");
        for (i, ray) in rays.iter().enumerate() {
            if i != 0 {
                text.push(',');
            }
            let _ = write!(
                text,
                "[{},{},{:.8},{:.8},{:.8},{:.8},{}]",
                ray.tick, ray.bin, ray.origin[0], ray.origin[1], ray.end[0], ray.end[1],
                ray.distance
            );
        }
        text.push(']');
        self.scan.clear();
        text
    }
}
