// SPDX-License-Identifier: Apache-2.0
//! The duty a physics span is driven with: the time-weighted mean of what drove
//! the wheels over the span before it.

/// Time-weighted mean of the sampled drive duty over the physics span that
/// ends at each boundary. The drive outputs cannot report a change, so the
/// caller samples them at every point where it stops and each sample holds
/// until the next: a change is placed at the sample that first shows it. A
/// chip's bench stops at most 128 ticks apart, [`super::World::tick`]'s caller once a
/// millisecond. The duty is signed per
/// wheel, and a bridge that is off, braked or coasting reads as zero, so the
/// mean is the signed mean of those numbers.
#[derive(Debug, Default)]
pub struct DutyMean {
    /// Start of the window being accumulated: the last boundary. None until
    /// the first boundary, and after a restart of the board.
    since: Option<u64>,
    held: [f64; 2],
    held_at: u64,
    /// The duty the window started with, and whether it never left it.
    base: [f64; 2],
    uniform: bool,
    /// Sum of duty × ticks over the closed part of the window.
    acc: [f64; 2],
    changes: u32,
}

/// What a closed window held.
#[derive(Debug, PartialEq)]
pub struct Window {
    /// The mean duty over the window. None when there was no window: the
    /// first boundary.
    pub mean: Option<[f64; 2]>,
    /// How many sampled changes of the duty fell inside the window.
    pub changes: u32,
}

impl DutyMean {
    /// Close the segment the held duty has run since `held_at`.
    fn close(&mut self, now: u64) {
        if now > self.held_at {
            let ticks = (now - self.held_at) as f64;
            for (acc, held) in self.acc.iter_mut().zip(self.held) {
                *acc += held * ticks;
            }
            if self.held != self.base {
                self.uniform = false;
            }
        }
        self.held_at = now;
    }

    /// The duty `duty` as the bench saw it at tick `now`. A sample equal to
    /// the held duty adds nothing, so a constant stretch is one product.
    pub fn sample(&mut self, now: u64, duty: [f64; 2]) {
        if duty != self.held {
            if self.since.is_some() {
                self.close(now);
                self.changes += 1;
            }
            self.held = duty;
            self.held_at = now;
        }
    }

    /// Close the window that ends at the boundary `now`, where the duty
    /// is `duty`, and start the next one with it. A window of constant duty
    /// returns that value exactly, not through a division.
    pub fn boundary(&mut self, now: u64, duty: [f64; 2]) -> Window {
        self.sample(now, duty);
        let window = match self.since {
            Some(since) if now > since => {
                self.close(now);
                Window {
                    mean: Some(if self.uniform {
                        self.base
                    } else {
                        let ticks = (now - since) as f64;
                        self.acc.map(|sum| sum / ticks)
                    }),
                    changes: self.changes,
                }
            }
            _ => Window {
                mean: None,
                changes: 0,
            },
        };
        self.since = Some(now);
        self.base = duty;
        self.held = duty;
        self.held_at = now;
        self.uniform = true;
        self.acc = [0.0; 2];
        self.changes = 0;
        window
    }
}

#[cfg(test)]
mod tests;
