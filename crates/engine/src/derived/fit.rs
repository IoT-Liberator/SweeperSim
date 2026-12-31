// SPDX-License-Identifier: Apache-2.0
//! How the map a robot believes lies in the scene: the rigid turn and shift
//! that carry its believed places best onto the true ones of the same instants.

use std::collections::VecDeque;

/// The believed pose is that of the robot so long before it was told.
const LAG_S: f64 = 0.7;
/// Pairs needed for a fit.
const PAIRS: usize = 5;
const HELD: usize = 4096;

/// `true = rotate(believed, angle) + (tx, ty)`, in metres and radians, and
/// how far the pairs stay apart.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Fit {
    pub angle: f64,
    pub tx: f64,
    pub ty: f64,
    pub rms: f64,
    pub peak: f64,
}

#[derive(Default)]
pub struct PoseFit {
    /// The latest true places: seconds, x and y.
    recent: VecDeque<(f64, f64, f64)>,
    /// Believed x and y with the true x and y of their instant.
    pairs: VecDeque<[f64; 4]>,
    last: Option<f64>,
    fit: Option<Fit>,
}

impl PoseFit {
    pub fn fit(&self) -> Option<Fit> {
        self.fit
    }

    pub fn pairs(&self) -> usize {
        self.pairs.len()
    }

    /// The robot truly was at `(x, y)` at `t` seconds. A time that goes back
    /// begins anew.
    pub fn remember(&mut self, t: f64, x: f64, y: f64) {
        if self.recent.back().is_some_and(|p| p.0 > t) {
            self.recent.clear();
            self.forget();
        }
        if self.recent.back().is_some_and(|p| p.0 == t) {
            return;
        }
        self.recent.push_back((t, x, y));
        while self.recent.len() > HELD || self.recent.front().is_some_and(|p| p.0 < t - 12.) {
            self.recent.pop_front();
        }
    }

    /// The believed map is another one: what was paired says nothing of it.
    pub fn forget(&mut self) {
        self.pairs.clear();
        self.last = None;
        self.fit = None;
    }

    /// The robot told at `t` seconds that it believed itself at `(x, y)`.
    pub fn pair(&mut self, t: f64, x: f64, y: f64) {
        if self.last.is_some_and(|last| last >= t) {
            return;
        }
        let at = t - LAG_S;
        let i = self.recent.partition_point(|p| p.0 <= at);
        if i == 0 || i == self.recent.len() {
            return;
        }
        let (ta, xa, ya) = self.recent[i - 1];
        let (tb, xb, yb) = self.recent[i];
        if tb - ta > 0.4 || tb <= ta {
            return;
        }
        let f = (at - ta) / (tb - ta);
        self.add(t, [x, y], [xa + f * (xb - xa), ya + f * (yb - ya)]);
    }

    /// The robot believed itself at `believed` at `t` seconds and truly was
    /// at `truth`.
    pub fn add(&mut self, t: f64, believed: [f64; 2], truth: [f64; 2]) {
        if self.last.is_some_and(|last| last >= t) {
            return;
        }
        if self.pairs.len() == HELD {
            self.pairs.pop_front();
        }
        self.pairs
            .push_back([believed[0], believed[1], truth[0], truth[1]]);
        self.last = Some(t);
        if self.pairs.len() >= PAIRS {
            self.solve();
        }
    }

    fn solve(&mut self) {
        let n = self.pairs.len() as f64;
        let [a, b, c, d] = [0, 1, 2, 3].map(|i| self.pairs.iter().map(|p| p[i]).sum::<f64>() / n);
        let (mut dot, mut cross, mut xx, mut xy, mut yy) = (0., 0., 0., 0., 0.);
        for &[x, y, u, v] in &self.pairs {
            let (x, y, u, v) = (x - a, y - b, u - c, v - d);
            dot += x * u + y * v;
            cross += x * v - y * u;
            xx += u * u;
            xy += u * v;
            yy += v * v;
        }
        self.fit = None;
        // Places too close together fix no turn.
        if ((xx + yy + (xx - yy).hypot(2. * xy)) / (2. * n)).sqrt() < 0.25
            || dot.hypot(cross) < 1e-12
        {
            return;
        }
        let angle = cross.atan2(dot);
        let (s, k) = angle.sin_cos();
        let (tx, ty) = (c - a * k + b * s, d - a * s - b * k);
        let (mut square, mut peak) = (0f64, 0f64);
        for &[x, y, u, v] in &self.pairs {
            let r = (x * k - y * s + tx - u).hypot(x * s + y * k + ty - v);
            square += r * r;
            peak = peak.max(r);
        }
        self.fit = Some(Fit {
            angle,
            tx,
            ty,
            rms: (square / n).sqrt(),
            peak,
        });
    }
}
